"""SINGLE DRONE FLIGHT page for first real-drone supervised flights & SITL testing."""
import math
import threading
import time

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from gcs import service_logic as sl
from gcs import single_flight_logic as sfl


class SmallMissionMap(QWidget):
    """Interactive map for clicking 1-6 waypoints around the drone's GPS launch point."""

    point_clicked = pyqtSignal(float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(320, 220)
        self.home_lat = None
        self.home_lon = None
        self.drone_lat = None
        self.drone_lon = None
        self.waypoints = []
        self.fence_poly = []
        self.fence_radius = 0.0
        self.span_m = 45.0   # half-width in meters (~90x90 m view)

    def set_state(self, *, home_lat, home_lon, drone_lat, drone_lon, waypoints, fence_poly=None, fence_radius=0.0):
        self.home_lat = home_lat
        self.home_lon = home_lon
        self.drone_lat = drone_lat
        self.drone_lon = drone_lon
        self.waypoints = list(waypoints or ())
        self.fence_poly = list(fence_poly or ())
        self.fence_radius = float(fence_radius or 0.0)
        self.update()

    def _to_xy(self, lat: float, lon: float) -> tuple:
        if self.home_lat is None or self.home_lon is None:
            return self.width() / 2.0, self.height() / 2.0
        dx = (lon - self.home_lon) * 111320.0 * math.cos(math.radians(self.home_lat))
        dy = (lat - self.home_lat) * 111320.0
        scale = min(self.width(), self.height()) / (2.0 * self.span_m)
        return self.width() / 2.0 + dx * scale, self.height() / 2.0 - dy * scale

    def _to_latlon(self, px: float, py: float) -> tuple:
        scale = min(self.width(), self.height()) / (2.0 * self.span_m)
        dx = (px - self.width() / 2.0) / scale
        dy = (self.height() / 2.0 - py) / scale
        lat = self.home_lat + dy / 111320.0
        lon = self.home_lon + dx / (111320.0 * math.cos(math.radians(self.home_lat)))
        return lat, lon

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton and self.home_lat is not None and self.home_lon is not None:
            lat, lon = self._to_latlon(event.x(), event.y())
            self.point_clicked.emit(lat, lon)

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#090d16"))
        p.setPen(QPen(QColor("#1f2937"), 1))
        p.drawRect(0, 0, self.width() - 1, self.height() - 1)

        if self.home_lat is None or self.home_lon is None:
            p.setPen(QColor("#94a3b8"))
            p.drawText(self.rect(), Qt.AlignCenter, "Click 'USE DRONE GPS' to set launch position")
            return

        cx, cy = self._to_xy(self.home_lat, self.home_lon)
        scale = min(self.width(), self.height()) / (2.0 * self.span_m)

        # 30 m normal radius circle
        r30 = 30.0 * scale
        p.setPen(QPen(QColor("#334155"), 1, Qt.DashLine))
        p.drawEllipse(int(cx - r30), int(cy - r30), int(2 * r30), int(2 * r30))

        # Circular fence if configured
        if self.fence_radius > 0:
            rf = self.fence_radius * scale
            p.setPen(QPen(QColor("#f59e0b"), 1.5, Qt.DashLine))
            p.drawEllipse(int(cx - rf), int(cy - rf), int(2 * rf), int(2 * rf))

        # Polygon fence if loaded
        if len(self.fence_poly) >= 3:
            p.setPen(QPen(QColor("#ef4444"), 1.5, Qt.DashLine))
            pts = [self._to_xy(la, lo) for la, lo in self.fence_poly]
            for i in range(len(pts)):
                x1, y1 = pts[i]
                x2, y2 = pts[(i + 1) % len(pts)]
                p.drawLine(int(x1), int(y1), int(x2), int(y2))

        # Route polyline: Launch -> WP1..N -> Land at Launch
        if self.waypoints:
            p.setPen(QPen(QColor("#38bdf8"), 2))
            prev_x, prev_y = cx, cy
            for lat, lon in self.waypoints:
                wx, wy = self._to_xy(lat, lon)
                p.drawLine(int(prev_x), int(prev_y), int(wx), int(wy))
                prev_x, prev_y = wx, wy
            p.drawLine(int(prev_x), int(prev_y), int(cx), int(cy))

        # Waypoints
        p.setFont(QFont("DejaVu Sans Mono", 9, QFont.Bold))
        for i, (lat, lon) in enumerate(self.waypoints, 1):
            wx, wy = self._to_xy(lat, lon)
            p.setPen(QPen(QColor("#38bdf8"), 2))
            p.setBrush(QColor("#0284c7"))
            p.drawEllipse(int(wx - 8), int(wy - 8), 16, 16)
            p.setPen(QColor("#ffffff"))
            p.drawText(int(wx - 4), int(wy + 4), str(i))

        # Launch point
        p.setPen(QPen(QColor("#10b981"), 2))
        p.setBrush(QColor("#065f46"))
        p.drawEllipse(int(cx - 6), int(cy - 6), 12, 12)
        p.setPen(QColor("#6ee7b7"))
        p.drawText(int(cx + 8), int(cy - 6), "LAUNCH")

        # Live drone dot
        if self.drone_lat is not None and self.drone_lon is not None:
            dx, dy = self._to_xy(self.drone_lat, self.drone_lon)
            p.setPen(QPen(QColor("#fbbf24"), 2))
            p.setBrush(QColor("#f59e0b"))
            p.drawEllipse(int(dx - 4), int(dy - 4), 8, 8)


class SingleFlightPage(QWidget):
    """Single-drone guided flight tab: strict real-drone gates, HM30 link alarm,
    guided ARM/TAKEOFF/HOLD/LAND/RTL/DISARM, and PILOT HAS CONTROL / FAILSAFE detection."""

    action_status = pyqtSignal(int, str, str)   # did, text, hex_color

    def __init__(self, hub, parent=None):
        super().__init__(parent)
        self.hub = hub
        self.selected_did = 1
        self._conf = {
            1: sfl.DroneConfirmationState(),
            2: sfl.DroneConfirmationState(),
        }
        self._link_good_since = {1: None, 2: None}
        self._gcs_commanded = {1: False, 2: False}
        self._gcs_expected_mode = {1: "", 2: ""}
        self._takeoff_cancel = {1: threading.Event(), 2: threading.Event()}
        self._takeoff_active = {1: False, 2: False}
        self._last_param_sig = {1: None, 2: None}
        self._last_alarm_mono = 0.0
        self._sound_ok = True
        self._sound_msg = "Sound not tested yet"
        self._backup_cache = {1: (None, False, {}), 2: (None, False, {})}
        # Part B: Small Autonomous Mission state per drone
        self._sm_home = {1: None, 2: None}       # (lat, lon)
        self._sm_wps = {1: [], 2: []}            # [(lat, lon), ...] 1..6
        self._sm_fence = {1: [], 2: []}          # [(lat, lon), ...]
        self._sm_verified = {1: False, 2: False}
        self._sm_active = {1: False, 2: False}
        self._sm_cancel = {1: threading.Event(), 2: threading.Event()}

        self.action_status.connect(self._on_action_status)
        self._build_ui()

        # Check sound device once in background at startup so UI stays responsive
        threading.Thread(target=self._probe_sound_bg, daemon=True, name="SoundProbe").start()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_ui)
        self.timer.start(250)

    def _probe_sound_bg(self):
        ok, msg = sfl.test_sound_device()
        self._sound_ok = ok
        self._sound_msg = msg

    def _build_ui(self):
        outer = QVBoxLayout(self)
        outer.setContentsMargins(6, 6, 6, 6)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        outer.addWidget(scroll)

        cont = QWidget()
        scroll.setWidget(cont)
        root = QVBoxLayout(cont)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)

        # --- Top Bar: Drone selector + Sound test ---
        top = QFrame()
        top.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        tl = QHBoxLayout(top)
        tl.setContentsMargins(10, 8, 10, 8)
        tl.setSpacing(10)

        self.btn_d1 = QPushButton("DRONE 1")
        self.btn_d2 = QPushButton("DRONE 2")
        for did, btn in ((1, self.btn_d1), (2, self.btn_d2)):
            btn.setMinimumHeight(34)
            btn.clicked.connect(lambda _=False, x=did: self.select_drone(x))
            tl.addWidget(btn)

        self.lbl_active_drone = QLabel("SELECTED: DRONE 1")
        self.lbl_active_drone.setStyleSheet("color: #38bdf8; font-size: 16px; font-weight: bold;")
        tl.addWidget(self.lbl_active_drone)
        tl.addStretch(1)

        self.btn_test_sound = QPushButton("TEST SOUND")
        self.btn_test_sound.setStyleSheet(
            "QPushButton { background-color: #1e293b; color: #e2e8f0; border: 1px solid #475569; "
            "border-radius: 5px; padding: 6px 12px; font-weight: bold; font-size: 11px; }"
        )
        self.btn_test_sound.clicked.connect(self._on_test_sound)
        tl.addWidget(self.btn_test_sound)
        root.addWidget(top)

        # --- Large Red Sound / Link / Pilot / Failsafe Banners ---
        self.lbl_sound_warn = QLabel("")
        self.lbl_sound_warn.setVisible(False)
        self.lbl_sound_warn.setWordWrap(True)
        self.lbl_sound_warn.setStyleSheet(
            "background-color: #7f1d1d; color: #fecaca; border: 2px solid #ef4444; "
            "border-radius: 6px; padding: 8px 12px; font-size: 13px; font-weight: bold;"
        )
        root.addWidget(self.lbl_sound_warn)

        self.lbl_control_banner = QLabel("CONTROL: GCS")
        self.lbl_control_banner.setAlignment(Qt.AlignCenter)
        self.lbl_control_banner.setStyleSheet(
            "background-color: #064e3b; color: #6ee7b7; border: 1px solid #10b981; "
            "border-radius: 6px; padding: 8px; font-size: 15px; font-weight: bold;"
        )
        root.addWidget(self.lbl_control_banner)

        self.lbl_link_alarm = QLabel("LINK ALARM: NO DATA FOR > 2.0 s!")
        self.lbl_link_alarm.setVisible(False)
        self.lbl_link_alarm.setAlignment(Qt.AlignCenter)
        self.lbl_link_alarm.setStyleSheet(
            "background-color: #7f1d1d; color: #ffffff; border: 2px solid #ef4444; "
            "border-radius: 6px; padding: 8px; font-size: 14px; font-weight: bold;"
        )
        root.addWidget(self.lbl_link_alarm)

        # --- Middle Row: Flight Commands (Left) + HM30 & Telemetry (Right) ---
        mid = QHBoxLayout()
        mid.setSpacing(10)

        # Left: Flight Actions
        act_box = QFrame()
        act_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 8px;")
        al = QVBoxLayout(act_box)
        al.setContentsMargins(12, 10, 12, 10)
        al.setSpacing(8)

        ahdr = QLabel("FLIGHT COMMANDS")
        ahdr.setStyleSheet("color: #e2e8f0; font-size: 13px; font-weight: bold;")
        al.addWidget(ahdr)

        alt_row = QHBoxLayout()
        lbl_alt = QLabel("Take-off Height (m):")
        lbl_alt.setStyleSheet("color: #cbd5e1; font-size: 12px;")
        self.sp_alt = QDoubleSpinBox()
        self.sp_alt.setRange(sfl.MIN_TAKEOFF_M, sfl.MAX_TAKEOFF_M)
        self.sp_alt.setSingleStep(0.5)
        self.sp_alt.setValue(sfl.DEFAULT_TAKEOFF_M)
        self.sp_alt.setStyleSheet("background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; padding: 4px;")
        alt_row.addWidget(lbl_alt)
        alt_row.addWidget(self.sp_alt)
        al.addLayout(alt_row)

        grid = QGridLayout()
        grid.setSpacing(8)
        self.btn_arm = QPushButton("ARM DRONE 1")
        self.btn_takeoff = QPushButton("TAKE OFF DRONE 1")
        self.btn_hold = QPushButton("HOLD DRONE 1")
        self.btn_land = QPushButton("LAND DRONE 1")
        self.btn_rtl = QPushButton("RETURN HOME DRONE 1")
        self.btn_disarm = QPushButton("DISARM DRONE 1")

        btn_styles = {
            self.btn_arm: "#0284c7",
            self.btn_takeoff: "#059669",
            self.btn_hold: "#7c3aed",
            self.btn_land: "#d97706",
            self.btn_rtl: "#ea580c",
            self.btn_disarm: "#475569",
        }
        for b, col in btn_styles.items():
            b.setMinimumHeight(38)
            b.setStyleSheet(
                f"QPushButton {{ background-color: {col}; color: #ffffff; border-radius: 6px; "
                f"font-weight: bold; font-size: 12px; padding: 6px 10px; }}"
                f"QPushButton:disabled {{ background-color: #1e293b; color: #64748b; }}"
            )

        grid.addWidget(self.btn_arm, 0, 0)
        grid.addWidget(self.btn_takeoff, 0, 1)
        grid.addWidget(self.btn_hold, 1, 0)
        grid.addWidget(self.btn_land, 1, 1)
        grid.addWidget(self.btn_rtl, 2, 0)
        grid.addWidget(self.btn_disarm, 2, 1)
        al.addLayout(grid)

        self.btn_arm.clicked.connect(self._on_arm_clicked)
        self.btn_takeoff.clicked.connect(self._on_takeoff_clicked)
        self.btn_hold.clicked.connect(self._on_hold_clicked)
        self.btn_land.clicked.connect(self._on_land_clicked)
        self.btn_rtl.clicked.connect(self._on_rtl_clicked)
        self.btn_disarm.clicked.connect(self._on_disarm_clicked)

        self.lbl_action_status = QLabel("Ready.")
        self.lbl_action_status.setWordWrap(True)
        self.lbl_action_status.setStyleSheet(
            "background-color: #090d16; color: #94a3b8; border: 1px solid #1f2937; "
            "border-radius: 5px; padding: 6px 8px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;"
        )
        al.addWidget(self.lbl_action_status)
        mid.addWidget(act_box, 1)

        # Right: Telemetry & HM30 Link Health
        hm_box = QFrame()
        hm_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 8px;")
        hl = QVBoxLayout(hm_box)
        hl.setContentsMargins(12, 10, 12, 10)
        hl.setSpacing(6)
        hhdr = QLabel("HM30 LINK & TELEMETRY HEALTH")
        hhdr.setStyleSheet("color: #e2e8f0; font-size: 13px; font-weight: bold;")
        hl.addWidget(hhdr)

        hg = QGridLayout()
        hg.setHorizontalSpacing(10)
        hg.setVerticalSpacing(4)
        self.hm_vals = {}
        hm_fields = (
            ("medium", "Connection"),
            ("mode", "Mode / Armed"),
            ("alt", "Rel Alt / Landed"),
            ("gps", "GPS / Sats / Batt"),
            ("lost", "Messages Lost"),
            ("delay", "HB Delay"),
            ("rate", "Data Rate"),
            ("age", "Last Message"),
        )
        for r, (k, title) in enumerate(hm_fields):
            kl = QLabel(title + ":")
            kl.setStyleSheet("color: #94a3b8; font-size: 11px;")
            vl = QLabel("--")
            vl.setStyleSheet("color: #e2e8f0; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")
            hg.addWidget(kl, r, 0)
            hg.addWidget(vl, r, 1)
            self.hm_vals[k] = vl
        hg.setColumnStretch(1, 1)
        hl.addLayout(hg)
        hl.addStretch(1)
        mid.addWidget(hm_box, 1)
        root.addLayout(mid)

        # --- Bottom Row: Real-Drone Confirmations (Left) + Lock Checklist (Right) ---
        bot = QHBoxLayout()
        bot.setSpacing(10)

        conf_box = QFrame()
        conf_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 8px;")
        cl = QVBoxLayout(conf_box)
        cl.setContentsMargins(12, 10, 12, 10)
        cl.setSpacing(6)
        chdr = QLabel("REAL-DRONE PRE-FLIGHT CONFIRMATIONS (TODAY)")
        chdr.setStyleSheet("color: #e2e8f0; font-size: 13px; font-weight: bold;")
        cl.addWidget(chdr)

        r1 = QHBoxLayout()
        self.btn_conf_sticks = QPushButton("CONFIRM STICKS MOVED TODAY")
        self.btn_conf_sticks.clicked.connect(self._on_confirm_sticks)
        self.lbl_sticks_ts = QLabel("Not confirmed")
        self.lbl_sticks_ts.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        r1.addWidget(self.btn_conf_sticks)
        r1.addWidget(self.lbl_sticks_ts, 1)
        cl.addLayout(r1)

        r2 = QHBoxLayout()
        self.btn_conf_loiter = QPushButton("CONFIRM LOITER SWITCH TESTED TODAY")
        self.btn_conf_loiter.clicked.connect(self._on_confirm_loiter)
        self.lbl_loiter_ts = QLabel("Not confirmed")
        self.lbl_loiter_ts.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        r2.addWidget(self.btn_conf_loiter)
        r2.addWidget(self.lbl_loiter_ts, 1)
        cl.addLayout(r2)

        self.lbl_backup_ts = QLabel("Full Parameter Backup: Not checked")
        self.lbl_backup_ts.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        cl.addWidget(self.lbl_backup_ts)

        r3 = QHBoxLayout()
        self.ed_unlock_name = QLineEdit()
        self.ed_unlock_name.setPlaceholderText("Type DRONE 1 or DRONE 2")
        self.ed_unlock_name.setStyleSheet("background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; padding: 4px;")
        self.btn_unlock = QPushButton("UNLOCK")
        self.btn_unlock.clicked.connect(self._on_unlock_clicked)
        self.lbl_unlock_ts = QLabel("Locked")
        self.lbl_unlock_ts.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        r3.addWidget(self.ed_unlock_name)
        r3.addWidget(self.btn_unlock)
        r3.addWidget(self.lbl_unlock_ts, 1)
        cl.addLayout(r3)

        for b in (self.btn_conf_sticks, self.btn_conf_loiter, self.btn_unlock):
            b.setStyleSheet(
                "QPushButton { background-color: #1e293b; color: #e2e8f0; border: 1px solid #475569; "
                "border-radius: 5px; padding: 5px 10px; font-weight: bold; font-size: 11px; }"
            )
        bot.addWidget(conf_box, 1)

        lock_box = QFrame()
        lock_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 8px;")
        ll = QVBoxLayout(lock_box)
        ll.setContentsMargins(12, 10, 12, 10)
        ll.setSpacing(6)
        self.lbl_lock_hdr = QLabel("ARM / TAKE OFF GATE")
        self.lbl_lock_hdr.setStyleSheet("color: #e2e8f0; font-size: 13px; font-weight: bold;")
        ll.addWidget(self.lbl_lock_hdr)
        self.lbl_missing = QLabel("")
        self.lbl_missing.setWordWrap(True)
        self.lbl_missing.setStyleSheet("color: #fca5a5; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        ll.addWidget(self.lbl_missing, 1)
        bot.addWidget(lock_box, 1)

        root.addLayout(bot)

        # --- Part B: Small Autonomous Mission (1-6 waypoints, real-drone upload allowed here) ---
        sm_box = QFrame()
        sm_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 8px;")
        sl_lay = QVBoxLayout(sm_box)
        sl_lay.setContentsMargins(12, 10, 12, 10)
        sl_lay.setSpacing(6)
        sm_hdr = QLabel("SMALL AUTONOMOUS MISSION (1-6 WAYPOINTS, LAND AT LAUNCH)")
        sm_hdr.setStyleSheet("color: #38bdf8; font-size: 13px; font-weight: bold;")
        sl_lay.addWidget(sm_hdr)

        sm_body = QHBoxLayout()
        sm_body.setSpacing(10)

        self.sm_map = SmallMissionMap()
        self.sm_map.point_clicked.connect(self._on_sm_map_click)
        sm_body.addWidget(self.sm_map, 1)

        sm_ctrl = QVBoxLayout()
        sm_ctrl.setSpacing(6)
        sm_r1 = QHBoxLayout()
        self.btn_sm_gps = QPushButton("USE DRONE GPS")
        self.btn_sm_gps.clicked.connect(self._on_sm_use_gps)
        self.btn_sm_undo = QPushButton("UNDO")
        self.btn_sm_undo.clicked.connect(self._on_sm_undo)
        self.btn_sm_clear = QPushButton("CLEAR")
        self.btn_sm_clear.clicked.connect(self._on_sm_clear)
        for b in (self.btn_sm_gps, self.btn_sm_undo, self.btn_sm_clear):
            b.setStyleSheet(
                "QPushButton { background-color: #1e293b; color: #e2e8f0; border: 1px solid #475569; "
                "border-radius: 5px; padding: 5px 10px; font-weight: bold; font-size: 11px; }"
            )
            sm_r1.addWidget(b)
        sm_ctrl.addLayout(sm_r1)

        sm_r2 = QHBoxLayout()
        self.sp_sm_alt = QDoubleSpinBox()
        self.sp_sm_alt.setRange(0.5, 120.0)
        self.sp_sm_alt.setValue(sfl.SMALL_MISSION_DEFAULT_ALT_M)
        self.sp_sm_alt.setSuffix(" m")
        self.sp_sm_alt.valueChanged.connect(lambda _v: self._invalidate_sm_upload())
        self.sp_sm_spd = QDoubleSpinBox()
        self.sp_sm_spd.setRange(0.5, 25.0)
        self.sp_sm_spd.setValue(sfl.SMALL_MISSION_DEFAULT_SPEED_MS)
        self.sp_sm_spd.setSuffix(" m/s")
        self.sp_sm_spd.valueChanged.connect(lambda _v: self._invalidate_sm_upload())
        for sp in (self.sp_sm_alt, self.sp_sm_spd):
            sp.setStyleSheet("background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; padding: 4px;")
        sm_r2.addWidget(QLabel("Height:"))
        sm_r2.addWidget(self.sp_sm_alt)
        sm_r2.addWidget(QLabel("Speed:"))
        sm_r2.addWidget(self.sp_sm_spd)
        sm_ctrl.addLayout(sm_r2)

        sm_r3 = QHBoxLayout()
        self.btn_sm_upload = QPushButton("UPLOAD & VERIFY")
        self.btn_sm_upload.setStyleSheet(
            "QPushButton { background-color: #0284c7; color: #ffffff; border-radius: 5px; padding: 7px 12px; font-weight: bold; }"
            "QPushButton:disabled { background-color: #1e293b; color: #64748b; }"
        )
        self.btn_sm_upload.clicked.connect(self._on_sm_upload)
        self.btn_sm_start = QPushButton("START MISSION")
        self.btn_sm_start.setStyleSheet(
            "QPushButton { background-color: #059669; color: #ffffff; border-radius: 5px; padding: 7px 12px; font-weight: bold; }"
            "QPushButton:disabled { background-color: #1e293b; color: #64748b; }"
        )
        self.btn_sm_start.clicked.connect(self._on_sm_start)
        sm_r3.addWidget(self.btn_sm_upload)
        sm_r3.addWidget(self.btn_sm_start)
        sm_ctrl.addLayout(sm_r3)

        self.lbl_sm_info = QLabel("Click 'USE DRONE GPS', click 1-6 points on map, then UPLOAD & VERIFY.")
        self.lbl_sm_info.setWordWrap(True)
        self.lbl_sm_info.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        sm_ctrl.addWidget(self.lbl_sm_info)

        self.lbl_link_loss_behavior = QLabel("LINK LOST ACTION: --")
        self.lbl_link_loss_behavior.setWordWrap(True)
        self.lbl_link_loss_behavior.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        sm_ctrl.addWidget(self.lbl_link_loss_behavior)
        sm_ctrl.addStretch(1)

        sm_body.addLayout(sm_ctrl, 1)
        sl_lay.addLayout(sm_body)
        root.addWidget(sm_box)

        self.select_drone(1)

    def select_drone(self, did: int):
        self.selected_did = 1 if did == 1 else 2
        self.lbl_active_drone.setText(f"SELECTED: DRONE {self.selected_did}")
        for x, btn in ((1, self.btn_d1), (2, self.btn_d2)):
            active = (x == self.selected_did)
            bg = "#0284c7" if active else "#1e293b"
            btn.setStyleSheet(
                f"QPushButton {{ background-color: {bg}; color: #ffffff; border-radius: 5px; "
                f"padding: 6px 14px; font-weight: bold; font-size: 12px; }}"
            )
        dname = f"DRONE {self.selected_did}"
        self.btn_arm.setText(f"ARM {dname}")
        self.btn_takeoff.setText(f"TAKE OFF {dname}")
        self.btn_hold.setText(f"HOLD {dname}")
        self.btn_land.setText(f"LAND {dname}")
        self.btn_rtl.setText(f"RETURN HOME {dname}")
        self.btn_disarm.setText(f"DISARM {dname}")
        self.btn_sm_upload.setText(f"UPLOAD & VERIFY {dname}")
        self.btn_sm_start.setText(f"START MISSION {dname}")
        self.refresh_ui()

    def _invalidate_sm_upload(self, did: int = None):
        x = did or self.selected_did
        self._sm_verified[x] = False

    def _on_sm_use_gps(self):
        did = self.selected_did
        tel = self.hub.drones[did].snapshot()
        gf = (tel.get("gps_fix") or "").upper()
        lat, lon = tel.get("lat"), tel.get("lon")
        if not tel.get("link_ok") or gf not in sfl.GOOD_GPS_FIXES or lat is None or lon is None or (abs(lat) < 1e-5 and abs(lon) < 1e-5):
            QMessageBox.warning(self, f"No GPS Fix — DRONE {did}", "Need fresh 3D FIX (or better) GPS from the drone.")
            return
        self._sm_home[did] = (float(lat), float(lon))
        self._sm_verified[did] = False

        def fetch_f():
            pts = self.hub.fetch_drone_fence(did)
            if pts:
                self._sm_fence[did] = pts
        threading.Thread(target=fetch_f, daemon=True, name=f"FetchFence{did}").start()
        self.action_status.emit(did, f"Launch set from drone GPS ({lat:.6f}, {lon:.6f})", "#34d399")
        self.refresh_ui()

    def _on_sm_map_click(self, lat: float, lon: float):
        did = self.selected_did
        if len(self._sm_wps[did]) >= sfl.SMALL_MISSION_MAX_WPS:
            self.action_status.emit(did, f"Max {sfl.SMALL_MISSION_MAX_WPS} waypoints reached.", "#fbbf24")
            return
        self._sm_wps[did].append((lat, lon))
        self._sm_verified[did] = False
        self.refresh_ui()

    def _on_sm_undo(self):
        did = self.selected_did
        if self._sm_wps[did]:
            self._sm_wps[did].pop()
            self._sm_verified[did] = False
            self.refresh_ui()

    def _on_sm_clear(self):
        did = self.selected_did
        self._sm_wps[did].clear()
        self._sm_verified[did] = False
        self.refresh_ui()

    def _on_sm_upload(self):
        did = self.selected_did
        ok, missing = self._is_lock_open_for(did)
        if not ok:
            return QMessageBox.warning(self, f"UPLOAD LOCKED — DRONE {did}", "\n".join(missing))
        home = self._sm_home[did]
        if home is None:
            return QMessageBox.warning(self, "No Launch GPS", "Click 'USE DRONE GPS' first.")
        ss = self.hub.service_snapshot(did)
        cs = self.hub.get_conn_snapshot(did)
        alt_m = float(self.sp_sm_alt.value())
        spd_ms = float(self.sp_sm_spd.value())
        blocks, warns = sfl.validate_small_mission(
            home[0], home[1], self._sm_wps[did], alt_m, spd_ms,
            params=ss.get("params") or {},
            fence_poly=self._sm_fence[did],
            require_fence_param=(cs.get("medium") != "simulator"),
        )
        if blocks:
            return QMessageBox.warning(self, f"Mission Blocked — DRONE {did}", "\n".join(f"- {b}" for b in blocks))
        if warns:
            ans = QMessageBox.warning(
                self, f"Mission Value Warning — DRONE {did}",
                "\n".join(f"- {w}" for w in warns) + "\n\nUpload anyway?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
            )
            if ans != QMessageBox.Yes:
                return
        items = sfl.build_small_mission_items(home[0], home[1], self._sm_wps[did], alt_m, spd_ms)
        self._sm_verified[did] = False

        def work():
            self.action_status.emit(did, "Uploading & reading back small mission...", "#38bdf8")
            u_ok, msg = self.hub.upload_small_mission(did, items)
            self._sm_verified[did] = u_ok
            self.action_status.emit(did, msg, "#34d399" if u_ok else "#f87171")
        threading.Thread(target=work, daemon=True, name=f"SMUpload{did}").start()

    def _on_sm_start(self):
        did = self.selected_did
        if not self._sm_verified[did]:
            return QMessageBox.warning(self, "Not Verified", "Upload & verify mission first.")
        ok, missing = self._is_lock_open_for(did)
        if not ok:
            return QMessageBox.warning(self, f"START LOCKED — DRONE {did}", "\n".join(missing))
        if self._control_state_for(did) == "PILOT HAS CONTROL":
            return QMessageBox.warning(self, "PILOT HAS CONTROL", "GCS stopped sending commands.")
        if self._sm_active[did]:
            return
        alt_m = float(self.sp_sm_alt.value())
        self._sm_cancel[did].clear()
        self._sm_active[did] = True
        threading.Thread(target=self._run_small_mission_seq, args=(did, alt_m), daemon=True, name=f"SMStart{did}").start()

    def _run_small_mission_seq(self, did: int, target_alt: float):
        try:
            self.hub.arm_origin[did] = "single_flight"
            self.action_status.emit(did, "Small Mission: Setting GUIDED...", "#38bdf8")
            ok_m, _, msg_m = self._send_mode(did, 4, "GUIDED")
            if not ok_m:
                self._fallback_on_takeoff_failure(did, f"GUIDED failed ({msg_m})")
                return
            if self._sm_cancel[did].is_set():
                return

            self.action_status.emit(did, "Small Mission: Arming...", "#38bdf8")
            ok_a, _, msg_a = self.hub.send_command_long_ack(did, 400, p1=1.0, p2=0.0, timeout=3.0)
            if not ok_a:
                self._fallback_on_takeoff_failure(did, f"ARM refused ({msg_a})")
                return
            t_arm = time.monotonic()
            while time.monotonic() - t_arm < 3.0 and not self.hub.drones[did].snapshot().get("armed"):
                if self._sm_cancel[did].is_set():
                    return
                if self._control_state_for(did) == "PILOT HAS CONTROL":
                    self.action_status.emit(did, "PILOT HAS CONTROL — stopped", "#fbbf24")
                    return
                time.sleep(0.1)

            self.action_status.emit(did, f"Small Mission: Take off to {target_alt:.1f} m...", "#38bdf8")
            ok_t, _, msg_t = self.hub.send_command_long_ack(did, 22, p7=target_alt, timeout=3.0)
            if not ok_t:
                self._fallback_on_takeoff_failure(did, f"TAKEOFF refused ({msg_t})")
                return

            t0 = time.monotonic()
            reached = False
            while time.monotonic() - t0 < 25.0:
                if self._sm_cancel[did].is_set():
                    return
                if self._control_state_for(did) == "PILOT HAS CONTROL":
                    self.action_status.emit(did, "PILOT HAS CONTROL — stopped", "#fbbf24")
                    return
                if not self.hub.get_conn_snapshot(did).get("link_ok"):
                    self._fallback_on_takeoff_failure(did, "Link lost during take-off")
                    return
                alt = self.hub.drones[did].snapshot().get("rel_alt_m")
                if alt is not None and abs(float(alt) - target_alt) <= 1.0:
                    reached = True
                    break
                time.sleep(0.2)
            if not reached:
                self._fallback_on_takeoff_failure(did, f"Did not reach {target_alt:.1f} m")
                return

            # Hold 10 s in GUIDED before switching to AUTO
            t_hold = time.monotonic()
            while (time.monotonic() - t_hold) < sfl.SMALL_MISSION_HOLD_S:
                if self._sm_cancel[did].is_set():
                    return
                if self._control_state_for(did) == "PILOT HAS CONTROL":
                    self.action_status.emit(did, "PILOT HAS CONTROL — stopped", "#fbbf24")
                    return
                if not self.hub.get_conn_snapshot(did).get("link_ok"):
                    self._fallback_on_takeoff_failure(did, "Link lost during 10 s hold")
                    return
                rem = max(0.0, sfl.SMALL_MISSION_HOLD_S - (time.monotonic() - t_hold))
                self.action_status.emit(did, f"Small Mission: Holding in GUIDED ({rem:.0f}s before AUTO)...", "#a78bfa")
                time.sleep(0.25)

            self.action_status.emit(did, "Small Mission: Switching to AUTO...", "#38bdf8")
            ok_auto, _, msg_auto = self._send_mode(did, 3, "AUTO")
            if not ok_auto:
                self._fallback_on_takeoff_failure(did, f"AUTO failed ({msg_auto})")
                return
            self.action_status.emit(did, "Small Mission: AUTO started!", "#34d399")
        finally:
            self._sm_active[did] = False

    def _on_test_sound(self):
        def work():
            ok, msg = sfl.test_sound_device()
            self._sound_ok = ok
            self._sound_msg = msg
            self.action_status.emit(self.selected_did, msg, "#34d399" if ok else "#f87171")
        threading.Thread(target=work, daemon=True, name="TestSound").start()

    def _on_action_status(self, did: int, text: str, col: str):
        self.lbl_action_status.setText(f"[DRONE {did}] {text}")
        self.lbl_action_status.setStyleSheet(
            f"background-color: #090d16; color: {col}; border: 1px solid #1f2937; "
            "border-radius: 5px; padding: 6px 8px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
        )

    def _on_confirm_sticks(self):
        did = self.selected_did
        self._conf[did].sticks_ts = sfl.now_timestamp_str()
        self.refresh_ui()

    def _on_confirm_loiter(self):
        did = self.selected_did
        self._conf[did].loiter_ts = sfl.now_timestamp_str()
        self.refresh_ui()

    def _on_unlock_clicked(self):
        did = self.selected_did
        expected = f"DRONE {did}"
        typed = self.ed_unlock_name.text().strip().upper()
        if typed != expected:
            QMessageBox.warning(self, "Wrong Name", f"Type '{expected}' exactly to unlock.")
            return
        self._conf[did].unlock_ts = sfl.now_timestamp_str()
        self._conf[did].unlock_mono = time.monotonic()
        self.ed_unlock_name.clear()
        self.refresh_ui()

    def _is_lock_open_for(self, did: int) -> tuple:
        cs = self.hub.get_conn_snapshot(did)
        ss = self.hub.service_snapshot(did)
        tel = ss["telemetry"]
        other_id = 2 if did == 1 else 1
        other_tel = self.hub.drones[other_id].snapshot()
        other_cs = self.hub.get_conn_snapshot(other_id)
        is_sim = (cs.get("medium") == "simulator")
        now_m = time.monotonic()
        cont_s = (now_m - self._link_good_since[did]) if (cs.get("link_ok") and self._link_good_since[did]) else 0.0

        # Refresh backup cache when needed
        b_ts, b_full, b_params = self._backup_cache[did]
        if b_ts is None:
            latest = sl.load_latest_backup(did)
            if latest:
                b_ts = latest.get("timestamp_str")
                b_full = bool(latest.get("full_backup"))
                b_params = latest.get("params") or {}
                self._backup_cache[did] = (b_ts, b_full, b_params)

        rc_fs = any(
            (now_m - float(ts)) <= 5.0 and "radio failsafe" in (txt or "").lower()
            for ts, txt in (ss.get("statustexts_mono") or ())
        )
        return sfl.evaluate_single_flight_lock(
            did,
            is_simulator=is_sim,
            link_ok=bool(cs.get("link_ok")),
            identity_error=cs.get("identity_error") or "",
            medium=cs.get("medium") or "",
            hm30_confirmed=bool(cs.get("hm30_confirmed")),
            usb_looks_like_fc=bool(cs.get("usb_looks_like_fc")),
            continuous_link_s=cont_s,
            rc_channels=ss.get("rc_channels") or [],
            rc_failsafe_active=rc_fs,
            conf_state=self._conf[did],
            gps_fix=tel.get("gps_fix") or "",
            satellites=tel.get("satellites"),
            prearm_messages=ss.get("prearm_messages") or [],
            battery_pct=tel.get("battery_pct"),
            params=ss.get("params") or {},
            backup_ts_str=b_ts,
            backup_full=b_full,
            backup_params=b_params,
            other_link_ok=bool(other_cs.get("link_ok")),
            other_armed=bool(other_tel.get("armed")),
            now_mono=now_m,
        )

    def _control_state_for(self, did: int) -> str:
        ss = self.hub.service_snapshot(did)
        tel = ss["telemetry"]
        return sfl.classify_flight_control(
            armed=bool(tel.get("armed")),
            current_mode=tel.get("mode") or "",
            gcs_expected_mode=self._gcs_expected_mode[did],
            gcs_commanded_flight=self._gcs_commanded[did],
            statustexts_mono=ss.get("statustexts_mono") or [],
        )

    def _confirm_if_pilot(self, did: int, action_label: str) -> bool:
        if self._control_state_for(did) == "PILOT HAS CONTROL":
            ans = QMessageBox.warning(
                self, f"PILOT HAS CONTROL — DRONE {did}",
                f"PILOT HAS CONTROL on DRONE {did}.\nSending {action_label} will take control away from the pilot.\n\nProceed?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
            )
            return ans == QMessageBox.Yes
        return True

    def _send_mode(self, did: int, custom_mode: int, mode_name: str) -> tuple:
        self._gcs_expected_mode[did] = mode_name
        self._gcs_commanded[did] = True
        return self.hub.send_command_long_ack(did, 176, p1=1, p2=float(custom_mode), timeout=2.0)

    def _on_arm_clicked(self):
        did = self.selected_did
        ok, missing = self._is_lock_open_for(did)
        if not ok:
            return QMessageBox.warning(self, f"ARM LOCKED — DRONE {did}", "\n".join(missing))
        if self._control_state_for(did) == "PILOT HAS CONTROL":
            return QMessageBox.warning(self, "PILOT HAS CONTROL", "GCS stopped sending commands because pilot took control.")

        def work():
            self.hub.arm_origin[did] = "single_flight"
            self._gcs_expected_mode[did] = "GUIDED"
            self._gcs_commanded[did] = True
            self.hub.send_command_long_ack(did, 176, p1=1, p2=4.0, timeout=2.0)
            ok_arm, _, msg = self.hub.send_command_long_ack(did, 400, p1=1.0, p2=0.0, timeout=3.0)
            if ok_arm:
                self.action_status.emit(did, "ARMED in GUIDED", "#34d399")
            else:
                self.action_status.emit(did, f"ARM refused: {msg}", "#f87171")
        threading.Thread(target=work, daemon=True, name=f"SFArm{did}").start()

    def _on_takeoff_clicked(self):
        did = self.selected_did
        ok, missing = self._is_lock_open_for(did)
        if not ok:
            return QMessageBox.warning(self, f"TAKE OFF LOCKED — DRONE {did}", "\n".join(missing))
        if self._takeoff_active[did]:
            return
        if self._control_state_for(did) == "PILOT HAS CONTROL":
            return QMessageBox.warning(self, "PILOT HAS CONTROL", "GCS stopped sending commands because pilot took control.")
        target_alt = float(self.sp_alt.value())
        h_warn = sfl.check_takeoff_height_warning(target_alt)
        if h_warn:
            ans = QMessageBox.warning(
                self, f"Take-Off Height Warning — DRONE {did}",
                f"{h_warn}\n\nProceed with {target_alt:.1f} m take-off on DRONE {did}?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
            )
            if ans != QMessageBox.Yes:
                return
        self._takeoff_cancel[did].clear()
        self._takeoff_active[did] = True
        threading.Thread(target=self._run_takeoff_seq, args=(did, target_alt), daemon=True, name=f"SFTakeoff{did}").start()

    def _fallback_on_takeoff_failure(self, did: int, reason: str):
        if self._control_state_for(did) == "PILOT HAS CONTROL":
            self.action_status.emit(did, f"Pilot took control — stopped ({reason})", "#fbbf24")
            return
        ss = self.hub.service_snapshot(did)
        tel = ss["telemetry"]
        act = sfl.decide_takeoff_failure_action(
            ss.get("landed_state"), tel.get("rel_alt_m"), bool(tel.get("had_flight"))
        )
        if act == "DISARM":
            ok_dis, _, msg = self.hub.send_command_long_ack(did, 400, p1=0.0, timeout=2.0)
            if ok_dis:
                self.action_status.emit(did, f"{reason} -> DISARMED safely on ground", "#fbbf24")
                return
            reason = f"{reason}; DISARM refused ({msg})"
        ok_l, _, _ = self._send_mode(did, 9, "LAND")
        if ok_l:
            self.action_status.emit(did, f"{reason} -> LAND sent", "#f87171")
        else:
            self._gcs_expected_mode[did] = ""
            self.action_status.emit(did, f"{reason} -> LAND not sent (no link)", "#f87171")

    def _run_takeoff_seq(self, did: int, target_alt: float):
        try:
            self.hub.arm_origin[did] = "single_flight"
            self.action_status.emit(did, f"Setting GUIDED for {target_alt:.1f} m take-off...", "#38bdf8")
            ok_m, _, msg_m = self._send_mode(did, 4, "GUIDED")
            if not ok_m:
                self._fallback_on_takeoff_failure(did, f"GUIDED failed ({msg_m})")
                return
            if self._takeoff_cancel[did].is_set():
                return

            self.action_status.emit(did, "Arming...", "#38bdf8")
            ok_a, _, msg_a = self.hub.send_command_long_ack(did, 400, p1=1.0, p2=0.0, timeout=3.0)
            if not ok_a:
                self._fallback_on_takeoff_failure(did, f"ARM refused ({msg_a})")
                return

            # Wait up to 3 s for armed heartbeat
            t_arm = time.monotonic()
            while time.monotonic() - t_arm < 3.0:
                if self._takeoff_cancel[did].is_set():
                    return
                if self._control_state_for(did) == "PILOT HAS CONTROL":
                    self.action_status.emit(did, "PILOT HAS CONTROL — take-off stopped", "#fbbf24")
                    return
                if self.hub.drones[did].snapshot().get("armed"):
                    break
                time.sleep(0.1)

            self.action_status.emit(did, f"Sending NAV_TAKEOFF to {target_alt:.1f} m...", "#38bdf8")
            ok_t, _, msg_t = self.hub.send_command_long_ack(did, 22, p7=target_alt, timeout=3.0)
            if not ok_t:
                self._fallback_on_takeoff_failure(did, f"TAKEOFF refused ({msg_t})")
                return

            t0 = time.monotonic()
            while time.monotonic() - t0 < 25.0:
                if self._takeoff_cancel[did].is_set():
                    return
                if self._control_state_for(did) == "PILOT HAS CONTROL":
                    self.action_status.emit(did, "PILOT HAS CONTROL — take-off stopped", "#fbbf24")
                    return
                cs = self.hub.get_conn_snapshot(did)
                if not cs.get("link_ok"):
                    self._fallback_on_takeoff_failure(did, "Link lost during take-off")
                    return
                alt = self.hub.drones[did].snapshot().get("rel_alt_m")
                if alt is not None and abs(float(alt) - target_alt) <= 1.0:
                    self.action_status.emit(did, f"Reached {float(alt):.1f} m — holding in GUIDED", "#34d399")
                    return
                time.sleep(0.2)

            self._fallback_on_takeoff_failure(did, f"Height did not reach {target_alt:.1f} m within 25 s")
        finally:
            self._takeoff_active[did] = False

    def _on_hold_clicked(self):
        did = self.selected_did
        if not self._confirm_if_pilot(did, "HOLD (GUIDED)"):
            return
        self._takeoff_cancel[did].set()
        self._sm_cancel[did].set()

        def work():
            # Change 3: HOLD = stop and stay in GUIDED (never LOITER or BRAKE)
            self._send_mode(did, 4, "GUIDED")
            tel = self.hub.drones[did].snapshot()
            conn = self.hub.conns.get(did)
            if conn is not None and tel.get("lat") is not None and tel.get("lon") is not None:
                alt = float(tel.get("rel_alt_m") or self.sp_alt.value())
                try:
                    with self.hub.send_locks[did]:
                        conn.mav.set_position_target_global_int_send(
                            0, did, 1,
                            6,       # MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
                            0b0000111111111000,  # pos only
                            int(round(float(tel["lat"]) * 1e7)),
                            int(round(float(tel["lon"]) * 1e7)),
                            alt, 0, 0, 0, 0, 0, 0, 0, 0,
                        )
                except Exception:
                    pass
            self.action_status.emit(did, "HOLD sent (staying in GUIDED)", "#a78bfa")
        threading.Thread(target=work, daemon=True, name=f"SFHold{did}").start()

    def _on_land_clicked(self):
        did = self.selected_did
        if not self._confirm_if_pilot(did, "LAND"):
            return
        self._takeoff_cancel[did].set()
        self._sm_cancel[did].set()

        def work():
            ok, _, msg = self._send_mode(did, 9, "LAND")
            self.action_status.emit(did, "LAND sent" if ok else f"LAND error: {msg}", "#fbbf24" if ok else "#f87171")
        threading.Thread(target=work, daemon=True, name=f"SFLand{did}").start()

    def _on_rtl_clicked(self):
        did = self.selected_did
        if not self._confirm_if_pilot(did, "RETURN HOME (RTL)"):
            return
        self._takeoff_cancel[did].set()
        self._sm_cancel[did].set()

        def work():
            ok, _, msg = self._send_mode(did, 6, "RTL")
            self.action_status.emit(did, "RETURN HOME (RTL) sent" if ok else f"RTL error: {msg}", "#fbbf24" if ok else "#f87171")
        threading.Thread(target=work, daemon=True, name=f"SFRtl{did}").start()

    def _on_disarm_clicked(self):
        did = self.selected_did
        self._takeoff_cancel[did].set()
        self._sm_cancel[did].set()

        def work():
            ok, _, msg = self.hub.send_command_long_ack(did, 400, p1=0.0, timeout=2.0)
            self.action_status.emit(did, "DISARMED" if ok else f"DISARM refused: {msg}", "#34d399" if ok else "#f87171")
        threading.Thread(target=work, daemon=True, name=f"SFDisarm{did}").start()

    def refresh_ui(self):
        now_m = time.monotonic()
        for x in (1, 2):
            cs_x = self.hub.get_conn_snapshot(x)
            if cs_x.get("link_ok"):
                if self._link_good_since[x] is None:
                    self._link_good_since[x] = now_m
            else:
                self._link_good_since[x] = None

            ss_x = self.hub.service_snapshot(x)
            tel_x = ss_x["telemetry"]
            psig = tuple(sorted((k, round(float(v), 4)) for k, v in (ss_x.get("params") or {}).items()))
            p_changed = (self._last_param_sig[x] is not None and psig != self._last_param_sig[x] and len(psig) > 0)
            if len(psig) > 0:
                self._last_param_sig[x] = psig
            reset_why = sfl.check_and_expire_confirmations(
                self._conf[x],
                conn_epoch=int(ss_x.get("conn_epoch", 0)),
                armed=bool(tel_x.get("armed")),
                had_flight=bool(tel_x.get("had_flight")),
                param_changed=p_changed,
                now_mono=now_m,
            )
            if reset_why and x == self.selected_did:
                self._on_action_status(x, f"Confirmations cleared ({reset_why})", "#fbbf24")
            if not tel_x.get("armed"):
                self._gcs_commanded[x] = False

        did = self.selected_did
        cs = self.hub.get_conn_snapshot(did)
        ss = self.hub.service_snapshot(did)
        tel = ss["telemetry"]
        conf = self._conf[did]

        # Sound warning
        self.lbl_sound_warn.setVisible(not self._sound_ok)
        if not self._sound_ok:
            self.lbl_sound_warn.setText(f"NO WORKING SOUND DEVICE: {self._sound_msg}")

        # Control banner
        ctrl = self._control_state_for(did)
        self.lbl_control_banner.setText(f"DRONE {did} CONTROL: {ctrl}")
        if ctrl == "PILOT HAS CONTROL":
            self.lbl_control_banner.setStyleSheet(
                "background-color: #78350f; color: #fde68a; border: 2px solid #f59e0b; "
                "border-radius: 6px; padding: 8px; font-size: 15px; font-weight: bold;"
            )
        elif ctrl.startswith("FAILSAFE"):
            self.lbl_control_banner.setStyleSheet(
                "background-color: #7f1d1d; color: #fecaca; border: 2px solid #ef4444; "
                "border-radius: 6px; padding: 8px; font-size: 15px; font-weight: bold;"
            )
        else:
            self.lbl_control_banner.setStyleSheet(
                "background-color: #064e3b; color: #6ee7b7; border: 1px solid #10b981; "
                "border-radius: 6px; padding: 8px; font-size: 15px; font-weight: bold;"
            )

        # HM30 Link Alarm (> 2.0 s without data when connected_requested)
        age = cs.get("last_rx_age_s")
        alarm_on = bool(cs.get("connected_requested") and (age is None or age > sfl.LINK_ALARM_AGE_S))
        self.lbl_link_alarm.setVisible(alarm_on)
        if alarm_on:
            age_txt = f"{age:.1f} s" if age is not None else "no data yet"
            self.lbl_link_alarm.setText(f"LINK ALARM (DRONE {did}): NO DATA FOR {age_txt} (> 2.0 s)!")
            if (now_m - self._last_alarm_mono) >= 2.5:
                self._last_alarm_mono = now_m
                sfl.play_alarm_sound_async()

        # Telemetry & HM30 metrics
        med = cs.get("medium") or "disconnected"
        self.hm_vals["medium"].setText(f"{med} ({cs.get('port') or '--'})")
        self.hm_vals["mode"].setText(f"{tel.get('mode') or '--'} | {'ARMED' if tel.get('armed') else 'DISARMED'}")
        ls_map = {1: "ON_GROUND", 2: "IN_AIR", 3: "TAKEOFF", 4: "LANDING"}
        ls = ls_map.get(ss.get("landed_state"), "--")
        alt = tel.get("rel_alt_m")
        self.hm_vals["alt"].setText(f"{alt:.1f} m ({ls})" if alt is not None else f"-- ({ls})")
        batt = tel.get("battery_pct")
        self.hm_vals["gps"].setText(
            f"{tel.get('gps_fix') or '--'} | {tel.get('satellites') or 0} sats | {f'{batt:.0f}%' if batt is not None else '--'}"
        )
        self.hm_vals["lost"].setText(str(cs.get("msg_lost_count", 0)))
        dly = cs.get("hb_delay_ms")
        self.hm_vals["delay"].setText(f"{dly:.0f} ms" if dly is not None else "--")
        self.hm_vals["rate"].setText(f"{cs.get('rx_bps', 0.0):.0f} B/s")
        self.hm_vals["age"].setText(f"{age:.1f} s" if age is not None else "--")

        # Confirmation timestamps
        self.lbl_sticks_ts.setText(conf.sticks_ts if conf.sticks_ts else "Not confirmed")
        self.lbl_loiter_ts.setText(conf.loiter_ts if conf.loiter_ts else "Not confirmed")
        b_ts, b_full, _ = self._backup_cache[did]
        self.lbl_backup_ts.setText(
            f"Full Parameter Backup: {b_ts}" if (b_ts and b_full) else "Full Parameter Backup: MISSING (make on SERVICE page)"
        )
        if conf.unlock_ts and conf.unlock_mono is not None:
            rem = max(0.0, sfl.UNLOCK_EXPIRY_S - (now_m - conf.unlock_mono))
            self.lbl_unlock_ts.setText(f"Unlocked {conf.unlock_ts} ({rem:.0f}s left)")
        else:
            self.lbl_unlock_ts.setText("Locked")

        # Gate evaluation
        unlocked, missing = self._is_lock_open_for(did)
        pilot_has = (ctrl == "PILOT HAS CONTROL")
        self.btn_arm.setEnabled(unlocked and not pilot_has)
        self.btn_takeoff.setEnabled(unlocked and not pilot_has and not self._takeoff_active[did])
        if unlocked and not pilot_has:
            self.lbl_lock_hdr.setText(f"ARM / TAKE OFF GATE — DRONE {did}: UNLOCKED")
            self.lbl_lock_hdr.setStyleSheet("color: #34d399; font-size: 13px; font-weight: bold;")
            self.lbl_missing.setText("All checks passed.")
            self.lbl_missing.setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        else:
            self.lbl_lock_hdr.setText(f"ARM / TAKE OFF GATE — DRONE {did}: LOCKED")
            self.lbl_lock_hdr.setStyleSheet("color: #f87171; font-size: 13px; font-weight: bold;")
            items = list(missing)
            if pilot_has:
                items.insert(0, "PILOT HAS CONTROL")
            self.lbl_missing.setText("\n".join(f"- {m}" for m in items) if items else "Locked")
            self.lbl_missing.setStyleSheet("color: #fca5a5; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")

        # Small Autonomous Mission map & link-loss behavior readout
        params = ss.get("params") or {}
        home = self._sm_home[did]
        wps = self._sm_wps[did]
        frad = float(params.get("FENCE_RADIUS") or 0.0) if (int(params.get("FENCE_TYPE") or 0) & 2) else 0.0
        self.sm_map.set_state(
            home_lat=home[0] if home else None,
            home_lon=home[1] if home else None,
            drone_lat=tel.get("lat"),
            drone_lon=tel.get("lon"),
            waypoints=wps,
            fence_poly=self._sm_fence[did],
            fence_radius=frad,
        )
        ver_txt = "VERIFIED READY" if self._sm_verified[did] else "not uploaded/verified"
        self.lbl_sm_info.setText(
            f"Launch GPS: {f'{home[0]:.6f}, {home[1]:.6f}' if home else 'NOT SET'} | "
            f"Waypoints: {len(wps)}/6 | Status: {ver_txt}"
        )
        self.lbl_link_loss_behavior.setText(sfl.describe_gcs_link_loss_behavior(params))
        self.btn_sm_upload.setEnabled(unlocked and not pilot_has and home is not None and 1 <= len(wps) <= 6)
        self.btn_sm_start.setEnabled(unlocked and not pilot_has and self._sm_verified[did] and not self._sm_active[did])
