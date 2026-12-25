"""SINGLE DRONE FLIGHT page for first real-drone supervised flights & SITL testing."""
import math
import threading
import time

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (
    QCheckBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from gcs import error_help
from gcs import flight_logic as fl
from gcs import logic
from gcs.live_panel import LiveTelemetryPanel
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
    goto_page = pyqtSignal(str, int)            # page name from error_help.lock_item_page, did

    def __init__(self, hub, parent=None, backup_dir: str = sl.DEFAULT_BACKUP_DIR):
        super().__init__(parent)
        self.hub = hub
        self.backup_dir = backup_dir
        self.selected_did = 1
        self._conf = {
            1: sfl.DroneConfirmationState(),
            2: sfl.DroneConfirmationState(),
        }
        self._why = {1: "", 2: ""}               # explanation of the last failed action, per drone
        self._why_seq = {1: 0, 2: 0}
        self._link_good_since = {1: None, 2: None}
        self._last_params = {1: {}, 2: {}}
        self._asked_all_params = {1: 0.0, 2: 0.0}
        self._last_alarm_mono = 0.0
        self._sound_ok = True
        self._sound_msg = "Sound not tested yet"
        self._backup_cache = {1: (None, None, False, {}), 2: (None, None, False, {})}   # file key, time, full, params
        # Part B: Small Autonomous Mission state per drone
        self._sm_home = {1: None, 2: None}       # (lat, lon)
        self._sm_wps = {1: [], 2: []}            # [(lat, lon), ...] 1..6
        self._sm_fence = {1: [], 2: []}          # [(lat, lon), ...]
        self._sm_rev = {1: 0, 2: 0}              # +1 on every edit
        self._sm_sent = {1: None, 2: None}       # what was uploaded and read back
        self._sm_vals = {x: {"alt": sfl.SMALL_MISSION_DEFAULT_ALT_M, "spd": sfl.SMALL_MISSION_DEFAULT_SPEED_MS}
                         for x in (1, 2)}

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

        # LAND / RETURN HOME / ABORT progress, until the drone REPORTS the new mode
        cmd_row = QHBoxLayout()
        self.lbl_mode_cmd = QLabel("")
        self.lbl_mode_cmd.setWordWrap(True)
        self.lbl_mode_cmd.setVisible(False)
        self.btn_stop_sending = QPushButton("STOP SENDING")
        self.btn_stop_sending.setVisible(False)
        self.btn_stop_sending.setStyleSheet(
            "QPushButton { background-color: #1e293b; color: #ffffff; border: 2px solid #f59e0b; "
            "border-radius: 6px; padding: 8px 12px; font-weight: bold; }")
        self.btn_stop_sending.clicked.connect(
            lambda: self.hub.stop_mode_command(self.selected_did, "stopped by operator"))
        cmd_row.addWidget(self.lbl_mode_cmd, 1)
        cmd_row.addWidget(self.btn_stop_sending)
        root.addLayout(cmd_row)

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
        self.lbl_why = QLabel("")
        self.lbl_why.setWordWrap(True)
        self.lbl_why.setTextFormat(Qt.PlainText)
        self.lbl_why.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.lbl_why.setStyleSheet(
            "background-color: #1c1407; color: #fde68a; border: 1px solid #f59e0b; "
            "border-radius: 5px; padding: 6px 8px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;"
        )
        self.lbl_why.setVisible(False)
        al.addWidget(self.lbl_why)
        mid.addWidget(act_box, 1)

        # Right: Unified LiveTelemetryPanel + HM30 Link Health
        hm_box = QFrame()
        hm_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 8px;")
        hl = QVBoxLayout(hm_box)
        hl.setContentsMargins(8, 8, 8, 8)
        hl.setSpacing(6)
        self.live_panel = LiveTelemetryPanel(1, "#38bdf8", collapsible=False)
        hl.addWidget(self.live_panel)

        hhdr = QLabel("HM30 RADIO LINK HEALTH")
        hhdr.setStyleSheet("color: #e2e8f0; font-size: 11px; font-weight: bold;")
        hl.addWidget(hhdr)

        hg = QGridLayout()
        hg.setHorizontalSpacing(8)
        hg.setVerticalSpacing(3)
        self.hm_vals = {}
        hm_fields = (
            ("medium", "Connection"),
            ("lost", "Messages Lost"),
            ("delay", "HB Delay"),
            ("rate", "Data Rate"),
            ("age", "Last Message"),
        )
        for r, (k, title) in enumerate(hm_fields):
            kl = QLabel(title + ":")
            kl.setStyleSheet("color: #94a3b8; font-size: 10px;")
            vl = QLabel("--")
            vl.setStyleSheet("color: #e2e8f0; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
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
        chdr = QLabel("PILOT TESTS (TODAY)")
        chdr.setStyleSheet("color: #e2e8f0; font-size: 13px; font-weight: bold;")
        cl.addWidget(chdr)

        self.lbl_sticks_ts, self.lbl_loiter_ts = QLabel(""), QLabel("")
        for lb in (self.lbl_sticks_ts, self.lbl_loiter_ts):
            lb.setWordWrap(True)
            lb.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
            cl.addWidget(lb)

        self.lbl_backup_ts = QLabel("Full Parameter Backup: Not checked")
        self.lbl_backup_ts.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        cl.addWidget(self.lbl_backup_ts)

        self.chk_expert = QCheckBox("EXPERT MODE: warnings do not block")
        self.chk_expert.setChecked(True)
        self.chk_expert.setStyleSheet("color: #fbbf24; font-size: 11px; font-weight: bold;")
        self.chk_expert.toggled.connect(lambda _on: self.refresh_ui())
        cl.addWidget(self.chk_expert)
        cl.addStretch(1)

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
        ll.addWidget(self.lbl_missing)
        self.lock_rows = []                     # (frame, label, button), reused so that a click is never lost
        self._lock_lay = QVBoxLayout()
        self._lock_lay.setSpacing(4)
        ll.addLayout(self._lock_lay)
        self.lbl_warnings = QLabel("")
        self.lbl_warnings.setWordWrap(True)
        self.lbl_warnings.setTextFormat(Qt.PlainText)
        self.lbl_warnings.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        ll.addWidget(self.lbl_warnings)
        ll.addStretch(1)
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
        self.sp_sm_alt.valueChanged.connect(lambda v: self._on_sm_value("alt", v))
        self.sp_sm_spd = QDoubleSpinBox()
        self.sp_sm_spd.setRange(0.5, 25.0)
        self.sp_sm_spd.setValue(sfl.SMALL_MISSION_DEFAULT_SPEED_MS)
        self.sp_sm_spd.setSuffix(" m/s")
        self.sp_sm_spd.valueChanged.connect(lambda v: self._on_sm_value("spd", v))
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
        for sp, k in ((self.sp_sm_alt, "alt"), (self.sp_sm_spd, "spd")):
            sp.blockSignals(True)          # each drone keeps its own height and speed
            sp.setValue(self._sm_vals[self.selected_did][k])
            sp.blockSignals(False)
        self.live_panel.set_drone(self.selected_did)
        self.refresh_ui()

    def _invalidate_sm_upload(self, did: int = None):
        x = did or self.selected_did
        self._sm_rev[x] += 1
        self._sm_sent[x] = None

    def _on_sm_value(self, key: str, value: float):
        self._sm_vals[self.selected_did][key] = float(value)
        self._invalidate_sm_upload()

    def _sm_block_reason(self, did: int) -> str:
        """'' only if exactly the shown mission is on the drone and it still stands on its launch point."""
        sent = self._sm_sent[did]
        if sent is None or sent["rev"] != self._sm_rev[did]:
            return "Upload & verify mission first."
        if sent["epoch"] != self.hub.service_snapshot(did)["conn_epoch"]:
            return "Drone reconnected or rebooted: upload & verify again."
        tel = self.hub.drones[did].snapshot()
        if tel.get("lat") is None or self.hub.data_age(did, "position") > 2.0:
            return "No live position from the drone."
        return ""

    def _sm_warnings(self, did: int) -> list:
        """Warnings about the shown mission: values, fence, and distance from its launch point."""
        home, wps, sent = self._sm_home[did], self._sm_wps[did], self._sm_sent[did]
        if home is None or not wps:
            return []
        _blocks, warns = sfl.validate_small_mission(
            home[0], home[1], wps, self._sm_vals[did]["alt"], self._sm_vals[did]["spd"],
            params=self.hub.service_snapshot(did).get("params") or {}, fence_poly=self._sm_fence[did],
            require_fence_param=not self.hub.is_proven_sim(did))
        tel = self.hub.drones[did].snapshot()
        if sent is not None and tel.get("lat") is not None:
            d = sfl.geo_dist_m(sent["home"], (tel["lat"], tel["lon"]))
            if d > sfl.SMALL_MISSION_MAX_MOVED_M:
                (hl, ho), dl, do = sent["home"], tel["lat"], tel["lon"]
                warns.append(f"Drone is {d:.0f} m from the uploaded launch point. The mission LANDS at {hl:.6f}, {ho:.6f}: "
                             f"{d:.0f} m {sfl.compass_word(dl, do, hl, ho)} of the drone, not where it stands now")
        return warns

    def _moved_from_launch(self, did: int) -> bool:
        sent, tel = self._sm_sent[did], self.hub.drones[did].snapshot()
        return (sent is not None and tel.get("lat") is not None
                and sfl.geo_dist_m(sent["home"], (tel["lat"], tel["lon"])) > sfl.SMALL_MISSION_MAX_MOVED_M)

    def _reupload_from_here(self, did: int):
        """New launch and landing point = where the drone stands. Fence and waypoints are checked again before the
        upload and shown after it. It never starts by itself: the operator reads them and presses START again."""
        if not self._set_launch_from_drone(did):
            return
        self.refresh_ui()
        self._sm_upload_for(did, reread_fence=True)

    def _on_sm_use_gps(self):
        did = self.selected_did
        if not self._set_launch_from_drone(did):
            return

        def fetch_f():
            self._sm_fence[did] = self.hub.fetch_drone_fence(did)
        threading.Thread(target=fetch_f, daemon=True, name=f"FetchFence{did}").start()
        self.refresh_ui()

    def _set_launch_from_drone(self, did: int) -> bool:
        tel = self.hub.drones[did].snapshot()
        gf = (tel.get("gps_fix") or "").upper()
        lat, lon = tel.get("lat"), tel.get("lon")
        if not tel.get("link_ok") or self.hub.data_age(did, "position") > 2.0 or gf not in sfl.GOOD_GPS_FIXES or lat is None or lon is None or (abs(lat) < 1e-5 and abs(lon) < 1e-5):
            QMessageBox.warning(self, f"No GPS Fix — DRONE {did}", "Need fresh 3D FIX (or better) GPS from the drone.")
            return False
        self._sm_home[did] = (float(lat), float(lon))
        self._invalidate_sm_upload(did)
        self.action_status.emit(did, f"Launch set from drone GPS ({lat:.6f}, {lon:.6f})", "#34d399")
        return True

    def _on_sm_map_click(self, lat: float, lon: float):
        did = self.selected_did
        self._sm_wps[did].append((lat, lon))
        self._invalidate_sm_upload(did)
        self.refresh_ui()

    def _on_sm_undo(self):
        did = self.selected_did
        if self._sm_wps[did]:
            self._sm_wps[did].pop()
            self._invalidate_sm_upload(did)
            self.refresh_ui()

    def _on_sm_clear(self):
        did = self.selected_did
        self._sm_wps[did].clear()
        self._invalidate_sm_upload(did)
        self.refresh_ui()

    def _on_sm_upload(self):
        self._sm_upload_for(self.selected_did)

    def _sm_upload_for(self, did: int, reread_fence: bool = False):
        ok, missing = self._is_lock_open_for(did)
        if not ok:
            return QMessageBox.warning(self, f"UPLOAD LOCKED — DRONE {did}", "\n".join(missing))
        home = self._sm_home[did]
        if home is None:
            return QMessageBox.warning(self, "No Launch GPS", "Click 'USE DRONE GPS' first.")
        ss = self.hub.service_snapshot(did)
        cs = self.hub.get_conn_snapshot(did)
        alt_m, spd_ms = self._sm_vals[did]["alt"], self._sm_vals[did]["spd"]
        rev, wps = self._sm_rev[did], list(self._sm_wps[did])
        blocks, _warns = sfl.validate_small_mission(
            home[0], home[1], wps, alt_m, spd_ms,
            params=ss.get("params") or {},
            fence_poly=self._sm_fence[did],
            require_fence_param=(cs.get("medium") != "simulator"),
        )                                    # warnings are shown in the checklist and asked once, at START
        if blocks:
            return QMessageBox.warning(self, f"Mission Blocked — DRONE {did}", "\n".join(f"- {b}" for b in blocks))
        items = sfl.build_small_mission_items(home[0], home[1], wps, alt_m, spd_ms)
        self._sm_sent[did] = None
        epoch = ss["conn_epoch"]

        def work():
            if reread_fence:
                self.action_status.emit(did, "Reading the drone's fence again...", "#38bdf8")
                self._sm_fence[did] = self.hub.fetch_drone_fence(did)
                bad, _w = sfl.validate_small_mission(
                    home[0], home[1], wps, alt_m, spd_ms, params=self.hub.service_snapshot(did).get("params") or {},
                    fence_poly=self._sm_fence[did], require_fence_param=not self.hub.is_proven_sim(did))
                if bad:
                    return self.action_status.emit(did, "NOT UPLOADED: " + "; ".join(bad), "#f87171")
            self.action_status.emit(did, "Uploading & reading back small mission...", "#38bdf8")
            u_ok, msg = self.hub.upload_small_mission(did, items)
            if u_ok and self._sm_rev[did] != rev:
                u_ok, msg = False, "Mission was CHANGED during the upload: upload again."
            if u_ok:
                self._sm_sent[did] = {"rev": rev, "home": home, "alt": alt_m, "items": items, "epoch": epoch}
            if u_ok and reread_fence:
                left = self._sm_warnings(did)
                msg = (f"RE-UPLOADED: lands at {home[0]:.6f}, {home[1]:.6f}, where the drone stands. Fence and waypoints checked again: "
                       + ("; ".join(left) if left else "no warnings") + ". Press START MISSION again.")
            self.action_status.emit(did, msg, "#34d399" if u_ok else "#f87171")
        threading.Thread(target=work, daemon=True, name=f"SMUpload{did}").start()

    def _on_sm_start(self):
        did = self.selected_did
        why = self._sm_block_reason(did)
        if why:
            return QMessageBox.warning(self, f"START BLOCKED — DRONE {did}", why)
        if not self._may_start(did, "START MISSION"):
            return
        alt_m = self._sm_sent[did]["alt"]
        threading.Thread(target=self._run_small_mission_seq, args=(did, alt_m), daemon=True, name=f"SMStart{did}").start()

    def _run_small_mission_seq(self, did: int, target_alt: float):
        run = self.hub.begin_run(did, "SMALL MISSION")
        try:
            sent = self._sm_sent[did]
            why = self._sm_block_reason(did)
            if not why:
                ok_v, v_msg = self.hub.verify_small_mission(did, sent["items"])
                why = "" if ok_v else f"Mission on the drone is not the uploaded one ({v_msg})"
            if why:
                return self.action_status.emit(did, f"START stopped: {why}", "#f87171")
            if not self._climb(did, target_alt, run):
                return

            # Hold 10 s in GUIDED before switching to AUTO
            t_hold = time.monotonic()
            while (time.monotonic() - t_hold) < sfl.SMALL_MISSION_HOLD_S:
                if self._stopped(did, run):
                    return
                if not self.hub.drones[did].is_link_ok():
                    return self._fail(did, run, "Link lost during 10 s hold")
                rem = max(0.0, sfl.SMALL_MISSION_HOLD_S - (time.monotonic() - t_hold))
                self.action_status.emit(did, f"Small Mission: Holding in GUIDED ({rem:.0f}s before AUTO)...", "#a78bfa")
                time.sleep(0.25)

            ok, why = self.hub.confirm_control(did, "GUIDED", run=run)
            if not ok:
                return self._fail(did, run, f"Control not confirmed before AUTO ({why})")
            self.action_status.emit(did, "Small Mission: Switching to AUTO...", "#38bdf8")
            ok, why = self._set_mode(did, 3, "AUTO", run)
            if not ok:
                return self._fail(did, run, f"AUTO failed ({why})")
            self.action_status.emit(did, "Small Mission: AUTO started!", "#34d399")
        finally:
            self.hub.end_run(did, run)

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

    def _load_backup(self, did: int) -> tuple:
        """(time, full, params) of the newest backup FILE. Read again whenever a newer file appears."""
        key = sl.latest_backup_key(did, self.backup_dir)
        if key != self._backup_cache[did][0]:
            rec = sl.load_latest_backup(did, self.backup_dir) or {}
            par = rec.get("params") or {}
            n = int(rec.get("full_count") or 0)
            full = n > 0 and len(par) >= n and int(rec.get("drone_id") or 0) == did
            self._backup_cache[did] = (key, rec.get("timestamp_human"), full, par)
        return self._backup_cache[did][1:]

    def _is_lock_open_for(self, did: int) -> tuple:
        blocks = self._checks_for(did)[0]
        return (not blocks), blocks

    def _checks_for(self, did: int, what: str = "") -> tuple:
        """(blockers, warnings) now. what = 'TAKE OFF' or 'START MISSION' adds the warnings of that action."""
        blocks, warns = self._basic_checks(did)
        warns += self._action_warnings(did, what)
        if not self.chk_expert.isChecked():
            blocks, warns = blocks + [f"{w} (EXPERT MODE is off)" for w in warns], []
        return blocks, warns

    def _action_warnings(self, did: int, what: str) -> list:
        if what == "TAKE OFF":
            alt = float(self.sp_alt.value())
            return [w for w in (sfl.check_takeoff_height_warning(alt).split("\n")[0],
                                sfl.fence_height_warning(alt, self.hub.service_snapshot(did).get("params") or {})) if w]
        return self._sm_warnings(did) if what == "START MISSION" else []

    def _basic_checks(self, did: int) -> tuple:
        cs = self.hub.get_conn_snapshot(did)
        ss = self.hub.service_snapshot(did)
        tel = ss["telemetry"]
        other_id = 2 if did == 1 else 1
        other_tel = self.hub.drones[other_id].snapshot()
        is_sim = self.hub.is_proven_sim(did)
        now_m = time.monotonic()
        cont_s = (now_m - self._link_good_since[did]) if (cs.get("link_ok") and self._link_good_since[did]) else 0.0
        b_ts, b_full, b_params = self._load_backup(did)
        params = ss.get("params") or {}
        unread = sum(1 for n in b_params if n not in params)

        ts = ss.get("msg_ts") or {}
        stale = [name for kind, name in (("position", "position"), ("gps_raw", "GPS"), ("sys_status", "battery/sensors"),
                                         ("landed_state", "landed state"), ("rc", "radio controller"))
                 if not fl.is_msg_fresh(ts, kind, now_m, bool(cs.get("link_ok")))]
        enabled, health = ss["sensors_enabled"], ss["sensors_health"]
        pa_bit = 1 << 28
        prearm_ok = bool(health & pa_bit) if (enabled & pa_bit) else None
        rc_fs = any(
            (now_m - float(t)) <= 5.0 and "radio failsafe" in (txt or "").lower() and sfl.is_active_failsafe_text(txt)
            for t, txt in (ss.get("statustexts_mono") or ())
        ) or bool(enabled & (1 << 16) and not health & (1 << 16))     # MAV_SYS_STATUS_SENSOR_RC_RECEIVER
        serial = (cs.get("port") or "").startswith("/dev/")
        kind = logic.detect_usb_device_kind(cs.get("port") or "", cs.get("usb_desc") or "", cs.get("usb_hwid") or "")["kind"]
        return sfl.evaluate_single_flight(
            did,
            is_simulator=is_sim,
            link_ok=bool(cs.get("link_ok")),
            identity_error=cs.get("identity_error") or "",
            medium=cs.get("medium") or "",
            hm30_confirmed=bool(cs.get("hm30_confirmed")),
            hm30_network=logic.is_hm30_network_port(cs.get("port") or ""),
            usb_looks_like_fc=bool(cs.get("usb_looks_like_fc")),
            continuous_link_s=cont_s,
            rc_channels=ss.get("rc_channels") or [],
            rc_failsafe_active=rc_fs,
            conf_state=self._conf[did],
            gps_fix=tel.get("gps_fix") or "",
            satellites=tel.get("satellites"),
            prearm_messages=ss.get("prearm_messages") or [],
            battery_pct=tel.get("battery_pct"),
            params=params,
            backup_ts_str=b_ts,
            backup_full=b_full,
            backup_params=b_params,
            backup_params_unread=unread,
            other_link_ok=bool(other_tel.get("link_ok")),
            other_armed=bool(other_tel.get("armed")),
            battery_v=tel.get("battery_v"),
            battery_cells=fl.load_battery_cells().get(did, fl.DEFAULT_CELL_COUNT),
            now_mono=now_m,
            stale=stale,
            prearm_ok=prearm_ok,
            airborne=self.hub.air_state(did),
            serial_unknown=serial and kind == "unknown_serial",
            hdop=ss.get("hdop"),
        )

    def _control_state_for(self, did: int) -> str:
        return self.hub.ctrl[did].label()

    def _confirm_if_pilot(self, did: int, action_label: str) -> bool:
        # Only ask when the drone reports it NOW. On a lost link the command must not wait for a question.
        if self.hub.drones[did].is_link_ok() and sfl.is_pilot_label(self._control_state_for(did)):
            ans = QMessageBox.warning(
                self, f"PILOT HAS CONTROL — DRONE {did}",
                f"PILOT HAS CONTROL on DRONE {did}.\nSending {action_label} will take control away from the pilot.\n\nProceed?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
            )
            return ans == QMessageBox.Yes
        return True

    def _may_start(self, did: int, what: str) -> bool:
        """Blockers, control and running actions first, then ONE question that lists all warnings."""
        if not self._nothing_blocks(did, what):
            return False
        warns = self._checks_for(did, what)[1]
        if not warns:
            return True
        moved = what == "START MISSION" and self._moved_from_launch(did)
        answer = self._ask_fly_anyway(did, what, warns, moved)
        if answer == "RE-UPLOAD":
            if self._nothing_blocks(did, what):
                self._reupload_from_here(did)
            return False
        if not answer:
            return False
        self.hub.logger.log_command("FLY_ANYWAY", did, "CONFIRMED",
                                    f"{what} at {sfl.now_timestamp_str()} | warnings shown: " + " | ".join(warns))
        # The box can stay open for minutes: check again. Blockers stop it, and there is no second question.
        return self._nothing_blocks(did, what)

    def _ask_fly_anyway(self, did: int, what: str, warns: list, offer_reupload: bool = False):
        """True = FLY ANYWAY, False = CANCEL, "RE-UPLOAD" = RE-UPLOAD FROM HERE."""
        box = QMessageBox(QMessageBox.Warning, f"{what} WARNINGS — DRONE {did}",
                          f"{what} DRONE {did} with {len(warns)} warning(s):\n\n" + "\n".join(f"- {w}" for w in warns),
                          parent=self)
        box.setTextFormat(Qt.PlainText)
        # One role for all, so that every desktop keeps this order
        again = box.addButton("RE-UPLOAD FROM HERE", QMessageBox.ActionRole) if offer_reupload else None
        fly = box.addButton("FLY ANYWAY", QMessageBox.ActionRole)
        cancel = box.addButton("CANCEL", QMessageBox.ActionRole)
        box.setDefaultButton(again or cancel)
        box.setEscapeButton(cancel)
        box.exec_()
        if again is not None and box.clickedButton() is again:
            return "RE-UPLOAD"
        return box.clickedButton() is fly

    def _nothing_blocks(self, did: int, what: str) -> bool:
        missing = self._checks_for(did, what)[0]
        if missing:
            QMessageBox.warning(self, f"{what} LOCKED — DRONE {did}", "\n".join(missing))
            return False
        ctrl = self._control_state_for(did)
        if ctrl != "GCS":
            QMessageBox.warning(self, f"{what} STOPPED — DRONE {did}", f"{ctrl}\nThe GCS does not take control back by itself.")
            return False
        busy = self.hub.active_run(did)
        if busy:
            QMessageBox.warning(self, f"{what} STOPPED — DRONE {did}", f"{busy} is still running.")
            return False
        return True

    def _clear_why(self, did: int):
        self._why_seq[did] += 1
        self._why[did] = ""

    def _explain(self, did: int, cmd_id: int, why: str, since_mono: float, label: str):
        """Fill the explanation box from its own thread, so that LAND / DISARM after a failure never waits for it."""
        seq = self._why_seq[did]

        def work():
            txt = self.hub.explain_failure(did, cmd_id, why, since_mono, label=label)
            if self._why_seq[did] == seq:       # a newer action has started: its result matters now
                self._why[did] = txt
        threading.Thread(target=work, daemon=True, name=f"SFWhy{did}").start()

    # ---- steps used by ARM, TAKE OFF and START MISSION (worker threads)
    def _stopped(self, did: int, run) -> bool:
        """True if a newer action cancelled this one or the drone reports a mode we did not command."""
        if run.cancelled.is_set():
            self.action_status.emit(did, f"{run.name} stopped ({run.why})", "#fbbf24")
            return True
        if self.hub.ctrl[did].lost_to_other():
            self.action_status.emit(did, f"{self._control_state_for(did)} — {run.name} stopped, nothing sent", "#fbbf24")
            return True
        return False

    def _fail(self, did: int, run, reason: str) -> bool:
        if not self._stopped(did, run):
            self.action_status.emit(did, f"{reason}: checking who has control...", "#f87171")
            self.hub.auto_land_or_disarm(did, reason, lambda t, c: self.action_status.emit(did, t, c), run)
        return False

    def _set_mode(self, did: int, num: int, name: str, run) -> tuple:
        """Send a mode and wait until the drone REPORTS it. (ok, why)"""
        ctrl = self.hub.ctrl[did]
        why = "no answer"
        for _ in range(3):
            with self.hub.run_locks[did]:
                if run.cancelled.is_set():
                    return False, "CANCELLED"
                if ctrl.expected != name or ctrl.lost_to_other():
                    ctrl.command(name)
            ok, res, why = self.hub.send_command_long_ack(did, 176, p1=1, p2=float(num), timeout=2.0, run=run)
            if ok:
                end = time.monotonic() + 4.0
                while time.monotonic() < end:
                    if run.cancelled.is_set():
                        return False, "CANCELLED"
                    if ctrl.is_ours(name):
                        return True, "OK"
                    if ctrl.lost_to_other():
                        return False, "drone reports another mode"
                    time.sleep(0.05)
                return False, f"drone does not report {name}"
            if res is not None or ctrl.lost_to_other() or why == "CANCELLED":
                break
        ctrl.command_failed()
        return False, why

    def _arm(self, did: int, run) -> bool:
        """GUIDED (reported by the drone) -> all locks again -> ARM -> armed (reported by the drone)."""
        self.hub.stop_mode_command(did, f"{run.name} pressed")
        self.hub.arm_origin[did] = "single_flight"
        self.action_status.emit(did, "Setting GUIDED...", "#38bdf8")
        was_armed = bool(self.hub.drones[did].armed)
        self._clear_why(did)
        t0 = time.monotonic()
        ok, why = self._set_mode(did, 4, "GUIDED", run)
        if not ok:
            if not self._stopped(did, run):
                self._explain(did, 176, why, t0, "MODE CHANGE to GUIDED (needed before ARM)")
                self.action_status.emit(did, f"GUIDED not confirmed ({why}): ARM not sent", "#f87171")
            return False
        ok, missing = self._is_lock_open_for(did)
        if not ok:
            self.action_status.emit(did, f"LOCK CLOSED before ARM: {'; '.join(missing)}", "#f87171")
            return False
        if was_armed:
            return True
        ok, why = self.hub.confirm_control(did, "GUIDED", run=run)
        if not ok:
            self.action_status.emit(did, f"NOT armed. Control not confirmed ({error_help.control_why(why)})", "#f87171")
            return False
        self.action_status.emit(did, "Arming...", "#38bdf8")
        t0 = time.monotonic()
        ok, _, why = self.hub.send_command_long_ack(did, 400, p1=1.0, p2=0.0, timeout=3.0, run=run)
        if not ok:
            self._explain(did, 400, why, t0, "ARM")
            return self._fail(did, run, f"ARM refused ({why})")
        end = time.monotonic() + 4.0
        while time.monotonic() < end:
            if self._stopped(did, run):
                return False
            if self.hub.drones[did].armed:
                return True
            time.sleep(0.05)
        return self._fail(did, run, "Drone never reported ARMED")

    def _climb(self, did: int, target_alt: float, run) -> bool:
        """Arm, take off and wait for the height. True only if the height was really reached."""
        if not self._arm(did, run):
            return False
        # ArduCopter accepts NAV_TAKEOFF in LOITER too, so prove GUIDED and ground right before sending it.
        ok, why = self.hub.confirm_control(did, "GUIDED", run=run)
        if not ok:
            return self._fail(did, run, f"Control not confirmed before take-off ({error_help.control_why(why)})")
        if self.hub.air_state(did) != "GROUND":
            self.action_status.emit(did, "Drone is not on the ground: TAKE OFF not sent", "#f87171")
            return False
        self.action_status.emit(did, f"Take-off to {target_alt:.1f} m...", "#38bdf8")
        t_sent = time.monotonic()
        ok, _, why = self.hub.send_command_long_ack(did, 22, p7=target_alt, timeout=3.0, run=run)
        if not ok:
            self._explain(did, 22, why, t_sent, "TAKE OFF")
            return self._fail(did, run, f"TAKEOFF not accepted ({why})")
        limit = max(25.0, 15.0 + target_alt / 0.8)
        near = max(target_alt - 0.7, target_alt * 0.85)
        t0 = time.monotonic()
        while time.monotonic() - t0 < limit:
            if self._stopped(did, run):
                return False
            if not self.hub.drones[did].is_link_ok():
                return self._fail(did, run, "Link lost during take-off")
            alt, age = self.hub.drones[did].rel_alt_m, self.hub.data_age(did, "position")
            if alt is not None and age < time.monotonic() - t_sent and age <= 1.5 and alt >= near:
                self.action_status.emit(did, f"Reached {alt:.1f} m — holding in GUIDED", "#34d399")
                return True
            time.sleep(0.1)
        return self._fail(did, run, f"Height did not reach {target_alt:.1f} m within {limit:.0f} s")

    def _on_arm_clicked(self):
        did = self.selected_did
        if not self._may_start(did, "ARM"):
            return

        def work():
            run = self.hub.begin_run(did, "ARM")
            try:
                if self._arm(did, run):
                    self.action_status.emit(did, "ARMED in GUIDED", "#34d399")
            finally:
                self.hub.end_run(did, run)
        threading.Thread(target=work, daemon=True, name=f"SFArm{did}").start()

    def _on_takeoff_clicked(self):
        did = self.selected_did
        target_alt = float(self.sp_alt.value())
        if not self._may_start(did, "TAKE OFF"):
            return
        threading.Thread(target=self._run_takeoff_seq, args=(did, target_alt), daemon=True, name=f"SFTakeoff{did}").start()

    def _run_takeoff_seq(self, did: int, target_alt: float):
        run = self.hub.begin_run(did, "TAKE OFF")
        try:
            self._climb(did, target_alt, run)
        finally:
            self.hub.end_run(did, run)

    def _on_hold_clicked(self):
        did = self.selected_did
        if not self._confirm_if_pilot(did, "HOLD (GUIDED)"):
            return
        self.hub.stop_mode_command(did, "HOLD pressed")
        run = self.hub.begin_run(did, "HOLD")
        bad = "Use LAND, or PILOT: TAKE OVER."

        def work():
            # HOLD = stop and stay in GUIDED (never LOITER or BRAKE)
            try:
                if self.hub.air_state(did) == "GROUND":
                    return self.action_status.emit(did, "HOLD not sent: drone is on the ground (earlier action stopped)", "#fbbf24")
                self.action_status.emit(did, "HOLD: setting GUIDED...", "#a78bfa")
                ok, why = self._set_mode(did, 4, "GUIDED", run)
                if not ok:
                    return self.action_status.emit(did, f"HOLD NOT CONFIRMED ({why}). {bad}", "#f87171")
                tel = self.hub.drones[did].snapshot()
                conn = self.hub.conns.get(did)
                if (conn is None or self.hub.data_age(did, "position") > 1.5
                        or None in (tel.get("lat"), tel.get("lon"), tel.get("rel_alt_m"))):
                    return self.action_status.emit(did, f"HOLD NOT CONFIRMED (no live position). {bad}", "#f87171")
                alt = float(tel["rel_alt_m"])
                with self.hub.run_locks[did]:
                    if run.cancelled.is_set():
                        return
                    with self.hub.send_locks[did]:
                        conn.mav.set_position_target_global_int_send(
                            0, did, 1,
                            6,       # MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
                            0b0000111111111000,  # pos only
                            int(round(float(tel["lat"]) * 1e7)),
                            int(round(float(tel["lon"]) * 1e7)),
                            alt, 0, 0, 0, 0, 0, 0, 0, 0,
                        )
                # Believe it only when the drone reports that it stopped moving for 1 s
                still, end = None, time.monotonic() + 10.0
                while time.monotonic() < end:
                    if self._stopped(did, run):
                        return
                    d = self.hub.drones[did]
                    fresh = self.hub.data_age(did, "position") <= 1.0
                    if fresh and abs(d.climb_rate or 0.0) < 0.4 and (d.speed_h or 0.0) < 0.7:
                        still = still or time.monotonic()
                        if time.monotonic() - still >= 1.0:
                            return self.action_status.emit(did, f"HOLD CONFIRMED at {d.rel_alt_m:.1f} m (GUIDED)", "#34d399")
                    else:
                        still = None
                    time.sleep(0.05)
                self.action_status.emit(did, f"HOLD NOT CONFIRMED (drone still moving). {bad}", "#f87171")
            except Exception as e:
                self.action_status.emit(did, f"HOLD NOT CONFIRMED ({e}). {bad}", "#f87171")
            finally:
                self.hub.end_run(did, run)
        threading.Thread(target=work, daemon=True, name=f"SFHold{did}").start()

    def _on_land_clicked(self):
        did = self.selected_did
        if self._confirm_if_pilot(did, "LAND"):
            self.hub.command_mode_until_confirmed(did, "LAND", "LAND pressed")
            self.action_status.emit(did, "LAND: sending until the drone reports it", "#fbbf24")

    def _on_rtl_clicked(self):
        did = self.selected_did
        if self._confirm_if_pilot(did, "RETURN HOME (RTL)"):
            self.hub.command_mode_until_confirmed(did, "RTL", "RETURN HOME pressed")
            self.action_status.emit(did, "RETURN HOME: sending until the drone reports it", "#fbbf24")

    def _on_disarm_clicked(self):
        did = self.selected_did
        self.hub.cancel_run(did, "DISARM pressed")

        def work():
            self._clear_why(did)
            t0 = time.monotonic()
            ok, _, msg = self.hub.send_command_long_ack(did, 400, p1=0.0, timeout=2.0)
            if not ok:
                self._explain(did, 400, msg, t0, "DISARM")
            self.action_status.emit(did, "DISARMED" if ok else f"DISARM refused: {msg}", "#34d399" if ok else "#f87171")
        threading.Thread(target=work, daemon=True, name=f"SFDisarm{did}").start()

    def _show_lock_rows(self, blocks: list, medium: str, port: str):
        while len(self.lock_rows) < len(blocks):
            fr = QFrame()
            fr.setStyleSheet("QFrame { border: 1px solid #7f1d1d; border-radius: 4px; }")
            lay = QHBoxLayout(fr)
            lay.setContentsMargins(6, 4, 6, 4)
            lb = QLabel("")
            lb.setWordWrap(True)
            lb.setTextFormat(Qt.PlainText)
            lb.setStyleSheet("border: none; color: #fca5a5; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
            bt = QPushButton("")
            bt.setStyleSheet("QPushButton { background-color: #0284c7; color: #ffffff; border: none; border-radius: 4px; "
                             "padding: 4px 8px; font-weight: bold; font-size: 10px; }")
            bt.clicked.connect(lambda _c=False, b=bt: self.goto_page.emit(b.property("page"), self.selected_did))
            lay.addWidget(lb, 1)
            lay.addWidget(bt, 0, Qt.AlignTop)
            self._lock_lay.addWidget(fr)
            self.lock_rows.append((fr, lb, bt))
        for i, (fr, lb, bt) in enumerate(self.lock_rows):
            fr.setVisible(i < len(blocks))
            if i < len(blocks):
                page = error_help.lock_item_page(blocks[i])
                lb.setText(error_help.format_lock_item(blocks[i], medium, port))
                bt.setProperty("page", page)
                bt.setText(f"GO TO {page}")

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
            params_x = ss_x.get("params") or {}
            old = self._last_params[x]
            # A parameter that is read for the first time is not a CHANGED parameter
            p_changed = any(n in old and abs(old[n] - v) > 1e-4 and not sfl.is_self_changing_param(n)
                            for n, v in params_x.items())
            if int(ss_x.get("conn_epoch", 0)) != self._conf[x].conn_epoch:
                self._link_good_since[x], p_changed = None, False
            self._last_params[x] = params_x
            reset_why = sfl.check_and_expire_confirmations(
                self._conf[x],
                conn_epoch=int(ss_x.get("conn_epoch", 0)),
                armed=bool(tel_x.get("armed")),
                had_flight=bool(tel_x.get("had_flight")),
                param_changed=p_changed,
            )
            if reset_why == "parameter changed":
                self.hub.pilot_tests[x].reset()          # it may be a channel or failsafe setting: test again
            self._conf[x].sticks_ts = self.hub.pilot_tests[x].sticks_ts
            self._conf[x].loiter_ts = self.hub.pilot_tests[x].loiter_ts
            if reset_why and x == self.selected_did:
                self._on_action_status(x, f"Pilot tests cleared ({reset_why})", "#fbbf24")
            # To compare with the backup, ALL parameters must be read again after each connection
            backup = self._load_backup(x)[2]
            if (cs_x.get("link_ok") and tel_x.get("armed") is False and not self.hub.is_proven_sim(x)
                    and any(n not in params_x for n in backup) and now_m - self._asked_all_params[x] > 40.0):
                self._asked_all_params[x] = now_m
                self.hub.request_all_params(x)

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
        if ctrl != "GCS" and not ctrl.startswith("FAILSAFE"):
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

        # LAND / RETURN HOME / ABORT state (the other drone is shown too: it may be the one in trouble)
        txts, bad, active = [], False, False
        for x in (did, 2 if did == 1 else 1):
            t, b, a = self.hub.mode_command_text(x)
            if t and (x == did or a):
                txts.append(t)
                bad = bad or b
                active = active or (a and x == did)
        self.lbl_mode_cmd.setText("\n".join(txts))
        self.lbl_mode_cmd.setVisible(bool(txts))
        self.btn_stop_sending.setVisible(active)
        self.lbl_mode_cmd.setStyleSheet(
            f"background-color: {'#b91c1c' if bad else '#1e3a5f'}; color: #ffffff; border: 2px solid "
            f"{'#ffffff' if bad else '#38bdf8'}; border-radius: 6px; padding: 8px; font-size: 16px; font-weight: bold;")
        if bad and (now_m - self._last_alarm_mono) >= 2.5:
            self._last_alarm_mono = now_m
            sfl.play_alarm_sound_async()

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

        # Unified Live Panel + HM30 metrics
        cells = fl.load_battery_cells()
        self.live_panel.update_from_hub(
            self.hub, did,
            cells=fl.cells_for(did, cells, self.hub.is_proven_sim(did), ss.get("params")),
            fence_poly=self._sm_fence.get(did),
            cruise_speed_ms=float(self.sp_sm_spd.value()),
            failsafe_active=fl.classify_failsafe_banner(
                did=did, real_mode=tel.get("mode") or "--", armed=bool(tel.get("armed")),
                statustexts_mono=ss.get("statustexts_mono") or [], proximity_alert=None),
        )
        med = cs.get("medium") or "disconnected"
        self.hm_vals["medium"].setText(f"{med} ({cs.get('port') or '--'})")
        self.hm_vals["lost"].setText(str(cs.get("msg_lost_count", 0)))
        dly = cs.get("hb_delay_ms")
        self.hm_vals["delay"].setText(f"{dly:.0f} ms" if dly is not None else "--")
        self.hm_vals["rate"].setText(f"{cs.get('rx_bps', 0.0):.0f} B/s")
        self.hm_vals["age"].setText(f"{age:.1f} s" if age is not None else "--")

        # Confirmation timestamps
        need = sfl.PilotTests.MIN_MOVE
        moves = ", ".join(f"ch{i} {min(m, need)}/{need}" for i, m in enumerate(self.hub.pilot_tests[did].moves(), 1))
        for lb, name, ts, how in (
                (self.lbl_sticks_ts, "Sticks", conf.sticks_ts, f"move all sticks while disarmed ({moves})"),
                (self.lbl_loiter_ts, "Loiter switch", conf.loiter_ts, "move the mode switch away and back to LOITER while disarmed")):
            lb.setText(f"{name}: READY, seen {ts}" if ts else f"{name}: CHECK, {how}")
        b_ts, b_full, _ = self._load_backup(did)
        self.lbl_backup_ts.setText(
            f"Full Parameter Backup: {b_ts}" if (b_ts and b_full) else "Full Parameter Backup: MISSING (SERVICE page: BACKUP NOW)"
        )
        # Gate evaluation
        blocks, warns = self._checks_for(did)
        alt_w, sm_w = self._action_warnings(did, "TAKE OFF"), self._action_warnings(did, "START MISSION")
        unlocked = not blocks
        pilot_has = (ctrl != "GCS")
        busy = self.hub.active_run(did)
        self.btn_arm.setEnabled(unlocked and not pilot_has and not busy)
        self.btn_takeoff.setEnabled(unlocked and not pilot_has and not busy)
        self.lbl_why.setText(self._why[did])
        self.lbl_why.setVisible(bool(self._why[did]))
        n_warn = len(warns) + len(alt_w) + len(sm_w)
        w_txt = f", {n_warn} warning(s)" if n_warn else ""
        if unlocked and not pilot_has:
            self.lbl_lock_hdr.setText(f"ARM / TAKE OFF GATE — DRONE {did}: UNLOCKED{w_txt}")
            self.lbl_lock_hdr.setStyleSheet(f"color: {'#fbbf24' if n_warn else '#34d399'}; font-size: 13px; font-weight: bold;")
            self.lbl_missing.setText("Nothing blocks. The warnings below are asked once when you press a button."
                                     if n_warn else "All checks passed.")
            self.lbl_missing.setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        else:
            self.lbl_lock_hdr.setText(
                f"ARM / TAKE OFF GATE — DRONE {did}: LOCKED ({len(blocks) + int(pilot_has)} to fix{w_txt})")
            self.lbl_lock_hdr.setStyleSheet("color: #f87171; font-size: 13px; font-weight: bold;")
            head = ["ARM and TAKE OFF stay grey until every red line is fixed."]
            if pilot_has:
                head.append(f"{ctrl}: the GCS does not take control back by itself.")
            if not self.hub.is_proven_sim(did):
                head.append("For a bench test WITHOUT propellers use SERVICE > 4. Arm & Tests.")
            self.lbl_missing.setText("\n".join(head))
            self.lbl_missing.setStyleSheet("color: #fca5a5; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        self._show_lock_rows(blocks, cs.get("medium") or "", cs.get("port") or "")
        self.lbl_warnings.setText("\n".join(
            [f"WARNING: {w}" for w in warns] + [f"WARNING (TAKE OFF): {w}" for w in alt_w]
            + [f"WARNING (MISSION): {w}" for w in sm_w]))
        self.lbl_warnings.setVisible(bool(n_warn))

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
        sm_why = self._sm_block_reason(did)
        ver_txt = "VERIFIED READY" if not sm_why else f"NOT READY: {sm_why}"
        self.lbl_sm_info.setText(
            f"Launch GPS: {f'{home[0]:.6f}, {home[1]:.6f}' if home else 'NOT SET'} | "
            f"Waypoints: {len(wps)} | Status: {ver_txt}"
        )
        self.lbl_link_loss_behavior.setText(sfl.describe_gcs_link_loss_behavior(params))
        self.btn_sm_upload.setEnabled(unlocked and not pilot_has and home is not None and len(wps) >= 1)
        self.btn_sm_start.setEnabled(unlocked and not pilot_has and not sm_why and not busy)
