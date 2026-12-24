"""PLAN page for NIDAR GCS: Load Area, 2 Launch Points (3 m apart), No-Fly Zones,
5-degree Angle + Split Optimizer, Onboard Spacing & 1m mine() Grid Check, Upload."""
import math
import os
import threading
import time

from PyQt5.QtCore import QPointF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QBrush, QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QCheckBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QLineEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from gcs import logic
import nidar_core as nc


class PlanMapWidget(QWidget):
    """Clickable offline north-up map supporting launch point and no-fly zone drawing."""

    clicked_latlon = pyqtSignal(float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.boundary = None
        self.home1 = None
        self.home2 = None
        self.home_ok = False
        self.d2_rally = None
        self.rally_ok = False
        self.wait_points = {}
        self.infos = {}
        self.div_lines = []
        self.nfz_list = []
        self.nfz_draft = []
        self.gap_pts = []
        self.overlap_pts = []
        self.live_drones = {}
        self._transform = None
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumSize(460, 400)
        self.setCursor(Qt.CrossCursor)

    def clear_routes(self):
        self.infos = {}
        self.div_lines = []
        self.gap_pts = []
        self.overlap_pts = []
        self.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton and self._transform is not None:
            fr, scale, cx_ne, cy_ne, w, h = self._transform
            e = cx_ne + (event.x() - w / 2.0) / scale
            n = cy_ne - (event.y() - h / 2.0) / scale
            lat, lon = fr.ll(n, e)
            self.clicked_latlon.emit(lat, lon)
        super().mousePressEvent(event)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QColor(9, 13, 22))

        p.setPen(QPen(QColor(22, 32, 48), 1))
        for gx in range(0, w, 48):
            p.drawLine(gx, 0, gx, h)
        for gy in range(0, h, 48):
            p.drawLine(0, gy, w, gy)

        pts = []
        if self.boundary:
            pts.extend(self.boundary)
        if self.home1:
            pts.append(self.home1)
        if self.home2:
            pts.append(self.home2)
        if self.d2_rally:
            pts.append((self.d2_rally[0], self.d2_rally[1]))
        for info in self.infos.values():
            pts.extend(info.get("waypoints", []))
        for nf in self.nfz_list:
            pts.extend(nf)
        pts.extend(self.nfz_draft)
        for ld in self.live_drones.values():
            if ld and len(ld) >= 2 and (abs(ld[0]) > 0.001 or abs(ld[1]) > 0.001):
                pts.append((ld[0], ld[1]))

        if not pts:
            self._transform = None
            p.setPen(QColor("#64748b"))
            p.setFont(QFont("DejaVu Sans", 12, QFont.Bold))
            p.drawText(self.rect(), Qt.AlignCenter, "LOAD AN AREA FILE (.kml, .kmz, .txt)")
            return

        fr = nc.LocalFrame(sum(x[0] for x in pts) / len(pts), sum(x[1] for x in pts) / len(pts))
        ne_pts = [fr.ne(lat, lon) for lat, lon in pts]
        min_n, max_n = min(x[0] for x in ne_pts), max(x[0] for x in ne_pts)
        min_e, max_e = min(x[1] for x in ne_pts), max(x[1] for x in ne_pts)
        span_n, span_e = max(max_n - min_n, 40.0), max(max_e - min_e, 40.0)
        pad = 48.0
        scale = min((w - 2 * pad) / span_e, (h - 2 * pad) / span_n)
        cx_ne, cy_ne = (min_e + max_e) / 2.0, (min_n + max_n) / 2.0
        self._transform = (fr, scale, cx_ne, cy_ne, w, h)

        def to_px(lat, lon):
            n, e = fr.ne(lat, lon)
            return QPointF(w / 2.0 + (e - cx_ne) * scale, h / 2.0 - (n - cy_ne) * scale)

        # 1. Area boundary
        if self.boundary and len(self.boundary) >= 3:
            poly = QPolygonF([to_px(lat, lon) for lat, lon in self.boundary])
            p.setBrush(QBrush(QColor(245, 158, 11, 18)))
            p.setPen(QPen(QColor("#f59e0b"), 2))
            p.drawPolygon(poly)

        # 2. No-fly zones (shaded red)
        for nf in self.nfz_list:
            if len(nf) >= 3:
                p.setBrush(QBrush(QColor(239, 68, 68, 70)))
                p.setPen(QPen(QColor("#ef4444"), 2, Qt.DashLine))
                p.drawPolygon(QPolygonF([to_px(*q) for q in nf]))
        if self.nfz_draft:
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor("#fb7185"), 2, Qt.DotLine))
            for i in range(1, len(self.nfz_draft)):
                p.drawLine(to_px(*self.nfz_draft[i - 1]), to_px(*self.nfz_draft[i]))
            for q in self.nfz_draft:
                p.setBrush(QBrush(QColor("#fb7185")))
                p.drawEllipse(to_px(*q), 3.5, 3.5)

        # 3. Dividing line (parallel to lanes)
        if self.div_lines:
            p.setPen(QPen(QColor("#e879f9"), 1.6, Qt.DashLine))
            for a, b in self.div_lines:
                p.drawLine(to_px(*a), to_px(*b))

        # 4. Coverage gaps & overlaps from 1 m mine() grid
        if self.gap_pts:
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(QColor(239, 68, 68, 160)))
            for q in self.gap_pts:
                p.drawEllipse(to_px(*q), 2.5, 2.5)
        if self.overlap_pts:
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(QColor(250, 204, 21, 160)))
            for q in self.overlap_pts:
                p.drawEllipse(to_px(*q), 2.5, 2.5)

        # 5. Planned routes (D1 cyan, D2 emerald)
        route_colors = {1: QColor("#38bdf8"), 2: QColor("#34d399")}
        for did in (1, 2):
            info = self.infos.get(did)
            if not info:
                continue
            wps = info.get("waypoints", [])
            home_d = info.get("home") or (self.home1 if did == 1 else self.home2)
            if len(wps) >= 2:
                p.setPen(QPen(route_colors[did], 1.7))
                for a, b in zip(wps, wps[1:]):
                    p.drawLine(to_px(*a), to_px(*b))
                if home_d:
                    p.setPen(QPen(route_colors[did], 1.0, Qt.DashLine))
                    p.drawLine(to_px(*home_d), to_px(*wps[0]))
                    p.drawLine(to_px(*wps[-1]), to_px(*home_d))
            for a, b in info.get("bad_segments", []):
                p.setPen(QPen(QColor("#ef4444"), 3.2))
                p.drawLine(to_px(*a), to_px(*b))

        # 6. Two launch points (H1, H2, 3 m apart)
        for did, hp_ll in ((1, self.home1), (2, self.home2)):
            if not hp_ll:
                continue
            hp = to_px(*hp_ll)
            col = QColor("#22c55e") if self.home_ok else QColor("#ef4444")
            p.setBrush(QBrush(col))
            p.setPen(QPen(QColor("#0f172a"), 1.2))
            p.drawEllipse(hp, 5.0, 5.0)
            p.setPen(col)
            p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Bold))
            p.drawText(int(hp.x() + (-20 if did == 1 else 7)), int(hp.y() + 4), f"H{did}")

        # 6b. D2 ABORT rally point (R2)
        if self.d2_rally:
            rp = to_px(self.d2_rally[0], self.d2_rally[1])
            rcol = QColor("#e879f9") if self.rally_ok else QColor("#ef4444")
            p.setBrush(QBrush(QColor(232, 121, 249, 60) if self.rally_ok else QColor(239, 68, 68, 60)))
            p.setPen(QPen(rcol, 2))
            d = 7.0
            p.drawPolygon(QPolygonF([
                QPointF(rp.x(), rp.y() - d), QPointF(rp.x() + d, rp.y()),
                QPointF(rp.x(), rp.y() + d), QPointF(rp.x() - d, rp.y()),
            ]))
            p.setPen(rcol)
            p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Bold))
            p.drawText(int(rp.x() + 9), int(rp.y() + 4), "R2")

        # 6c. Pre-planned pad wait points (W1 cyan, W2 emerald)
        for did, wll in (self.wait_points or {}).items():
            if not wll:
                continue
            wp_px = to_px(wll[0], wll[1])
            wc = QColor("#38bdf8") if did == 1 else QColor("#34d399")
            p.setBrush(QBrush(QColor(wc.red(), wc.green(), wc.blue(), 60)))
            p.setPen(QPen(wc, 1.8))
            p.drawRect(int(wp_px.x() - 5), int(wp_px.y() - 5), 10, 10)
            p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Bold))
            p.drawText(int(wp_px.x() + 8), int(wp_px.y() + 4), f"W{did}")

        # 6d. Live drone GPS markers (D1, D2)
        for did, ld in (self.live_drones or {}).items():
            if not ld or (abs(ld[0]) < 0.001 and abs(ld[1]) < 0.001):
                continue
            dp = to_px(ld[0], ld[1])
            dc = QColor("#38bdf8") if did == 1 else QColor("#34d399")
            p.setBrush(QBrush(dc))
            p.setPen(QPen(QColor("#ffffff"), 1.5))
            p.drawPolygon(QPolygonF([
                QPointF(dp.x(), dp.y() - 6),
                QPointF(dp.x() + 5, dp.y() + 5),
                QPointF(dp.x() - 5, dp.y() + 5),
            ]))
            p.setPen(dc)
            p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Bold))
            p.drawText(int(dp.x() + 7), int(dp.y() - 3), f"D{did}")

        # 7. Scale bar, North arrow, Legend
        raw_m = 90.0 / max(scale, 1e-6)
        nice_m = next((c for c in (10, 20, 25, 50, 100, 200, 500, 1000) if c >= raw_m * 0.6), 1000)
        bx, by = 18, h - 18
        p.setPen(QPen(QColor("#e2e8f0"), 2))
        p.drawLine(bx, by, int(bx + nice_m * scale), by)
        p.drawLine(bx, by - 4, bx, by + 4)
        p.drawLine(int(bx + nice_m * scale), by - 4, int(bx + nice_m * scale), by + 4)
        p.setFont(QFont("DejaVu Sans Mono", 8))
        p.drawText(bx, by - 7, f"{nice_m} m")

        nx, ny = w - 24, 48
        p.setPen(QPen(QColor("#38bdf8"), 2))
        p.drawLine(nx, ny, nx, ny - 20)
        p.drawLine(nx, ny - 20, nx - 5, ny - 13)
        p.drawLine(nx, ny - 20, nx + 5, ny - 13)
        p.drawText(nx - 4, ny - 24, "N")

        legend = [
            ("#f59e0b", "■ Area"),
            ("#38bdf8", "━ D1"),
            ("#34d399", "━ D2"),
            ("#e879f9", "┄ Split"),
            ("#ef4444", "■ NFZ/Gap"),
            ("#facc15", "● Overlap"),
        ]
        lx = 12
        p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Bold))
        for hex_c, txt in legend:
            p.setPen(QColor(hex_c))
            p.drawText(lx, 17, txt)
            lx += len(txt) * 7 + 12


class PlanPage(QWidget):
    """Complete Plan page (no arm, start, or drop buttons)."""

    plans_updated = pyqtSignal(dict, dict, object)
    area_loaded = pyqtSignal(str)
    routes_done = pyqtSignal(object, str)            # result_dict or None, err_msg
    gps_done = pyqtSignal(dict, str)
    upload_progress = pyqtSignal(int, int, str)
    upload_done = pyqtSignal(int, bool, str)

    def __init__(self, out_dir=None, port1="udpin:127.0.0.1:14600",
                 port2="udpin:127.0.0.1:14610", hub=None, parent=None):
        super().__init__(parent)
        self.out_dir = out_dir or os.path.expanduser("~/sim_test")
        self.hub = hub
        self.area = None
        self.home1 = None
        self.home2 = None
        self.home_ok = False
        self.d2_rally = None
        self.rally_ok = False
        self.wait_points = {}
        self.wait_ok = False
        self.pick_rally_mode = False
        self.nfz_list = []
        self.nfz_draft = []
        self.draw_nfz_mode = False
        self.plans = {}
        self.infos = {}
        self.any_bad = False
        self.last_result = None
        self.planned_homes = {}
        self._making = False
        self._sampling_gps = False
        self._locked = False
        self._uploading = {1: False, 2: False}

        self.routes_done.connect(self._on_routes_done)
        self.gps_done.connect(self._on_gps_done)
        self.upload_progress.connect(self._on_upload_progress)
        self.upload_done.connect(self._on_upload_done)

        self._build_ui(port1, port2)
        self.live_timer = QTimer(self)
        self.live_timer.timeout.connect(self._poll_live_drones)
        self.live_timer.start(500)

    def _card(self, title: str):
        box = QFrame()
        box.setObjectName("PlanCard")
        box.setStyleSheet(
            "QFrame#PlanCard { background-color: #111827; border: 1px solid #1f2937; border-radius: 6px; }"
        )
        lay = QVBoxLayout(box)
        lay.setContentsMargins(10, 7, 10, 7)
        lay.setSpacing(5)
        lbl = QLabel(title)
        lbl.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 10px;")
        lay.addWidget(lbl)
        return box, lay

    def _build_ui(self, port1: str, port2: str):
        root = QHBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)
        split = QSplitter(Qt.Horizontal)

        map_box, map_lay = self._card("AREA, NO-FLY ZONES & ROUTES MAP (click to set launch or NFZ corners)")
        self.map_widget = PlanMapWidget()
        self.map_widget.clicked_latlon.connect(self._on_map_click)
        map_lay.addWidget(self.map_widget)
        split.addWidget(map_box)

        right = QWidget()
        r_lay = QVBoxLayout(right)
        r_lay.setContentsMargins(0, 0, 0, 0)
        r_lay.setSpacing(6)

        # Lock banner (shown after START until both drones land)
        self.lbl_lock = QLabel("LOCKED: Mission in progress — editing and uploads disabled until both drones land.")
        self.lbl_lock.setVisible(False)
        self.lbl_lock.setWordWrap(True)
        self.lbl_lock.setStyleSheet(
            "background-color: #450a0a; color: #fca5a5; border: 1px solid #ef4444; "
            "border-radius: 5px; padding: 6px 8px; font-weight: bold; font-size: 10px;"
        )
        r_lay.addWidget(self.lbl_lock)

        # 1. Load Area
        c1, l1 = self._card("1. LOAD AREA (KML / KMZ / TXT)")
        self.btn_load = QPushButton("LOAD AREA")
        self.btn_load.setStyleSheet("background-color: #0284c7; color: #ffffff; border-radius: 5px; padding: 5px; font-weight: bold;")
        self.btn_load.clicked.connect(self._on_browse_area)
        l1.addWidget(self.btn_load)
        self.lbl_area = QLabel("No area loaded.")
        self.lbl_area.setWordWrap(True)
        self.lbl_area.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        l1.addWidget(self.lbl_area)
        r_lay.addWidget(c1)

        # 2. Launch points (USE DRONE GPS or manual backup) & No-Fly Zones
        c2, l2 = self._card("2. LAUNCH (USE DRONE GPS / MANUAL) & NO-FLY ZONES")
        gps_row = QHBoxLayout()
        self.btn_use_gps = QPushButton("USE DRONE GPS (10s AVG)")
        self.btn_use_gps.setStyleSheet(
            "QPushButton { background-color: #059669; color: #ffffff; border-radius: 4px; "
            "padding: 4px 10px; font-weight: bold; font-size: 10px; }"
            "QPushButton:disabled { background-color: #1e293b; color: #64748b; }"
        )
        self.btn_use_gps.clicked.connect(lambda: self.start_use_drone_gps())
        gps_row.addWidget(self.btn_use_gps)
        self.lbl_gps_status = QLabel("GPS: idle (click to average 10 s)")
        self.lbl_gps_status.setWordWrap(True)
        self.lbl_gps_status.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")
        gps_row.addWidget(self.lbl_gps_status, stretch=1)
        l2.addLayout(gps_row)

        self.lbl_live_sep = QLabel("Live drones: --")
        self.lbl_live_sep.setWordWrap(True)
        self.lbl_live_sep.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")
        l2.addWidget(self.lbl_live_sep)

        self.lbl_drift = QLabel("")
        self.lbl_drift.setVisible(False)
        self.lbl_drift.setWordWrap(True)
        self.lbl_drift.setStyleSheet(
            "background-color: #450a0a; color: #fca5a5; border: 1px solid #ef4444; "
            "border-radius: 4px; padding: 3px 6px; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;"
        )
        l2.addWidget(self.lbl_drift)

        h_home = QHBoxLayout()
        self.ed_lat = QLineEdit()
        self.ed_lat.setPlaceholderText("D1 Latitude")
        self.ed_lon = QLineEdit()
        self.ed_lon.setPlaceholderText("D1 Longitude")
        for ed in (self.ed_lat, self.ed_lon):
            ed.setStyleSheet(
                "background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; "
                "border-radius: 4px; padding: 3px 5px; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;"
            )
        self.btn_set_home = QPushButton("SET")
        self.btn_set_home.setStyleSheet("background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; border-radius: 4px; padding: 3px 8px; font-weight: bold;")
        self.btn_set_home.clicked.connect(self._on_set_typed_home)
        h_home.addWidget(self.ed_lat)
        h_home.addWidget(self.ed_lon)
        h_home.addWidget(self.btn_set_home)
        l2.addLayout(h_home)
        self.lbl_home = QLabel("Launch points: --")
        self.lbl_home.setWordWrap(True)
        self.lbl_home.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        l2.addWidget(self.lbl_home)

        nfz_row = QHBoxLayout()
        self.btn_draw_nfz = QPushButton("DRAW NO-FLY")
        self.btn_draw_nfz.setCheckable(True)
        self.btn_draw_nfz.setStyleSheet(
            "QPushButton { background-color: #1e293b; color: #fb7185; border: 1px solid #9f1239; border-radius: 4px; padding: 4px 8px; font-weight: bold; font-size: 10px; }"
            "QPushButton:checked { background-color: #be123c; color: #ffffff; }"
        )
        self.btn_draw_nfz.toggled.connect(self._on_toggle_nfz)
        self.btn_finish_nfz = QPushButton("FINISH NFZ")
        self.btn_finish_nfz.setStyleSheet("background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; border-radius: 4px; padding: 4px 8px; font-size: 10px; font-weight: bold;")
        self.btn_finish_nfz.clicked.connect(self._on_finish_nfz)
        self.btn_clear_nfz = QPushButton("CLEAR NFZ")
        self.btn_clear_nfz.setStyleSheet("background-color: #1e293b; color: #94a3b8; border: 1px solid #334155; border-radius: 4px; padding: 4px 8px; font-size: 10px;")
        self.btn_clear_nfz.clicked.connect(self._on_clear_nfz)
        nfz_row.addWidget(self.btn_draw_nfz)
        nfz_row.addWidget(self.btn_finish_nfz)
        nfz_row.addWidget(self.btn_clear_nfz)
        l2.addLayout(nfz_row)
        self.lbl_nfz = QLabel("No-fly zones: 0")
        self.lbl_nfz.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        l2.addWidget(self.lbl_nfz)

        # D2 ABORT Rally Point (Item 1)
        r_row = QHBoxLayout()
        self.btn_pick_rally = QPushButton("PICK D2 RALLY")
        self.btn_pick_rally.setCheckable(True)
        self.btn_pick_rally.setStyleSheet(
            "QPushButton { background-color: #1e293b; color: #e879f9; border: 1px solid #a21caf; border-radius: 4px; padding: 4px 8px; font-weight: bold; font-size: 10px; }"
            "QPushButton:checked { background-color: #86198f; color: #ffffff; }"
        )
        self.btn_pick_rally.toggled.connect(self._on_toggle_pick_rally)
        self.lbl_rally = QLabel("D2 ABORT rally: auto-suggested on Make Routes")
        self.lbl_rally.setWordWrap(True)
        self.lbl_rally.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")
        r_row.addWidget(self.btn_pick_rally)
        r_row.addWidget(self.lbl_rally, stretch=1)
        l2.addLayout(r_row)
        self.chk_rally_clear = QCheckBox("D2 ABORT spot ground confirmed clear")
        self.chk_rally_clear.setStyleSheet("color: #94a3b8; font-size: 9px;")
        self.chk_rally_clear.toggled.connect(self._on_rally_clear_toggled)
        l2.addWidget(self.chk_rally_clear)
        r_lay.addWidget(c2)

        # 3. Settings
        c3, l3 = self._card("3. SEARCH SETTINGS (SAFE LIMITS)")
        g3 = QGridLayout()
        g3.setVerticalSpacing(3)
        self.spin_alt1 = self._make_spin(*logic.LIMITS["alt1"], 25.0, " m", 1.0)
        self.spin_alt2 = self._make_spin(*logic.LIMITS["alt2"], 32.0, " m", 1.0)
        self.spin_speed = self._make_spin(*logic.LIMITS["speed"], 5.0, " m/s", 0.5)
        self.spin_overlap = self._make_spin(*logic.LIMITS["overlap"], 20.0, " %", 5.0)
        self.spin_hfov = self._make_spin(*logic.LIMITS["hfov"], 53.0, " deg", 1.0)
        self.spin_margin = self._make_spin(logic.MIN_FENCE_DIST_NO_RTK, logic.LIMITS["margin"][1], 5.0, " m", 0.5)
        self.ed_obstacle = QLineEdit()
        self.ed_obstacle.setPlaceholderText("required (m)")
        self.ed_obstacle.setStyleSheet(
            "background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; "
            "border-radius: 4px; padding: 2px 5px; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;"
        )
        self.ed_obstacle.textChanged.connect(self._on_obstacle_changed)
        for row, (label, widget) in enumerate([
            ("D1 height:", self.spin_alt1), ("D2 height:", self.spin_alt2),
            ("Speed:", self.spin_speed), ("Overlap:", self.spin_overlap),
            ("Camera HFOV:", self.spin_hfov), ("Distance from fence:", self.spin_margin),
            ("Highest obstacle (m):", self.ed_obstacle),
        ]):
            kl = QLabel(label)
            kl.setStyleSheet("color: #cbd5e1; font-size: 10px;")
            g3.addWidget(kl, row, 0)
            g3.addWidget(widget, row, 1)
        l3.addLayout(g3)
        self.lbl_obs_warn = QLabel("Enter highest obstacle (m) — RTL_ALT 15 m / 20 m need >= 5 m clearance.")
        self.lbl_obs_warn.setWordWrap(True)
        self.lbl_obs_warn.setStyleSheet("color: #fbbf24; font-size: 9px;")
        l3.addWidget(self.lbl_obs_warn)
        self.chk_rtk = QCheckBox("RTK FIXED on both drones (allows 3 m from fence)")
        self.chk_rtk.setStyleSheet("color: #94a3b8; font-size: 9px;")
        self.chk_rtk.toggled.connect(self._on_rtk_toggled)
        l3.addWidget(self.chk_rtk)
        r_lay.addWidget(c3)

        # 4. Make Routes
        c4, l4 = self._card("4. MAKE ROUTES (angle every 5° + split + 1m mine() check)")
        self.btn_make = QPushButton("MAKE ROUTES")
        self.btn_make.setStyleSheet("background-color: #059669; color: #ffffff; border-radius: 5px; padding: 5px; font-weight: bold;")
        self.btn_make.clicked.connect(self._on_make_routes)
        l4.addWidget(self.btn_make)
        self.lbl_routes = QLabel("No routes generated yet.")
        self.lbl_routes.setWordWrap(True)
        self.lbl_routes.setMinimumHeight(88)
        self.lbl_routes.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        self.lbl_routes.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")
        l4.addWidget(self.lbl_routes)
        r_lay.addWidget(c4)

        # 5. Upload Plans
        c5, l5 = self._card("5. UPLOAD PLANS (shared link)" if self.hub is not None else "5. UPLOAD PLANS (upload_plan.py)")
        self.ed_port, self.btn_upload, self.prog_upload, self.lbl_upload = {}, {}, {}, {}
        for did, default_port in ((1, port1), (2, port2)):
            row = QHBoxLayout()
            tag = QLabel(f"D{did}:")
            tag.setStyleSheet(f"color: {'#38bdf8' if did == 1 else '#34d399'}; font-weight: bold;")
            ed = QLineEdit(self.hub.ports[did] if self.hub is not None else default_port)
            if self.hub is not None:
                ed.setReadOnly(True)
            ed.setStyleSheet("background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; border-radius: 4px; padding: 3px 5px; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
            btn = QPushButton(f"UPLOAD D{did}")
            btn.setEnabled(False)
            btn.setStyleSheet(
                "QPushButton { background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; border-radius: 4px; padding: 4px 10px; font-weight: bold; font-size: 10px; }"
                "QPushButton:enabled { background-color: #0369a1; color: #ffffff; }"
                "QPushButton:disabled { color: #475569; }"
            )
            btn.clicked.connect(lambda _, d=did: self._on_upload_clicked(d))
            row.addWidget(tag)
            row.addWidget(ed, stretch=1)
            row.addWidget(btn)
            l5.addLayout(row)
            pb = QProgressBar()
            pb.setRange(0, 100)
            pb.setFixedHeight(8)
            pb.setTextVisible(False)
            l5.addWidget(pb)
            st_lbl = QLabel("Idle")
            st_lbl.setWordWrap(True)
            st_lbl.setStyleSheet("color: #64748b; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")
            l5.addWidget(st_lbl)
            self.ed_port[did], self.btn_upload[did], self.prog_upload[did], self.lbl_upload[did] = ed, btn, pb, st_lbl

        r_lay.addWidget(c5)
        r_lay.addStretch(1)
        right_scroll = QScrollArea()
        right_scroll.setWidgetResizable(True)
        right_scroll.setFrameShape(QFrame.NoFrame)
        right_scroll.setStyleSheet("QScrollArea { background: transparent; border: none; }")
        right_scroll.setWidget(right)
        split.addWidget(right_scroll)
        split.setStretchFactor(0, 58)
        split.setStretchFactor(1, 42)
        root.addWidget(split)

    @staticmethod
    def _make_spin(lo, hi, default, suffix, step):
        sb = QDoubleSpinBox()
        sb.setRange(lo, hi)
        sb.setValue(default)
        sb.setSingleStep(step)
        sb.setDecimals(1)
        sb.setSuffix(suffix)
        sb.setStyleSheet(
            "background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; "
            "border-radius: 4px; padding: 2px 5px; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;"
        )
        return sb

    def _on_rtk_toggled(self, checked: bool):
        if checked:
            self.spin_margin.setMinimum(logic.MIN_FENCE_DIST_RTK)
            self.chk_rtk.setStyleSheet("color: #34d399; font-size: 9px; font-weight: bold;")
        else:
            if self.spin_margin.value() < logic.MIN_FENCE_DIST_NO_RTK:
                self.spin_margin.setValue(logic.MIN_FENCE_DIST_NO_RTK)
            self.spin_margin.setMinimum(logic.MIN_FENCE_DIST_NO_RTK)
            self.chk_rtk.setStyleSheet("color: #94a3b8; font-size: 9px;")

    def current_settings(self) -> logic.PlanSettings:
        return logic.PlanSettings(
            alt1=self.spin_alt1.value(),
            alt2=self.spin_alt2.value(),
            speed=self.spin_speed.value(),
            overlap=self.spin_overlap.value(),
            hfov=self.spin_hfov.value(),
            margin=self.spin_margin.value(),
            rtk_confirmed=self.chk_rtk.isChecked(),
        )

    def _on_toggle_nfz(self, checked: bool):
        self.draw_nfz_mode = checked
        if checked and self.pick_rally_mode:
            self.btn_pick_rally.setChecked(False)
        if not checked and len(self.nfz_draft) < 3:
            self.nfz_draft = []
            self.map_widget.nfz_draft = []
            self.map_widget.update()

    def _on_toggle_pick_rally(self, checked: bool):
        self.pick_rally_mode = checked
        if checked and self.draw_nfz_mode:
            self.btn_draw_nfz.setChecked(False)

    def _on_rally_clear_toggled(self, checked: bool):
        if checked:
            self.chk_rally_clear.setStyleSheet("color: #34d399; font-size: 9px; font-weight: bold;")
        else:
            self.chk_rally_clear.setStyleSheet("color: #94a3b8; font-size: 9px;")
        if self.hub is not None:
            with self.hub.check_states[2].lock:
                self.hub.check_states[2].rally_clear_confirmed = bool(checked)
        self._update_upload_buttons()

    def _on_obstacle_changed(self, text: str):
        raw = text.strip()
        val = None
        if raw:
            try:
                v = float(raw)
                if v >= 0:
                    val = v
            except ValueError:
                val = None
        if val is None:
            self.lbl_obs_warn.setText("Enter highest obstacle (m) — CHECK stays RED until entered.")
            self.lbl_obs_warn.setStyleSheet("color: #f87171; font-size: 9px; font-weight: bold;")
        elif val + logic.MIN_OBSTACLE_CLEAR_M > logic.EXPECTED_RTL_ALT_CM[1] / 100.0:
            self.lbl_obs_warn.setText(
                f"WARNING: Obstacle {val:.1f} m + 5 m > D1 RTL_ALT 15 m — this layer design CANNOT be used!"
            )
            self.lbl_obs_warn.setStyleSheet("color: #f87171; font-size: 9px; font-weight: bold;")
        else:
            self.lbl_obs_warn.setText(
                f"OK: {val:.1f} m obstacle (D1 RTL 15 m clears +{15 - val:.1f} m; D2 RTL 20 m clears +{20 - val:.1f} m)."
            )
            self.lbl_obs_warn.setStyleSheet("color: #34d399; font-size: 9px; font-weight: bold;")
        if self.hub is not None:
            for did in (1, 2):
                with self.hub.check_states[did].lock:
                    self.hub.check_states[did].highest_obstacle_m = val

    def set_d2_rally_point(self, lat: float, lon: float, alt_m: float = None) -> bool:
        # Decision 3: D2 rally height MUST match RTL_ALT=2000 (20 m), NOT 30 m!
        alt = float(alt_m if alt_m is not None else logic.D2_RALLY_ALT_M)
        self.d2_rally = (lat, lon, alt)
        if not self.area or not self.home1 or not self.home2:
            self.rally_ok = False
            self.lbl_rally.setText(f"R2: {lat:.6f}, {lon:.6f} (load area + launch first)")
            self.map_widget.d2_rally = self.d2_rally
            self.map_widget.rally_ok = False
            self.map_widget.update()
            return False
        d1_wps = self.infos.get(1, {}).get("waypoints") if self.infos else None
        d2_area = self.last_result.get("d2_area_ll") if getattr(self, "last_result", None) else None
        ok, msg, d_pad, _ = logic.validate_d2_rally_point(
            (lat, lon), self.area["boundary"], self.home1, self.home2,
            self.nfz_list, max(logic.MIN_RALLY_FENCE_DIST_M, self.spin_margin.value()),
            d1_waypoints=d1_wps, d2_area=d2_area,
        )
        self.rally_ok = ok
        self.map_widget.d2_rally = self.d2_rally
        self.map_widget.rally_ok = ok
        self.map_widget.update()
        self.lbl_rally.setText(f"R2 ({lat:.5f}, {lon:.5f}, {alt:.0f} m): {msg}")
        self.lbl_rally.setStyleSheet(
            f"color: {'#e879f9' if ok else '#f87171'}; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;"
        )
        if self.hub is not None:
            with self.hub.check_states[2].lock:
                self.hub.check_states[2].rally_dist_m = d_pad
        self._update_upload_buttons()
        return ok

    def _on_finish_nfz(self):
        if len(self.nfz_draft) >= 3:
            self.nfz_list.append(list(self.nfz_draft))
            self.nfz_draft = []
            self.map_widget.nfz_list = list(self.nfz_list)
            self.map_widget.nfz_draft = []
            self.map_widget.update()
            self.lbl_nfz.setText(f"No-fly zones: {len(self.nfz_list)}")
        self.btn_draw_nfz.setChecked(False)

    def _on_clear_nfz(self):
        self.nfz_list, self.nfz_draft = [], []
        self.map_widget.nfz_list, self.map_widget.nfz_draft = [], []
        self.lbl_nfz.setText("No-fly zones: 0")
        self.map_widget.update()

    def _on_map_click(self, lat: float, lon: float):
        if self._locked:
            return
        if self.pick_rally_mode:
            self.set_d2_rally_point(lat, lon)
            self.chk_rally_clear.setChecked(False)
            self.btn_pick_rally.setChecked(False)
        elif self.draw_nfz_mode:
            self.nfz_draft.append((lat, lon))
            self.map_widget.nfz_draft = list(self.nfz_draft)
            self.lbl_nfz.setText(f"No-fly zones: {len(self.nfz_list)} (drawing {len(self.nfz_draft)} corners)")
            self.map_widget.update()
        else:
            self.set_launch_point(lat, lon)

    def _on_browse_area(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Load Area Boundary", self.out_dir, "Area Files (*.kml *.kmz *.txt);;All Files (*)"
        )
        if path:
            self.load_area(path)

    def load_area(self, path: str) -> bool:
        try:
            self.area = logic.load_area_file(path)
        except ValueError as e:
            self.area, self.plans, self.infos, self.any_bad = None, {}, {}, False
            self.map_widget.boundary = None
            self.map_widget.clear_routes()
            self._update_upload_buttons()
            self.lbl_area.setText(f"ERROR: {e}")
            self.lbl_area.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
            return False
        self.plans, self.infos, self.any_bad = {}, {}, False
        self.lbl_area.setText(
            f"{os.path.basename(self.area['path'])}\n"
            f"Size: {self.area['area_ha']:.2f} ha ({self.area['width_m']:.0f}×{self.area['height_m']:.0f} m, {self.area['corners']} corners)"
        )
        self.lbl_area.setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
        self.map_widget.boundary = self.area["boundary"]
        self.map_widget.clear_routes()
        if self.home1 is not None:
            self.set_launch_point(self.home1[0], self.home1[1])
        self._update_upload_buttons()
        self.area_loaded.emit(self.area["path"])
        return True

    def _on_set_typed_home(self):
        try:
            lat, lon = float(self.ed_lat.text().strip()), float(self.ed_lon.text().strip())
        except ValueError:
            self.lbl_home.setText("ERROR: Enter valid numeric latitude and longitude.")
            self.lbl_home.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
            return
        self.set_launch_point(lat, lon)

    def set_launch_point(self, lat: float, lon: float) -> bool:
        h2 = logic.second_launch_point((lat, lon), logic.LAUNCH_SEP_M, 90.0)
        return self.set_launch_points_measured((lat, lon), h2, measured=False)

    def set_launch_points_measured(self, home1: tuple, home2: tuple = None, measured: bool = True) -> bool:
        lat, lon = float(home1[0]), float(home1[1])
        self.ed_lat.setText(f"{lat:.6f}")
        self.ed_lon.setText(f"{lon:.6f}")
        self.home1 = (lat, lon)
        self.home2 = tuple(home2) if home2 is not None else logic.second_launch_point(self.home1, logic.LAUNCH_SEP_M, 90.0)
        self.map_widget.home1 = self.home1
        self.map_widget.home2 = self.home2
        if not self.area:
            self.home_ok = False
            self.lbl_home.setText(f"D1: {lat:.6f}, {lon:.6f} (load an area first)")
            self.map_widget.home_ok = False
            self.map_widget.update()
            return False
        ok1, d1 = logic.check_launch_point(self.area["boundary"], self.home1[0], self.home1[1], self.nfz_list)
        ok2, d2 = logic.check_launch_point(self.area["boundary"], self.home2[0], self.home2[1], self.nfz_list)
        self.home_ok = ok1 and ok2
        self.map_widget.home_ok = self.home_ok
        fr_h = nc.LocalFrame(*self.home1)
        sep_m = math.hypot(*fr_h.ne(*self.home2))
        if self.home_ok:
            tag = f"GPS {sep_m:.1f} m apart" if measured else f"{sep_m:.1f} m apart"
            self.lbl_home.setText(f"OK ({tag}): D1 {d1:.1f} m in | D2 {d2:.1f} m in")
            self.lbl_home.setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
        else:
            who = "D1 & D2" if (not ok1 and not ok2) else ("D1" if not ok1 else "D2")
            self.lbl_home.setText(f"OUTSIDE / IN NFZ: {who} must be inside area!")
            self.lbl_home.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
            self.plans, self.infos, self.any_bad = {}, {}, False
            self.map_widget.clear_routes()
            self._update_upload_buttons()
        self.map_widget.update()
        return self.home_ok

    def start_use_drone_gps(self, sample_s: float = logic.GPS_AVG_SECONDS):
        if self._locked or self._sampling_gps or self.hub is None:
            if self.hub is None:
                self.lbl_gps_status.setText("NO GPS FIX - go outside (no drone link)")
            return
        self._sampling_gps = True
        self.btn_use_gps.setEnabled(False)
        self.lbl_gps_status.setText(f"Sampling both drones' GPS for {sample_s:.0f} s...")
        self.lbl_gps_status.setStyleSheet("color: #38bdf8; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")

        def worker():
            samples = {1: [], 2: []}
            reasons = {1: "NO GPS FIX - go outside", 2: "NO GPS FIX - go outside"}
            deadline = time.monotonic() + max(0.2, float(sample_s))
            while True:
                for did in (1, 2):
                    snap = self.hub.drones[did].snapshot()
                    ok, msg = logic.evaluate_gps_sample(snap)
                    if ok:
                        samples[did].append({
                            "lat": snap["lat"], "lon": snap["lon"],
                            "fix_num": logic.gps_fix_num_from_snap(snap) or 3,
                            "sats": snap["satellites"],
                        })
                    else:
                        reasons[did] = msg
                if time.monotonic() >= deadline:
                    break
                time.sleep(0.2)
            out = {}
            msgs = []
            for did in (1, 2):
                if samples[did]:
                    avg = logic.average_gps_samples(samples[did])
                    out[did] = avg
                    msgs.append(f"D{did}: {avg['fix_label']} {avg['sats']}sat spread={avg['spread_m']:.2f}m")
                else:
                    msgs.append(f"D{did}: {reasons[did]}")
            self.gps_done.emit(out, " | ".join(msgs))

        threading.Thread(target=worker, daemon=True, name="UseDroneGPS").start()

    def _on_gps_done(self, avg_by_drone: dict, summary: str):
        self._sampling_gps = False
        self.btn_use_gps.setEnabled(not self._locked)
        if not avg_by_drone:
            self.lbl_gps_status.setText(f"NO GPS FIX - go outside ({summary})")
            self.lbl_gps_status.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;")
            return
        h1 = (avg_by_drone[1]["lat"], avg_by_drone[1]["lon"]) if 1 in avg_by_drone else self.home1
        h2 = (avg_by_drone[2]["lat"], avg_by_drone[2]["lon"]) if 2 in avg_by_drone else self.home2
        if h1 is not None:
            self.set_launch_points_measured(h1, h2, measured=(1 in avg_by_drone and 2 in avg_by_drone))
        ok_all = (1 in avg_by_drone and 2 in avg_by_drone)
        self.lbl_gps_status.setText(summary)
        self.lbl_gps_status.setStyleSheet(
            f"color: {'#34d399' if ok_all else '#fbbf24'}; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;"
        )

    def _poll_live_drones(self):
        if self.hub is None:
            return
        for did in (1, 2):
            p_cur = self.hub.ports.get(did, "")
            if p_cur and self.ed_port[did].text() != p_cur:
                self.ed_port[did].setText(p_cur)
        live_map = {}
        live_pos = {}
        fixes = {}
        for did in (1, 2):
            s = self.hub.drones[did].snapshot()
            lat, lon = s.get("lat"), s.get("lon")
            if s.get("link_ok") and lat is not None and lon is not None and (abs(lat) > 0.001 or abs(lon) > 0.001):
                fn = logic.gps_fix_num_from_snap(s) or 0
                live_map[did] = (lat, lon, fn)
                live_pos[did] = (lat, lon)
                fixes[did] = fn
        self.map_widget.live_drones = live_map
        self.map_widget.update()

        if 1 in live_pos and 2 in live_pos:
            fr = nc.LocalFrame(*live_pos[1])
            d_sep = (fr.ne(*live_pos[2])[0] ** 2 + fr.ne(*live_pos[2])[1] ** 2) ** 0.5
            no_rtk = (fixes.get(1, 0) < 5 or fixes.get(2, 0) < 5)
            warns = []
            if d_sep < logic.LAUNCH_SEP_M:
                warns.append(f"TOO CLOSE ({d_sep:.1f} m < 3 m)")
            if self.area:
                need_m = self.spin_margin.value()
                for did in (1, 2):
                    ok_in, fd = logic.check_launch_point(self.area["boundary"], live_pos[did][0], live_pos[did][1], self.nfz_list)
                    if not ok_in:
                        warns.append(f"D{did} OUTSIDE AREA")
                    elif fd < need_m:
                        warns.append(f"D{did} fence {fd:.1f} m < {need_m:.0f} m")
            approx = " (approx, no RTK)" if no_rtk else " (RTK)"
            txt = f"Live separation: {d_sep:.1f} m{approx}" + (" — WARN: " + ", ".join(warns) if warns else "")
            self.lbl_live_sep.setText(txt)
            self.lbl_live_sep.setStyleSheet(
                f"color: {'#fbbf24' if warns else '#34d399'}; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;"
            )
        elif live_pos:
            did = next(iter(live_pos))
            self.lbl_live_sep.setText(f"Live: only D{did} has GPS position")
            self.lbl_live_sep.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")
        else:
            self.lbl_live_sep.setText("Live drones: no GPS positions")
            self.lbl_live_sep.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")

        # Check > 2 m launch drift after Make Routes
        if self.planned_homes:
            drifted, dmsg = logic.check_launch_drift(self.planned_homes, live_pos, logic.LAUNCH_DRIFT_MAX_M)
            self.lbl_drift.setVisible(drifted)
            if drifted:
                self.lbl_drift.setText(f"{dmsg} — Make Routes & upload again!")
            for did in (1, 2):
                with self.hub.check_states[did].lock:
                    self.hub.check_states[did].launch_moved_changed = drifted
                    self.hub.check_states[did].launch_moved_msg = dmsg if drifted else None

    def _on_make_routes(self):
        if self._making:
            return
        if not self.area or not self.home1 or not self.home_ok:
            self.lbl_routes.setText("ERROR: Load a valid area and set launch point inside it first.")
            self.lbl_routes.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")
            return
        settings = self.current_settings()
        swarns = logic.check_plan_settings_warnings(settings)
        if swarns:
            ans = QMessageBox.warning(
                self, "Settings Outside Normal Range",
                "The following typed values are outside the normal range:\n\n"
                + "\n".join(f"- {w}" for w in swarns)
                + "\n\nUse these values anyway?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
            )
            if ans != QMessageBox.Yes:
                return
        self._making = True
        self.btn_make.setEnabled(False)
        self.lbl_routes.setText("Optimizing lane angle (every 5°) and split...")
        self.lbl_routes.setStyleSheet("color: #38bdf8; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")
        settings = self.current_settings()
        boundary = list(self.area["boundary"])
        h1, h2 = self.home1, self.home2
        nfzs = [list(n) for n in self.nfz_list]
        out_dir = self.out_dir

        def worker():
            try:
                res = logic.make_dual_plans(boundary, h1, settings, out_dir=out_dir, home2=h2, nfz_list=nfzs)
                self.routes_done.emit(res, "")
            except Exception as e:
                self.routes_done.emit(None, str(e))

        threading.Thread(target=worker, daemon=True, name="MakeRoutes").start()

    def make_routes(self, save_files: bool = True) -> bool:
        """Synchronous helper used by headless tests."""
        if not self.area or not self.home1 or not self.home_ok:
            return False
        try:
            res = logic.make_dual_plans(
                self.area["boundary"], self.home1, self.current_settings(),
                out_dir=self.out_dir if save_files else None,
                home2=self.home2, nfz_list=self.nfz_list,
            )
            self._on_routes_done(res, "")
            return not res["blocked"]
        except Exception as e:
            self._on_routes_done(None, str(e))
            return False

    def _on_routes_done(self, res, err: str):
        self._making = False
        self.btn_make.setEnabled(True)
        if res is None:
            self.plans, self.infos, self.any_bad = {}, {}, True
            self.map_widget.clear_routes()
            self.lbl_routes.setText(f"ERROR: {err}")
            self.lbl_routes.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;")
            self._update_upload_buttons()
            return

        self.last_result = res
        self.plans = res["plans"]
        self.infos = res["infos"]
        self.any_bad = res["blocked"]
        self.planned_homes = {1: self.home1, 2: self.home2}
        self.lbl_drift.setVisible(False)
        if self.hub is not None:
            for did in (1, 2):
                with self.hub.check_states[did].lock:
                    self.hub.check_states[did].launch_moved_changed = False
                    self.hub.check_states[did].launch_moved_msg = None

        # Suggest a valid D2 ABORT rally point (>= 20 m from D1's way home & whole D2 area->R2 >= 20 m from H1)
        d1_wps = self.infos.get(1, {}).get("waypoints")
        d2_wps = self.infos.get(2, {}).get("waypoints")
        d1_area = res.get("d1_area_ll")
        d2_area = res.get("d2_area_ll")
        if self.d2_rally is None or not self.rally_ok:
            sug = logic.suggest_d2_rally_point(
                self.area["boundary"], self.home1, self.home2,
                self.nfz_list, alt_m=logic.D2_RALLY_ALT_M,
                margin_m=max(logic.MIN_RALLY_FENCE_DIST_M, self.spin_margin.value()),
                d1_waypoints=d1_wps, d2_waypoints=d2_wps, d2_area=d2_area,
            )
            if sug is not None:
                self.set_d2_rally_point(*sug)
                self.chk_rally_clear.setChecked(False)
            else:
                self.d2_rally = None
                self.rally_ok = False
                self.map_widget.d2_rally = None
                self.map_widget.rally_ok = False
                self.lbl_rally.setText(
                    "NO VALID D2 RALLY SPOT: none is >= 20 m from D1's way home & >= 5 m inside fence!"
                )
                self.lbl_rally.setStyleSheet(
                    "color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;"
                )
        else:
            self.set_d2_rally_point(self.d2_rally[0], self.d2_rally[1], logic.D2_RALLY_ALT_M)

        # Round 3 Item 5 + Round 4 Item 2: Pre-planned pad wait points W1, W2 (whole-area checks)
        wps_pair, w_ok, w_msg = logic.suggest_pad_wait_points(
            self.area["boundary"], self.home1, self.home2,
            self.nfz_list, d1_waypoints=d1_wps, d2_waypoints=d2_wps,
            margin_m=max(logic.MIN_RALLY_FENCE_DIST_M, self.spin_margin.value()),
            d1_area=d1_area, d2_area=d2_area,
        )
        self.wait_points = wps_pair or {}
        self.wait_ok = w_ok
        self.map_widget.wait_points = dict(self.wait_points)
        if self.hub is not None:
            for did in (1, 2):
                with self.hub.check_states[did].lock:
                    self.hub.check_states[did].pad_wait_point = self.wait_points.get(did)
                    if not w_ok:
                        self.hub.check_states[did].pad_wait_sent_ok = False
                        self.hub.check_states[did].pad_wait_info = w_msg
                    else:
                        self.hub.check_states[did].pad_wait_sent_ok = None
                        self.hub.check_states[did].pad_wait_info = "planned (upload to send)"

        self.map_widget.infos = self.infos
        self.map_widget.div_lines = res["div_lines_ll"]
        self.map_widget.gap_pts = res["grid"]["gap_pts_ll"]
        self.map_widget.overlap_pts = res["grid"]["overlap_pts_ll"]
        self.map_widget.update()

        g = res["grid"]
        src_tag = "OLD plan faster!" if res["source"] == "old" else f"NEW ({res['angle_deg']:.1f}°, split {res['split_frac']*100:.0f}%)"
        old_t = f"{res['old_total_min']:.1f}m" if res["old_total_min"] is not None else "--"
        gap_txt = f"{g['gap_count']} m² ({g['gap_pct']:.2f}%)"
        lines = [
            f"Plan: {src_tag} | Old={old_t} -> New={res['makespan_min']:.1f}m | Fence min={res['min_fence_dist_m']:.1f}m",
            f"Gap: {gap_txt} [{res['gap_level']}] | Overlap: {g['overlap_count']} m²",
        ]
        for did in (1, 2):
            i = self.infos[did]
            lines.append(
                f"D{did} ({i['alt']:.0f}m): {i['area_ha']:.2f}ha, {i['lanes']}L ({i['lane']:.1f}/ob={i['onboard_spacing']:.1f}m), "
                f"{i['metres']:.0f}m, srch {i['search_min']:.1f}m, tot {i['minutes']:.1f}m, "
                f"batt~{i['batt_pct']:.0f}%, fnc>={i['fence_dist_m']:.1f}m"
            )
        if res.get("swapped_halves"):
            lines.append(f"NOTE: Halves swapped so D1 gets pads (time cost: {res.get('swap_time_cost_min', 0):+.2f} min)")
        if res["warnings"]:
            lines.append("WARN: " + "; ".join(res["warnings"]))
        if res["block_reasons"]:
            lines.append("BLOCKED: " + "; ".join(res["block_reasons"]))
            self.lbl_routes.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;")
        elif res["warnings"]:
            lines.append("UPLOAD ALLOWED (with warning)")
            self.lbl_routes.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;")
        else:
            lines.append(f"OK — ready to upload (saved to {self.out_dir})")
            self.lbl_routes.setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px;")
        self.lbl_routes.setText("\n".join(lines))
        self._update_upload_buttons()
        self.plans_updated.emit(self.plans, self.infos, self.current_settings())

    def set_locked(self, locked: bool):
        self._locked = bool(locked)
        self.lbl_lock.setVisible(self._locked)
        for w in (
            self.btn_load, self.btn_use_gps, self.ed_lat, self.ed_lon, self.btn_set_home,
            self.btn_draw_nfz, self.btn_finish_nfz, self.btn_clear_nfz,
            self.btn_pick_rally, self.chk_rally_clear,
            self.spin_alt1, self.spin_alt2, self.spin_speed,
            self.spin_overlap, self.spin_hfov, self.spin_margin, self.chk_rtk,
            self.btn_make,
        ):
            w.setEnabled(not self._locked)
        self._update_upload_buttons()

    def is_locked(self) -> bool:
        return self._locked

    def _update_upload_buttons(self):
        can = bool(self.plans) and (not self.any_bad) and (not self._locked)
        self.btn_upload[1].setEnabled(can and not self._uploading[1])
        d2_rally_ok = bool(self.d2_rally) and self.rally_ok and self.chk_rally_clear.isChecked()
        self.btn_upload[2].setEnabled(can and d2_rally_ok and not self._uploading[2])

    def _on_upload_clicked(self, did: int):
        self.start_upload(did, self.ed_port[did].text().strip())

    def start_upload(self, did: int, port: str = None):
        if self._locked or not self.plans.get(did) or self.any_bad or self._uploading[did]:
            return
        rally_pt = None
        if did == 2:
            if not (self.d2_rally and self.rally_ok and self.chk_rally_clear.isChecked()):
                self.lbl_upload[2].setText("BLOCKED: Pick valid D2 rally point & confirm ground clear.")
                self.lbl_upload[2].setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;")
                return
            rally_pt = self.d2_rally
        self._uploading[did] = True
        self._update_upload_buttons()
        self.prog_upload[did].setValue(0)
        self.lbl_upload[did].setText("Starting upload...")
        plan = self.plans[did]

        def worker():
            cb = lambda pct, txt: self.upload_progress.emit(did, pct, txt)
            if self.hub is not None:
                ok, msg = self.hub.upload_plan(
                    did, plan, progress_cb=cb,
                    rally_point=rally_pt, wait_point=self.wait_points.get(did),
                )
            else:
                ok, msg = logic.upload_plan_to_drone(
                    plan, port, expected_sysid=did, progress_cb=cb
                )
            self.upload_done.emit(did, ok, msg)

        threading.Thread(target=worker, daemon=True, name=f"UploadD{did}").start()

    def _on_upload_progress(self, did: int, pct: int, text: str):
        self.prog_upload[did].setValue(max(0, min(100, pct)))
        self.lbl_upload[did].setText(f"{pct}% — {text}")

    def _on_upload_done(self, did: int, ok: bool, message: str):
        self._uploading[did] = False
        self._update_upload_buttons()
        self.prog_upload[did].setValue(100 if ok else 0)
        self.lbl_upload[did].setText(message)
        self.lbl_upload[did].setStyleSheet(
            f"color: {'#34d399' if ok else '#f87171'}; font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; font-weight: bold;"
        )
