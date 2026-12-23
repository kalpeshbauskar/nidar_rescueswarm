"""PLAN page for NIDAR GCS: Load Area, Launch Point, Safe Settings, Make Routes, Upload."""
import math
import os
import threading

from PyQt5.QtCore import QPointF, Qt, pyqtSignal
from PyQt5.QtGui import QBrush, QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QProgressBar,
    QPushButton,
    QSizePolicy,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from gcs import logic
import nidar_core as nc


class PlanMapWidget(QWidget):
    """Clickable offline north-up map showing boundary, launch point, and both routes."""

    clicked_latlon = pyqtSignal(float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.boundary = None
        self.home = None
        self.home_ok = False
        self.infos = {}
        self._transform = None
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumSize(460, 400)
        self.setCursor(Qt.CrossCursor)

    def set_data(self, boundary=None, home=None, home_ok=False, infos=None):
        if boundary is not None:
            self.boundary = boundary
        if home is not None:
            self.home = home
            self.home_ok = home_ok
        if infos is not None:
            self.infos = infos
        self.update()

    def clear_routes(self):
        self.infos = {}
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
        if self.home:
            pts.append(self.home)
        for info in self.infos.values():
            pts.extend(info.get("waypoints", []))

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

        # 1. Area boundary polygon
        if self.boundary and len(self.boundary) >= 3:
            poly = QPolygonF([to_px(lat, lon) for lat, lon in self.boundary])
            p.setBrush(QBrush(QColor(245, 158, 11, 20)))
            p.setPen(QPen(QColor("#f59e0b"), 2))
            p.drawPolygon(poly)

        # 2. Planned routes (D1 cyan, D2 emerald)
        route_colors = {1: QColor("#38bdf8"), 2: QColor("#34d399")}
        for did in (1, 2):
            info = self.infos.get(did)
            if not info:
                continue
            wps = info.get("waypoints", [])
            if len(wps) >= 2:
                p.setPen(QPen(route_colors[did], 1.8))
                for a, b in zip(wps, wps[1:]):
                    p.drawLine(to_px(*a), to_px(*b))
                # Connect launch -> first wp -> last wp -> launch (faint dashed)
                if self.home:
                    dash_pen = QPen(route_colors[did], 1.1, Qt.DashLine)
                    p.setPen(dash_pen)
                    p.drawLine(to_px(*self.home), to_px(*wps[0]))
                    p.drawLine(to_px(*wps[-1]), to_px(*self.home))

            # Highlight ANY segment crossing outside the boundary in thick RED
            bad_segs = info.get("bad_segments", [])
            if bad_segs:
                p.setPen(QPen(QColor("#ef4444"), 3.2))
                for a, b in bad_segs:
                    p.drawLine(to_px(*a), to_px(*b))

        # 3. Launch point pin
        if self.home:
            hp = to_px(*self.home)
            col = QColor("#22c55e") if self.home_ok else QColor("#ef4444")
            p.setBrush(QBrush(col))
            p.setPen(QPen(QColor("#0f172a"), 1.5))
            p.drawEllipse(hp, 6.5, 6.5)
            p.setPen(col)
            p.setFont(QFont("DejaVu Sans Mono", 9, QFont.Bold))
            p.drawText(int(hp.x() + 10), int(hp.y() + 4), "HOME" if self.home_ok else "HOME (OUTSIDE!)")

        # 4. Scale bar, North arrow & Legend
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
            ("#f59e0b", "■ Boundary"),
            ("#38bdf8", "━ D1 Route"),
            ("#34d399", "━ D2 Route"),
            ("#ef4444", "━ Outside!"),
            ("#22c55e", "● Launch"),
        ]
        lx = 12
        p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Bold))
        for hex_c, txt in legend:
            p.setPen(QColor(hex_c))
            p.drawText(lx, 17, txt)
            lx += len(txt) * 7 + 12


class PlanPage(QWidget):
    """Complete Plan page (no arm, start, or drop buttons)."""

    plans_updated = pyqtSignal(dict, dict, object)   # plans, infos, settings
    upload_progress = pyqtSignal(int, int, str)      # drone_id, pct, text
    upload_done = pyqtSignal(int, bool, str)         # drone_id, ok, message

    def __init__(self, out_dir=None, port1="udpin:127.0.0.1:14600",
                 port2="udpin:127.0.0.1:14610", parent=None):
        super().__init__(parent)
        self.out_dir = out_dir or os.path.expanduser("~/sim_test")
        self.area = None
        self.home = None
        self.home_ok = False
        self.plans = {}
        self.infos = {}
        self.any_bad = False
        self._uploading = {1: False, 2: False}

        self.upload_progress.connect(self._on_upload_progress)
        self.upload_done.connect(self._on_upload_done)

        self._build_ui(port1, port2)

    def _card(self, title: str):
        box = QFrame()
        box.setObjectName("PlanCard")
        box.setStyleSheet("""
            QFrame#PlanCard {
                background-color: #111827;
                border: 1px solid #1f2937;
                border-radius: 6px;
            }
        """)
        lay = QVBoxLayout(box)
        lay.setContentsMargins(10, 8, 10, 8)
        lay.setSpacing(6)
        lbl = QLabel(title)
        lbl.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 11px;")
        lay.addWidget(lbl)
        return box, lay

    def _build_ui(self, port1: str, port2: str):
        root = QHBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)

        split = QSplitter(Qt.Horizontal)

        # Left: clickable map
        map_box, map_lay = self._card("AREA & ROUTES MAP  (click inside the boundary to set launch)")
        self.map_widget = PlanMapWidget()
        self.map_widget.clicked_latlon.connect(self.set_launch_point)
        map_lay.addWidget(self.map_widget)
        split.addWidget(map_box)

        # Right: planning controls
        right = QWidget()
        r_lay = QVBoxLayout(right)
        r_lay.setContentsMargins(0, 0, 0, 0)
        r_lay.setSpacing(8)

        # 1. Load Area
        c1, l1 = self._card("1. LOAD AREA (KML / KMZ / TXT)")
        self.btn_load = QPushButton("LOAD AREA")
        self.btn_load.setStyleSheet(
            "QPushButton { background-color: #0284c7; color: #ffffff; border-radius: 5px; "
            "padding: 6px 12px; font-weight: bold; }"
            "QPushButton:hover { background-color: #0ea5e9; }"
        )
        self.btn_load.clicked.connect(self._on_browse_area)
        l1.addWidget(self.btn_load)
        self.lbl_area = QLabel("No area loaded.")
        self.lbl_area.setWordWrap(True)
        self.lbl_area.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        l1.addWidget(self.lbl_area)
        r_lay.addWidget(c1)

        # 2. Launch point
        c2, l2 = self._card("2. LAUNCH POINT (click map or type lat,lon)")
        h_home = QHBoxLayout()
        self.ed_lat = QLineEdit()
        self.ed_lat.setPlaceholderText("Latitude")
        self.ed_lon = QLineEdit()
        self.ed_lon.setPlaceholderText("Longitude")
        for ed in (self.ed_lat, self.ed_lon):
            ed.setStyleSheet(
                "background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; "
                "border-radius: 4px; padding: 4px 6px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;"
            )
        btn_set = QPushButton("SET")
        btn_set.setStyleSheet(
            "background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; "
            "border-radius: 4px; padding: 4px 10px; font-weight: bold;"
        )
        btn_set.clicked.connect(self._on_set_typed_home)
        h_home.addWidget(self.ed_lat)
        h_home.addWidget(self.ed_lon)
        h_home.addWidget(btn_set)
        l2.addLayout(h_home)
        self.lbl_home = QLabel("Launch point: --")
        self.lbl_home.setWordWrap(True)
        self.lbl_home.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        l2.addWidget(self.lbl_home)
        r_lay.addWidget(c2)

        # 3. Settings with safe limits
        c3, l3 = self._card("3. SEARCH SETTINGS (SAFE LIMITS)")
        g3 = QGridLayout()
        g3.setVerticalSpacing(4)
        self.spin_alt1 = self._make_spin(*logic.LIMITS["alt1"], 25.0, " m", 1.0)
        self.spin_alt2 = self._make_spin(*logic.LIMITS["alt2"], 30.0, " m", 1.0)
        self.spin_speed = self._make_spin(*logic.LIMITS["speed"], 5.0, " m/s", 0.5)
        self.spin_overlap = self._make_spin(*logic.LIMITS["overlap"], 20.0, " %", 5.0)
        self.spin_hfov = self._make_spin(*logic.LIMITS["hfov"], 53.0, " deg", 1.0)
        self.spin_margin = self._make_spin(*logic.LIMITS["margin"], 8.0, " m", 1.0)
        items = [
            ("Drone 1 height:", self.spin_alt1),
            ("Drone 2 height:", self.spin_alt2),
            ("Speed:", self.spin_speed),
            ("Overlap:", self.spin_overlap),
            ("Camera angle (HFOV):", self.spin_hfov),
            ("Boundary margin:", self.spin_margin),
        ]
        for row, (label, widget) in enumerate(items):
            kl = QLabel(label)
            kl.setStyleSheet("color: #cbd5e1; font-size: 11px;")
            g3.addWidget(kl, row, 0)
            g3.addWidget(widget, row, 1)
        l3.addLayout(g3)
        r_lay.addWidget(c3)

        # 4. Make Routes
        c4, l4 = self._card("4. MAKE ROUTES (make_search_plan.py)")
        self.btn_make = QPushButton("MAKE ROUTES")
        self.btn_make.setStyleSheet(
            "QPushButton { background-color: #059669; color: #ffffff; border-radius: 5px; "
            "padding: 6px 12px; font-weight: bold; }"
            "QPushButton:hover { background-color: #10b981; }"
        )
        self.btn_make.clicked.connect(self._on_make_routes)
        l4.addWidget(self.btn_make)
        self.lbl_routes = QLabel("No routes generated yet.")
        self.lbl_routes.setWordWrap(True)
        self.lbl_routes.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        l4.addWidget(self.lbl_routes)
        r_lay.addWidget(c4)

        # 5. Upload Plans
        c5, l5 = self._card("5. UPLOAD PLANS (upload_plan.py)")
        self.ed_port = {}
        self.btn_upload = {}
        self.prog_upload = {}
        self.lbl_upload = {}
        for did, default_port in ((1, port1), (2, port2)):
            row = QHBoxLayout()
            tag = QLabel(f"D{did}:")
            tag.setStyleSheet(f"color: {'#38bdf8' if did == 1 else '#34d399'}; font-weight: bold;")
            ed = QLineEdit(default_port)
            ed.setStyleSheet(
                "background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; "
                "border-radius: 4px; padding: 3px 6px; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;"
            )
            btn = QPushButton(f"UPLOAD D{did}")
            btn.setEnabled(False)
            btn.setStyleSheet(
                "QPushButton { background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; "
                "border-radius: 4px; padding: 4px 10px; font-weight: bold; font-size: 10px; }"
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
            pb.setValue(0)
            pb.setFixedHeight(10)
            pb.setTextVisible(False)
            l5.addWidget(pb)

            st_lbl = QLabel("Idle")
            st_lbl.setWordWrap(True)
            st_lbl.setStyleSheet("color: #64748b; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
            l5.addWidget(st_lbl)

            self.ed_port[did] = ed
            self.btn_upload[did] = btn
            self.prog_upload[did] = pb
            self.lbl_upload[did] = st_lbl

        r_lay.addWidget(c5)
        r_lay.addStretch(1)

        split.addWidget(right)
        split.setStretchFactor(0, 60)
        split.setStretchFactor(1, 40)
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
            "border-radius: 4px; padding: 3px 6px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;"
        )
        return sb

    def current_settings(self) -> logic.PlanSettings:
        return logic.PlanSettings(
            alt1=self.spin_alt1.value(),
            alt2=self.spin_alt2.value(),
            speed=self.spin_speed.value(),
            overlap=self.spin_overlap.value(),
            hfov=self.spin_hfov.value(),
            margin=self.spin_margin.value(),
        )

    def _on_browse_area(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Load Area Boundary", self.out_dir,
            "Area Files (*.kml *.kmz *.txt);;All Files (*)"
        )
        if path:
            self.load_area(path)

    def load_area(self, path: str) -> bool:
        try:
            self.area = logic.load_area_file(path)
        except ValueError as e:
            self.area = None
            self.plans, self.infos, self.any_bad = {}, {}, False
            self.map_widget.boundary = None
            self.map_widget.clear_routes()
            self._update_upload_buttons()
            self.lbl_area.setText(f"ERROR: {e}")
            self.lbl_area.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
            return False

        self.plans, self.infos, self.any_bad = {}, {}, False
        self.lbl_area.setText(
            f"{os.path.basename(self.area['path'])}\n"
            f"Size: {self.area['area_ha']:.2f} ha  "
            f"({self.area['width_m']:.0f} m × {self.area['height_m']:.0f} m, {self.area['corners']} corners)"
        )
        self.lbl_area.setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
        self.map_widget.set_data(boundary=self.area["boundary"], infos={})
        self.lbl_routes.setText("Area loaded. Set launch point and click MAKE ROUTES.")
        self.lbl_routes.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        if self.home is not None:
            self.set_launch_point(self.home[0], self.home[1])
        self._update_upload_buttons()
        return True

    def _on_set_typed_home(self):
        try:
            lat = float(self.ed_lat.text().strip())
            lon = float(self.ed_lon.text().strip())
        except ValueError:
            self.lbl_home.setText("ERROR: Enter valid numeric latitude and longitude.")
            self.lbl_home.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
            return
        self.set_launch_point(lat, lon)

    def set_launch_point(self, lat: float, lon: float) -> bool:
        self.ed_lat.setText(f"{lat:.6f}")
        self.ed_lon.setText(f"{lon:.6f}")
        self.home = (lat, lon)
        if not self.area:
            self.home_ok = False
            self.lbl_home.setText(f"{lat:.6f}, {lon:.6f}  (load an area first)")
            self.lbl_home.setStyleSheet("color: #f59e0b; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
            self.map_widget.set_data(home=self.home, home_ok=False)
            return False

        ok, dist = logic.check_launch_point(self.area["boundary"], lat, lon)
        self.home_ok = ok
        self.map_widget.set_data(home=self.home, home_ok=ok)
        if ok:
            self.lbl_home.setText(f"OK: {lat:.6f}, {lon:.6f} ({dist:.1f} m inside boundary)")
            self.lbl_home.setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
        else:
            self.lbl_home.setText(f"OUTSIDE AREA: {lat:.6f}, {lon:.6f} (must be inside!)")
            self.lbl_home.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
            self.plans, self.infos, self.any_bad = {}, {}, False
            self.map_widget.clear_routes()
            self._update_upload_buttons()
        return ok

    def _on_make_routes(self):
        self.make_routes(save_files=True)

    def make_routes(self, save_files: bool = True) -> bool:
        if not self.area:
            self.lbl_routes.setText("ERROR: Load an area file first.")
            self.lbl_routes.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
            return False
        if not self.home or not self.home_ok:
            self.lbl_routes.setText("ERROR: Launch point must be set inside the area.")
            self.lbl_routes.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
            return False

        settings = self.current_settings()
        try:
            res = logic.make_dual_plans(
                self.area["boundary"], self.home, settings,
                out_dir=self.out_dir if save_files else None,
            )
        except ValueError as e:
            self.plans, self.infos, self.any_bad = {}, {}, False
            self.lbl_routes.setText(f"ERROR: {e}")
            self.lbl_routes.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
            self.map_widget.clear_routes()
            self._update_upload_buttons()
            return False

        self.plans = res["plans"]
        self.infos = res["infos"]
        self.any_bad = res["any_bad"]
        self.map_widget.set_data(infos=self.infos)

        lines = []
        for did in (1, 2):
            i = self.infos[did]
            flag = "  [CROSSES BOUNDARY!]" if i["bad"] else "  [OK]"
            lines.append(
                f"D{did} ({i['alt']:.0f} m): {i['lanes']} lanes, "
                f"{i['lane']:.1f} m apart, {i['metres']:.0f} m, ~{i['minutes']:.1f} min{flag}"
            )
        if self.any_bad:
            lines.append("UPLOAD BLOCKED: red route segment(s) leave the boundary.")
            self.lbl_routes.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
        else:
            if res["files"]:
                lines.append(f"Saved plans to {self.out_dir}")
            self.lbl_routes.setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        self.lbl_routes.setText("\n".join(lines))
        self._update_upload_buttons()
        self.plans_updated.emit(self.plans, self.infos, settings)
        return not self.any_bad

    def _update_upload_buttons(self):
        can_upload = bool(self.plans) and (not self.any_bad)
        for did in (1, 2):
            self.btn_upload[did].setEnabled(can_upload and not self._uploading[did])

    def _on_upload_clicked(self, did: int):
        self.start_upload(did, self.ed_port[did].text().strip())

    def start_upload(self, did: int, port: str):
        if not self.plans.get(did) or self.any_bad or self._uploading[did]:
            return
        self._uploading[did] = True
        self._update_upload_buttons()
        self.prog_upload[did].setValue(0)
        self.lbl_upload[did].setText("Starting upload...")
        self.lbl_upload[did].setStyleSheet("color: #38bdf8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")

        plan = self.plans[did]

        def worker():
            ok, msg = logic.upload_plan_to_drone(
                plan, port, expected_sysid=did,
                progress_cb=lambda pct, txt: self.upload_progress.emit(did, pct, txt),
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
            f"color: {'#34d399' if ok else '#f87171'}; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;"
        )
