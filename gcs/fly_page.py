"""FLY page for NIDAR GCS: reuses control_centre.py widgets directly over SharedDroneHub.

Adds the simulator-only START MISSION button (disabled with 'Pilot launch only'
unless --simulator is set AND both endpoints are on 127.0.0.1).
No manual arm, takeoff, waypoint, drop, or tagging buttons exist.
"""
import os
import threading
import time

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QSplitter,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

import control_centre as cc
from gcs import flight_logic as fl
from gcs.live_panel import LiveTelemetryPanel
from gcs.video_rec import VideoRecorder, save_snapshot


def plan_from_dict(data: dict, drone_id: int) -> cc.SearchPlan:
    """Build a control_centre.SearchPlan instance from an in-memory .plan dict (no file needed)."""
    sp = cc.SearchPlan.__new__(cc.SearchPlan)
    sp.path = f"<in-memory D{drone_id}>"
    sp.drone_id = drone_id
    sp.boundary = []
    sp.home = None
    sp.waypoints = []
    sp.wp_seqs = []
    sp.total_items = 0
    sp.search_alt = None
    sp.area_poly = []

    polys = data.get("geoFence", {}).get("polygons", [])
    if polys:
        raw = polys[0].get("polygon", [])
        sp.boundary = [(float(p[0]), float(p[1])) for p in raw]

    mission = data.get("mission", {})
    hp = mission.get("plannedHomePosition")
    if hp and len(hp) >= 2:
        sp.home = (float(hp[0]), float(hp[1]))

    items = mission.get("items", [])
    sp.total_items = len(items)
    for idx, it in enumerate(items):
        cmd = it.get("command")
        params = it.get("params", [])
        seq = idx + 1
        if cmd == cc.MAV_CMD_WAYPOINT and len(params) >= 6:
            lat, lon = float(params[4]), float(params[5])
            sp.waypoints.append((lat, lon))
            sp.wp_seqs.append(seq)
            if sp.search_alt is None and len(params) >= 7:
                sp.search_alt = float(params[6])
        elif cmd == cc.MAV_CMD_TAKEOFF and sp.search_alt is None and len(params) >= 7:
            sp.search_alt = float(params[6])

    if sp.waypoints:
        sp.area_poly = cc.SearchPlan._convex_hull_ll(sp.waypoints)
    return sp


def fleet_status_word(s1: dict, s2: dict) -> str:
    statuses = [s["mission_status"] for s in (s1, s2) if s["mission_status"]]
    if not statuses:
        return "--"
    if "ABORTED, LANDED" in statuses and all(x in ("ABORTED, LANDED", "LANDED") for x in statuses):
        return "ABORTED, LANDED"
    if "ABORTED" in statuses:
        return "ABORTED"
    if "DELIVERING" in statuses:
        return "DELIVERING"
    if "PAD WAIT" in statuses:
        return "PAD WAIT"
    if "LANDING" in statuses:
        return "LANDING"
    if "SEARCHING" in statuses:
        return "SEARCHING"
    if "RETURNING" in statuses:
        return "RETURNING"
    if all(x == "LANDED" for x in statuses):
        return "LANDED"
    return "READY"


class FlyPage(QWidget):
    """Live operations page reusing control_centre.py map, video, telemetry & timer widgets."""

    mission_started = pyqtSignal()
    launch_finished = pyqtSignal(bool, str)
    _launch_status_sig = pyqtSignal(str, str)
    _launch_finished_sig = pyqtSignal(bool, str)
    _snapshot_sig = pyqtSignal(int, bool, str)

    def __init__(self, hub, launcher, video_ports: dict, parent=None):
        super().__init__(parent)
        self.hub = hub
        self.launcher = launcher
        self.plans = {}
        self.video_readers = {}
        self._check_ready = False
        self._needs_kit_reload = False
        self._last_surv_sig = None

        for did in (1, 2):
            vp = video_ports.get(did)
            if vp:
                self.video_readers[did] = cc.UdpVideoReader(did, int(vp))
                self.video_readers[did].rec_tap = True
        self.recorders = {
            did: VideoRecorder(did, self.video_readers.get(did), getattr(hub.logger, "dir", "."),
                               lambda x=did: hub.drones[x].armed, hub.event_cb)
            for did in (1, 2)
        }
        self._snapshot_sig.connect(self._on_snapshot_done)

        self._launch_status_sig.connect(self._on_launch_status_ui)
        self._launch_finished_sig.connect(self._on_launch_finished_ui)

        # Wire launcher callbacks through Qt signals (thread-safe)
        self.launcher.status_cb = lambda txt, lvl: self._launch_status_sig.emit(txt, lvl)
        self.launcher.finished_cb = lambda ok, msg: self._launch_finished_sig.emit(ok, msg)

        self._build_ui()

    def start_video(self):
        for r in self.video_readers.values():
            r.start()
        for rec in self.recorders.values():
            rec.start()

    def stop_video(self):
        for rec in self.recorders.values():
            rec.stop()                    # finish the files before the stream goes away
        for r in self.video_readers.values():
            r.stop()

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(6)

        # ── Top KPI & Simulator Launch strip ──
        top = QFrame()
        top.setObjectName("FlyTop")
        top.setStyleSheet(
            "QFrame#FlyTop { background-color: #111827; border: 1px solid #1f2937; border-radius: 6px; }"
        )
        tl = QHBoxLayout(top)
        tl.setContentsMargins(10, 6, 10, 6)
        tl.setSpacing(10)

        self.kpi_status = self._pill("STATUS: --", "#94a3b8")
        self.kpi_search = self._pill("SEARCH: --", "#38bdf8")
        self.kpi_surv = self._pill("SURVIVORS: 0", "#f59e0b")
        self.kpi_kits = self._pill("KITS: --", "#a78bfa")
        self.kpi_pad = self._pill("PAD: FREE", "#34d399")
        tl.addWidget(self.kpi_status)
        tl.addWidget(self.kpi_search)
        tl.addWidget(self.kpi_surv)
        tl.addWidget(self.kpi_kits)
        tl.addWidget(self.kpi_pad)

        timer_col = QVBoxLayout()
        timer_col.setSpacing(2)
        self.lbl_timer = QLabel("MISSION: --:--:--  (15m bonus | 30m limit)")
        self.lbl_timer.setStyleSheet("color: #cbd5e1; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
        self.timer_bar = cc.TimerBarWidget()
        timer_col.addWidget(self.lbl_timer)
        timer_col.addWidget(self.timer_bar)
        tl.addLayout(timer_col, stretch=1)

        # START MISSION button (simulator-only, 127.0.0.1 only)
        self.btn_start = QPushButton("START MISSION")
        self.btn_start.setMinimumWidth(168)
        self.btn_start.setMinimumHeight(34)
        self.btn_start.clicked.connect(self._on_start_clicked)
        tl.addWidget(self.btn_start)
        self._refresh_start_button(False, False)
        root.addWidget(top)

        # Launch step status bar
        self.lbl_launch_step = QLabel("")
        self._launch_idle = True          # no launch step shown yet
        self._show_idle_launch_text()
        self.lbl_launch_step.setWordWrap(True)
        self.lbl_launch_step.setStyleSheet(
            "background-color: #090d16; color: #94a3b8; border: 1px solid #1f2937; "
            "border-radius: 5px; padding: 5px 10px; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;"
        )
        root.addWidget(self.lbl_launch_step)

        # D4: Red proximity warning banner (shown only when < 15 m horiz AND < 4 m vert)
        self.lbl_proximity = QLabel("")
        self.lbl_proximity.setVisible(False)
        self.lbl_proximity.setAlignment(Qt.AlignCenter)
        self.lbl_proximity.setStyleSheet(
            "background-color: #7f1d1d; color: #ffffff; border: 2px solid #ef4444; "
            "border-radius: 5px; padding: 6px 10px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 12px; font-weight: bold;"
        )
        root.addWidget(self.lbl_proximity)

        # ── Main split: Left (Telemetry + Video), Right (Map + Survivors/Events) ──
        main_split = QSplitter(Qt.Horizontal)

        # Left column: 2 DroneTelemetryPanels + 2 VideoDisplayWidgets
        left_w = QWidget()
        ll = QVBoxLayout(left_w)
        ll.setContentsMargins(0, 0, 0, 0)
        ll.setSpacing(6)

        self.tel_panels = {
            1: LiveTelemetryPanel(1, "#38bdf8", collapsible=True),
            2: LiveTelemetryPanel(2, "#34d399", collapsible=True),
        }
        self.video_widgets = {
            1: cc.VideoDisplayWidget(1),
            2: cc.VideoDisplayWidget(2),
        }
        self.btn_rec, self.btn_snap, self.lbl_snap = {}, {}, {}
        for did in (1, 2):
            row_w = QWidget()
            rl = QHBoxLayout(row_w)
            rl.setContentsMargins(0, 0, 0, 0)
            rl.setSpacing(6)
            rl.addWidget(self.tel_panels[did], stretch=55)
            rl.addLayout(self._video_column(did), stretch=45)
            ll.addWidget(row_w, stretch=1)
        main_split.addWidget(left_w)

        # Right column: Map (largest item) + Tabs (Survivors, Events Log) under it
        right_split = QSplitter(Qt.Vertical)
        self.map_widget = cc.TacticalMapWidget(self.hub.drones, self.plans, self.hub.survivors)
        self.map_widget.setMinimumHeight(280)
        right_split.addWidget(self.map_widget)

        bottom_tabs = QTabWidget()
        bottom_tabs.setStyleSheet(
            "QTabWidget::pane { border: 1px solid #1f2937; background-color: #111827; }"
            "QTabBar::tab { background-color: #090d16; color: #94a3b8; padding: 4px 12px; font-weight: bold; font-size: 10px; }"
            "QTabBar::tab:selected { background-color: #1e293b; color: #f8fafc; }"
        )

        surv_box = QFrame()
        surv_box.setStyleSheet("background-color: #111827; border: none;")
        sl = QVBoxLayout(surv_box)
        sl.setContentsMargins(4, 4, 4, 4)
        sl.setSpacing(2)
        self.surv_table = QTableWidget(0, 5)
        self.surv_table.setHorizontalHeaderLabels(["ID", "DRONE", "STATUS", "LAT, LON", "DUP?"])
        self.surv_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.surv_table.horizontalHeader().setStretchLastSection(True)
        self.surv_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.surv_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.surv_table.verticalHeader().setVisible(False)
        self.surv_table.setStyleSheet(
            "QTableWidget { background-color: #090d16; color: #e2e8f0; border: 1px solid #1f2937; "
            "font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; gridline-color: #1e293b; }"
            "QHeaderView::section { background-color: #1e293b; color: #94a3b8; font-weight: bold; "
            "font-size: 9px; border: 1px solid #0f172a; padding: 2px; }"
        )
        sl.addWidget(self.surv_table)
        bottom_tabs.addTab(surv_box, "SURVIVORS (0)")

        ev_box = QFrame()
        ev_box.setStyleSheet("background-color: #111827; border: none;")
        el = QVBoxLayout(ev_box)
        el.setContentsMargins(4, 4, 4, 4)
        el.setSpacing(2)
        self.events_log = QPlainTextEdit()
        self.events_log.setReadOnly(True)
        self.events_log.setMaximumBlockCount(400)
        self.events_log.setStyleSheet(
            "QPlainTextEdit { background-color: #090d16; color: #cbd5e1; border: 1px solid #1f2937; "
            "font-family: 'DejaVu Sans Mono', monospace; font-size: 9px; }"
        )
        el.addWidget(self.events_log)
        bottom_tabs.addTab(ev_box, "EVENTS & LAUNCH LOG")
        self._bottom_tabs = bottom_tabs
        right_split.addWidget(bottom_tabs)
        right_split.setStretchFactor(0, 68)
        right_split.setStretchFactor(1, 32)

        main_split.addWidget(right_split)
        main_split.setStretchFactor(0, 46)
        main_split.setStretchFactor(1, 54)
        root.addWidget(main_split, stretch=1)

    def _show_idle_launch_text(self):
        """Again on every refresh: the drones prove only after connecting that they are simulators."""
        self.lbl_launch_step.setText(
            "Launch status: idle  (START runs: GUIDED → ARM → TAKEOFF 10 m → AUTO → confirm 'search started'; D2 +30 s)"
            if self.launcher.is_allowed()
            else "Launch status: Pilot launch only — START disabled (needs --simulator and two proven simulators).")

    def _video_column(self, did: int):
        col = QVBoxLayout()
        col.setSpacing(3)
        col.addWidget(self.video_widgets[did], stretch=1)
        row = QHBoxLayout()
        row.setSpacing(4)
        self.btn_rec[did] = QPushButton("RECORD")
        self.btn_rec[did].clicked.connect(lambda _=False, x=did: self._on_record_clicked(x))
        self.btn_snap[did] = QPushButton("SNAPSHOT")
        self.btn_snap[did].setStyleSheet(
            "QPushButton { background-color: #0369a1; color: #ffffff; border-radius: 4px; padding: 5px 4px; "
            "font-weight: bold; font-size: 10px; } QPushButton:disabled { background-color: #1e293b; color: #64748b; }")
        self.btn_snap[did].clicked.connect(lambda _=False, x=did: self._on_snapshot_clicked(x))
        row.addWidget(self.btn_rec[did], 1)
        row.addWidget(self.btn_snap[did], 1)
        col.addLayout(row)
        self.lbl_snap[did] = QLabel("")
        self.lbl_snap[did].setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.lbl_snap[did].setStyleSheet("color: #94a3b8; font-size: 9px;")
        col.addWidget(self.lbl_snap[did])
        return col

    def _on_record_clicked(self, did: int):
        rec = self.recorders[did]
        if rec.status()["wanted"]:
            rec.stop_recording()
        else:
            rec.record()

    def _refresh_record_buttons(self):
        for did, rec in self.recorders.items():
            st = rec.status()
            b = self.btn_rec[did]
            b.setEnabled(st["enabled"])
            self.btn_snap[did].setEnabled(st["picture"])
            txt = f"STOP {did}" if st["wanted"] else f"RECORD {did}"
            if b.text() != txt:
                b.setText(txt)
                b.setStyleSheet(
                    f"QPushButton {{ background-color: {'#475569' if st['wanted'] else '#b45309'}; color: #ffffff; "
                    "border-radius: 4px; padding: 5px 4px; font-weight: bold; font-size: 10px; }"
                    "QPushButton:disabled { background-color: #1e293b; color: #64748b; }")

    def _on_snapshot_clicked(self, did: int):
        tel = self.hub.drones[did].snapshot()
        pos = (tel.get("lat"), tel.get("lon"), tel.get("rel_alt_m"))
        # Never write an old position into the name
        if not tel.get("link_ok") or self.hub.data_age(did, "position") > 1.5 or None in pos:
            pos = None

        def work():
            try:
                path = save_snapshot(did, self.video_readers.get(did), self.recorders[did].out_dir, pos)
                self._snapshot_sig.emit(did, True, path)
            except Exception as e:
                self._snapshot_sig.emit(did, False, str(e))
        threading.Thread(target=work, daemon=True, name=f"Snapshot{did}").start()

    def _on_snapshot_done(self, did: int, ok: bool, text: str):
        self.lbl_snap[did].setText(f"Saved {os.path.basename(text)}" if ok else f"SNAPSHOT NOT SAVED: {text}")
        self.lbl_snap[did].setToolTip(text)
        self.lbl_snap[did].setStyleSheet(f"color: {'#34d399' if ok else '#f87171'}; font-size: 9px;")
        self.append_event(f"SNAPSHOT{did}", self.lbl_snap[did].text())

    @staticmethod
    def _pill(text: str, color: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setStyleSheet(
            f"background-color: #090d16; color: {color}; border: 1px solid #1f2937; "
            "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 11px; font-weight: bold;"
        )
        return lbl

    def set_plans(self, plans_dict: dict):
        """Accepts in-memory {1: plan_dict, 2: plan_dict} straight from PLAN page (no file paths)."""
        for did in (1, 2):
            pd = plans_dict.get(did)
            if pd:
                self.plans[did] = plan_from_dict(pd, did)
        if self.plans:
            self.map_widget.plans = self.plans
        self.map_widget.update()
        self.append_event("PLAN", f"Loaded in-memory plans directly into FLY (D1: {len(self.plans[1].waypoints) if 1 in self.plans else 0} wps, D2: {len(self.plans[2].waypoints) if 2 in self.plans else 0} wps)")

    def set_check_ready(self, ready: bool):
        self._check_ready = bool(ready)

    def set_needs_kit_reload(self, needed: bool):
        self._needs_kit_reload = bool(needed)

    def append_event(self, src: str, msg: str, ts: str = None):
        ts = ts or time.strftime("%H:%M:%S")
        self.events_log.appendPlainText(f"[{ts}] [{src}] {msg}")

    def _refresh_start_button(self, armed_any: bool, running: bool):
        if not self.launcher.is_allowed():
            self.btn_start.setEnabled(False)
            self.btn_start.setText("Pilot launch only")
            self.btn_start.setStyleSheet(
                "QPushButton { background-color: #1e293b; color: #64748b; border: 1px solid #334155; "
                "border-radius: 6px; font-weight: bold; font-size: 12px; padding: 6px 14px; }"
            )
            return
        if self._needs_kit_reload:
            self.btn_start.setEnabled(False)
            self.btn_start.setText("MISSION DONE - RELOAD KITS")
            self.btn_start.setStyleSheet(
                "QPushButton { background-color: #451a03; color: #fbbf24; border: 2px solid #f59e0b; "
                "border-radius: 6px; font-weight: bold; font-size: 10px; padding: 6px 10px; }"
            )
            return
        can = self._check_ready and (not armed_any) and (not running)
        self.btn_start.setEnabled(can)
        if running:
            self.btn_start.setText("LAUNCHING...")
            self.btn_start.setStyleSheet(
                "QPushButton { background-color: #b45309; color: #ffffff; border: 1px solid #f59e0b; "
                "border-radius: 6px; font-weight: bold; font-size: 12px; padding: 6px 14px; }"
            )
        elif can:
            self.btn_start.setText("START MISSION")
            self.btn_start.setStyleSheet(
                "QPushButton { background-color: #059669; color: #ffffff; border: 2px solid #34d399; "
                "border-radius: 6px; font-weight: bold; font-size: 12px; padding: 6px 14px; }"
                "QPushButton:hover { background-color: #10b981; }"
            )
        else:
            self.btn_start.setText("START MISSION")
            self.btn_start.setStyleSheet(
                "QPushButton { background-color: #1e293b; color: #64748b; border: 1px solid #334155; "
                "border-radius: 6px; font-weight: bold; font-size: 12px; padding: 6px 14px; }"
            )

    def _on_start_clicked(self):
        if not self.launcher.is_allowed():
            return
        if not self._check_ready:
            return
        ans = QMessageBox.warning(
            self,
            "Confirm START MISSION (Simulator)",
            "Start BOTH simulator drones now?\n\n"
            "• D1: GUIDED → ARM → TAKEOFF 10 m → AUTO ('search started')\n"
            f"• D2: Launches {self.launcher.d2_delay_s:.0f} s after D1 (cancelled if D1 fails)\n"
            "• PLAN and all uploads will lock until both drones land.\n"
            "• Press ABORT at any time to cancel launch and send RTL.",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if ans != QMessageBox.Yes:
            return
        self.mission_started.emit()
        self.launcher.start()
        self._refresh_start_button(False, True)

    def _on_launch_status_ui(self, text: str, level: str):
        self._launch_idle = False
        col = "#f87171" if level == "ERR" else ("#34d399" if level == "OK" else "#38bdf8")
        self.lbl_launch_step.setText(f"Launch status: {text}")
        self.lbl_launch_step.setStyleSheet(
            f"background-color: #090d16; color: {col}; border: 1px solid {col}; "
            "border-radius: 5px; padding: 5px 10px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 10px; font-weight: bold;"
        )

    def _on_launch_finished_ui(self, ok: bool, summary: str):
        self._on_launch_status_ui(summary, "OK" if ok else "ERR")
        self.launch_finished.emit(ok, summary)

    def refresh_ui(self, s1: dict, s2: dict, surv_rows: list, kit_events: list,
                   first_takeoff_wall, failsafe_by_drone: dict = None):
        armed_any = bool(s1.get("armed") or s2.get("armed"))
        self._refresh_start_button(armed_any, self.launcher.running)

        d1_k, _ = cc.reconcile_kits(1, s1, surv_rows, kit_events)
        d2_k, _ = cc.reconcile_kits(2, s2, surv_rows, kit_events)
        cells = fl.load_battery_cells()
        fs_map = failsafe_by_drone or {}
        for did_p, kits_p in ((1, d1_k), (2, d2_k)):
            pl = self.plans.get(did_p)
            f_poly = getattr(pl, "fence", None) if pl else None
            self.tel_panels[did_p].update_from_hub(
                self.hub, did_p,
                cells=fl.cells_for(did_p, cells, self.hub.is_proven_sim(did_p),
                                   self.hub.service_snapshot(did_p).get("params")),
                kits_left=kits_p,
                fence_poly=f_poly,
                failsafe_active=fs_map.get(did_p),
            )
        if hasattr(self, "_bottom_tabs"):
            self._bottom_tabs.setTabText(0, f"SURVIVORS ({len(surv_rows)})")

        st_word = fleet_status_word(s1, s2)
        st_col = {"READY": "#34d399", "SEARCHING": "#38bdf8", "DELIVERING": "#f59e0b",
                  "PAD WAIT": "#fbbf24", "LANDING": "#38bdf8",
                  "RETURNING": "#fbbf24", "LANDED": "#94a3b8",
                  "ABORTED": "#ef4444", "ABORTED, LANDED": "#f87171"}.get(st_word, "#94a3b8")
        self.kpi_status.setText(f"STATUS: {st_word}")
        self.kpi_status.setStyleSheet(
            f"background-color: #090d16; color: {st_col}; border: 1px solid {st_col}; "
            "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 11px; font-weight: bold;"
        )

        # G11: Who has the pad?
        po = getattr(self.hub, "pad_owner", None)
        self.kpi_pad.setText(f"PAD: D{po}" if po else "PAD: FREE")
        pcol = "#f59e0b" if po else "#34d399"
        self.kpi_pad.setStyleSheet(
            f"background-color: #090d16; color: {pcol}; border: 1px solid {pcol}; "
            "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 11px; font-weight: bold;"
        )

        # D4: Proximity warning banner
        prox = getattr(self.hub, "proximity_alert", None)
        if prox is not None:
            dh, dv = prox
            self.lbl_proximity.setText(f"PROXIMITY WARNING: {dh:.1f} m sideways, {dv:.1f} m height!")
            self.lbl_proximity.setVisible(True)
        else:
            self.lbl_proximity.setVisible(False)

        # G5: Real flown search percentage (uses max_wp_seq, never jumps to 100% on ABORT)
        progs = []
        for did, snap in ((1, s1), (2, s2)):
            pl = self.plans.get(did)
            if pl:
                pr = pl.progress_pct(snap["current_wp"], snap["mission_status"],
                                     max_seq=snap.get("max_wp_seq"))
                if pr is not None:
                    progs.append(pr)
        self.kpi_search.setText(f"SEARCH: {sum(progs)/len(progs):.0f}%" if progs else "SEARCH: --")
        self.kpi_surv.setText(f"SURVIVORS: {len(surv_rows)}")
        if d1_k is None and d2_k is None:
            self.kpi_kits.setText("KITS: --")
        else:
            self.kpi_kits.setText(f"KITS: {(d1_k or 0) + (d2_k or 0)}")

        # G2: Wall clock ONLY for mission timer (matches ts_utc / onboard time.time())
        if first_takeoff_wall is not None:
            end_c = [s["finished_at"] for s in (s1, s2) if s["finished_at"] is not None]
            done_both = (
                len(end_c) == 2
                and s1["mission_status"] in ("LANDED", "ABORTED, LANDED")
                and s2["mission_status"] in ("LANDED", "ABORTED, LANDED")
            )
            ref = max(end_c) if done_both else time.time()
            elapsed = max(0.0, ref - first_takeoff_wall)
            col = "#10b981" if elapsed <= 900 else ("#f59e0b" if elapsed <= 1800 else "#ef4444")
            self.lbl_timer.setText(f"MISSION: {cc.fmt_hms(elapsed)}  (15m bonus | 30m limit)")
            self.timer_bar.set_progress(elapsed, col)
        else:
            self.lbl_timer.setText("MISSION: --:--:--  (15m bonus | 30m limit)")
            self.timer_bar.set_progress(0.0, "#334155")

        self._refresh_record_buttons()

        if self._launch_idle:
            self._show_idle_launch_text()

        # Video widgets
        for did in (1, 2):
            vr = self.video_readers.get(did)
            if vr is not None:
                frame, status_txt, _ = vr.get_frame()
                self.video_widgets[did].set_frame(frame, status_txt)
            else:
                self.video_widgets[did].set_frame(None, "NO VIDEO")

        # Unified survivors table
        sig = tuple((r["uid"], r["status"], tuple(r["dup_with"])) for r in surv_rows)
        if sig != self._last_surv_sig:
            self._last_surv_sig = sig
            self.surv_table.setRowCount(len(surv_rows))
            for row, r in enumerate(surv_rows):
                col = QColor(cc.SURV_COLORS.get(r["status"], "#e2e8f0"))
                vals = [
                    r["label"],
                    r["drone"],
                    r["status"],
                    f"{r['lat']:.5f}, {r['lon']:.5f}",
                    ", ".join(r["dup_with"]) if r["dup_with"] else "",
                ]
                for c, v in enumerate(vals):
                    it = QTableWidgetItem(v)
                    if c in (0, 2):
                        it.setForeground(col)
                        it.setFont(QFont("DejaVu Sans Mono", 9, QFont.Bold))
                    if c == 4 and v:
                        it.setForeground(QColor("#facc15"))
                    self.surv_table.setItem(row, c, it)

        self.map_widget.update()
