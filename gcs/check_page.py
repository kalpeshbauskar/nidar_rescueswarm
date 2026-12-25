"""Read-only CHECK page for two ArduCopter 4.4.4 drones:
Grouped checks (Position, Sensors, Power, Control, Safety, Recording, Mission, Pre-Arm),
battery cell-count resting voltage check, GCS failsafe warning, and RE-CHECK PRE-ARM."""
import threading
import time

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from gcs import theme
from gcs import before_flight
from gcs import flight_logic as fl
from gcs import logic
from gcs import motor_test as mt

STATUS_COLORS = {
    "green": theme.READY,
    "red": theme.BLOCKED,
    "yellow": theme.CHECK,
    "grey": theme.MUTED,
}


class DroneCheckCard(QFrame):
    """Grouped read-only checklist card for one drone with cell-count setting."""

    cells_changed = pyqtSignal(int, int)

    def __init__(self, drone_id: int, accent_hex: str, initial_cells: int = fl.DEFAULT_CELL_COUNT, parent=None):
        super().__init__(parent)
        self.did = drone_id
        self.setObjectName("CheckCard")
        theme.style(self, "card")
        lay = QVBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(6)

        top = QHBoxLayout()
        hdr = QLabel(f"DRONE {drone_id}  (expected sysid {drone_id})")
        theme.style(hdr, None, accent_hex, size="title")
        top.addWidget(hdr)
        top.addStretch(1)
        lbl_c = QLabel("Battery:")
        theme.style(lbl_c, tone="muted")
        self.cmb_cells = QComboBox()
        for c in (3, 4, 5, 6, 7, 8, 10, 12):
            self.cmb_cells.addItem(f"{c}S", c)
        idx = self.cmb_cells.findData(int(initial_cells))
        if idx >= 0:
            self.cmb_cells.setCurrentIndex(idx)
        self.cmb_cells.currentIndexChanged.connect(
            lambda _i: self.cells_changed.emit(self.did, int(self.cmb_cells.currentData() or fl.DEFAULT_CELL_COUNT))
        )
        top.addWidget(lbl_c)
        top.addWidget(self.cmb_cells)
        lay.addLayout(top)

        well = QFrame()
        theme.style(well, "well")
        bl = QGridLayout(well)
        bl.setContentsMargins(8, 4, 8, 4)
        bl.setVerticalSpacing(2)
        self.lbl_before = QLabel("BEFORE FLIGHT")
        theme.style(self.lbl_before, tone="check")
        bl.addWidget(self.lbl_before, 0, 0)
        self.before = {}
        for i, (key, text) in enumerate(before_flight.ITEMS, 1):
            self.before[key] = QCheckBox(text)
            bl.addWidget(self.before[key], i // 2, i % 2)
        lay.addWidget(well)

        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QFrame.NoFrame)
        self._body = QWidget()
        self._body_lay = QVBoxLayout(self._body)
        self._body_lay.setContentsMargins(2, 2, 2, 2)
        self._body_lay.setSpacing(6)
        self.scroll.setWidget(self._body)
        lay.addWidget(self.scroll, stretch=1)

        self.dots = {}
        self.vals = {}
        self._group_widgets = {}

    def show_before_flight(self, done: set):
        for key, box in self.before.items():
            if box.isChecked() != (key in done):
                box.blockSignals(True)
                box.setChecked(key in done)
                box.blockSignals(False)
        ready = not before_flight.warning(done)
        self.lbl_before.setText("BEFORE FLIGHT: " + ("READY" if ready else "CHECK"))
        theme.style(self.lbl_before, tone="ready" if ready else "check")

    def apply_grouped_results(self, groups: list):
        """Render grouped [(group_title, [(key, label, status_word, detail)])]."""
        sig = tuple((g, tuple((k, lbl) for k, lbl, _, _ in rows)) for g, rows in groups)
        if getattr(self, "_last_sig", None) != sig:
            self._last_sig = sig
            while self._body_lay.count():
                item = self._body_lay.takeAt(0)
                if item.widget():
                    item.widget().deleteLater()
            self.dots.clear()
            self.vals.clear()
            for gname, rows in groups:
                gf = QFrame()
                theme.style(gf, "well")
                gl = QVBoxLayout(gf)
                gl.setContentsMargins(8, 6, 8, 6)
                gl.setSpacing(3)
                gh = QLabel(gname.upper())
                theme.style(gh, tone="info")
                gl.addWidget(gh)
                grid = QGridLayout()
                grid.setHorizontalSpacing(8)
                grid.setVerticalSpacing(3)
                for r, (k, title, _st, _det) in enumerate(rows):
                    dot = QLabel("●")
                    dot.setFixedWidth(18)
                    kl = QLabel(title)
                    theme.style(kl, tone="muted")
                    vl = QLabel("--")
                    vl.setWordWrap(True)
                    theme.style(vl, tone="muted")
                    grid.addWidget(dot, r, 0)
                    grid.addWidget(kl, r, 1)
                    grid.addWidget(vl, r, 2)
                    self.dots[k] = dot
                    self.vals[k] = vl
                grid.setColumnStretch(2, 1)
                gl.addLayout(grid)
                self._body_lay.addWidget(gf)
            self._body_lay.addStretch(1)

        for _gname, rows in groups:
            for k, _lbl, st_word, det in rows:
                col = fl.STATUS_HEX.get(st_word, theme.MUTED)
                if k in self.dots:
                    theme.style(self.dots[k], None, col)
                if k in self.vals:
                    self.vals[k].setText(det)
                    theme.style(self.vals[k], None, col)

    def apply_results(self, results: list):
        """Legacy flat results fallback when hub is None."""
        rows = []
        for k, title, st, det in results:
            sw = {"green": fl.STATUS_GOOD, "yellow": fl.STATUS_WATCH, "red": fl.STATUS_ACT}.get(st, fl.STATUS_NODATA)
            rows.append((k, title, sw, f"{sw}: {det}" if sw != fl.STATUS_NODATA else "--"))
        self.apply_grouped_results([("Checks", rows)])


class CheckPage(QWidget):
    """Read-only pre-flight Check page showing READY only when ALL items are green."""

    kits_reloaded_confirmed = pyqtSignal()

    def __init__(self, port1="udpin:127.0.0.1:14600", port2="udpin:127.0.0.1:14610",
                 hub=None, parent=None):
        super().__init__(parent)
        self.hub = hub
        self._needs_kit_reload = False
        self._cells = fl.load_battery_cells()
        self.states = hub.check_states if hub is not None else {
            1: logic.DroneCheckState(1, 1),
            2: logic.DroneCheckState(2, 2),
        }
        self.expected_alt = {1: 25.0, 2: 32.0}
        self.expected_speed = 5.0
        self.monitor = None
        self.last_ready = False

        self._build_ui(port1, port2)

        if self.hub is not None:
            for did in (1, 2):
                self.ed_port[did].setText(self.hub.ports[did])
                self.ed_port[did].setReadOnly(True)
            self.btn_connect.setText("SHARED LINK ACTIVE")
            self.btn_connect.setEnabled(False)
            theme.style(self.btn_connect, "button", "ready")
            self.btn_refresh.setEnabled(True)
            self.btn_recheck.setEnabled(True)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_ui)
        self.timer.start(250)

    def _build_ui(self, port1: str, port2: str):
        root = theme.scroll_layout(self)

        bar = QFrame()
        theme.style(bar, "card")
        bl = QHBoxLayout(bar)
        bl.setContentsMargins(8, 6, 8, 6)
        bl.setSpacing(8)

        self.ed_port = {}
        for did, default_port in ((1, port1), (2, port2)):
            lbl = QLabel(f"D{did}:")
            theme.style(lbl, None, "info")
            ed = QLineEdit(default_port)
            bl.addWidget(lbl)
            bl.addWidget(ed, stretch=1)
            self.ed_port[did] = ed

        self.btn_connect = QPushButton("CONNECT (READ-ONLY)")
        theme.style(self.btn_connect, "button", "info")
        self.btn_connect.clicked.connect(self._toggle_connect)
        bl.addWidget(self.btn_connect)

        self.btn_refresh = QPushButton("REFRESH PARAMS")
        self.btn_refresh.setEnabled(False)
        theme.style(self.btn_refresh, "button", "text")
        self.btn_refresh.clicked.connect(self._on_refresh_params)
        bl.addWidget(self.btn_refresh)

        self.btn_recheck = QPushButton("RE-CHECK PRE-ARM")
        self.btn_recheck.setEnabled(False)
        theme.style(self.btn_recheck, "button", "info")
        self.btn_recheck.clicked.connect(self._on_recheck_prearm)
        bl.addWidget(self.btn_recheck)
        root.addWidget(bar)

        self.lbl_plan_ref = QLabel("Planned reference: D1 25 m (RTL 15 m) | D2 32 m (RTL 20 m) | Speed 5.0 m/s  (grey = no data)")
        theme.style(self.lbl_plan_ref, tone="muted")
        root.addWidget(self.lbl_plan_ref)

        self.lbl_ready = QLabel("NOT READY  —  0 / 28 checks green")
        self.lbl_ready.setAlignment(Qt.AlignCenter)
        theme.style(self.lbl_ready, "badge", "muted", size="value")
        root.addWidget(self.lbl_ready)

        reload_bar = QFrame()
        theme.style(reload_bar, "card")
        rl = QHBoxLayout(reload_bar)
        rl.setContentsMargins(8, 5, 8, 5)
        self.lbl_reload = QLabel("Post-flight kit reload: not required yet.")
        theme.style(self.lbl_reload, tone="muted")
        rl.addWidget(self.lbl_reload, stretch=1)
        self.btn_kits_reloaded = QPushButton("KITS RELOADED")
        self.btn_kits_reloaded.setEnabled(False)
        theme.style(self.btn_kits_reloaded, "button", "ready")
        self.btn_kits_reloaded.clicked.connect(self._on_kits_reloaded)
        rl.addWidget(self.btn_kits_reloaded)
        root.addWidget(reload_bar)

        rtk_bar = QFrame()
        theme.style(rtk_bar, "card")
        rkl = QHBoxLayout(rtk_bar)
        rkl.setContentsMargins(8, 5, 8, 5)
        self.chk_allow_no_rtk = QCheckBox("NO RTK BASE — accept flying WITHOUT RTK (before START only)")
        theme.style(self.chk_allow_no_rtk, tone="check")
        self.chk_allow_no_rtk.toggled.connect(self._on_allow_no_rtk_toggled)
        rkl.addWidget(self.chk_allow_no_rtk)
        self.lbl_rtk_chk = QLabel("RTK Base: NO BASE")
        theme.style(self.lbl_rtk_chk, tone="muted")
        rkl.addStretch(1)
        rkl.addWidget(self.lbl_rtk_chk)
        root.addWidget(rtk_bar)

        cards_row = QHBoxLayout()
        cards_row.setSpacing(10)
        self.cards = {
            1: DroneCheckCard(1, "info", self._cells.get(1, fl.DEFAULT_CELL_COUNT)),
            2: DroneCheckCard(2, "info", self._cells.get(2, fl.DEFAULT_CELL_COUNT)),
        }
        for did in (1, 2):
            self.cards[did].cells_changed.connect(self._on_cells_changed)
            for key, box in self.cards[did].before.items():
                box.setEnabled(self.hub is not None)
                box.clicked.connect(lambda on, d=did, k=key: self._on_before_flight(d, k, on))
        cards_row.addWidget(self.cards[1])
        cards_row.addWidget(self.cards[2])
        root.addLayout(cards_row, stretch=1)

    def _on_before_flight(self, did: int, key: str, on: bool):
        done = self.hub.before_flight[did]
        (done.add if on else done.discard)(key)
        self.hub.logger.log_command("BEFORE_FLIGHT", did, "TICKED" if on else "UNTICKED", key)
        self.cards[did].show_before_flight(done)

    def _on_cells_changed(self, did: int, cells: int):
        self._cells[did] = int(cells)
        fl.save_battery_cells(self._cells)
        self.refresh_ui()

    def set_plan_targets(self, alt1: float, alt2: float, speed_mps: float):
        self.expected_alt = {1: float(alt1), 2: float(alt2)}
        self.expected_speed = float(speed_mps)
        self.lbl_plan_ref.setText(
            f"Planned reference: D1 {alt1:.0f} m (RTL 15 m) | D2 {alt2:.0f} m (RTL 20 m) | Speed {speed_mps:.1f} m/s  (grey = no data)"
        )
        self.refresh_ui()

    def is_ready(self) -> bool:
        return bool(self.last_ready)

    def set_needs_kit_reload(self, needed: bool):
        self._needs_kit_reload = bool(needed)
        self._refresh_reload_button()

    def _both_disarmed(self) -> bool:
        if self.hub is None:
            return True
        return (self.hub.drones[1].armed is False) and (self.hub.drones[2].armed is False)

    def _refresh_reload_button(self):
        if self._needs_kit_reload:
            disarmed = self._both_disarmed()
            self.btn_kits_reloaded.setEnabled(disarmed)
            if disarmed:
                self.lbl_reload.setText("Post-flight: reload all 5 kit bays on both drones, then click KITS RELOADED.")
                theme.style(self.lbl_reload, tone="check")
            else:
                self.lbl_reload.setText("Post-flight: wait until BOTH drones are disarmed before confirming kit reload.")
                theme.style(self.lbl_reload, tone="blocked")
        else:
            self.btn_kits_reloaded.setEnabled(False)
            self.lbl_reload.setText("Post-flight kit reload: confirmed / not required.")
            theme.style(self.lbl_reload, tone="ready")

    def _on_kits_reloaded(self):
        if not self._both_disarmed():
            return
        self._needs_kit_reload = False
        self._refresh_reload_button()
        self.kits_reloaded_confirmed.emit()

    def set_rtk_locked(self, locked: bool):
        self.chk_allow_no_rtk.setEnabled(not bool(locked))

    def _on_allow_no_rtk_toggled(self, checked: bool):
        for did in (1, 2):
            with self.states[did].lock:
                self.states[did].rtk_allow_no_rtk = bool(checked)
        self.refresh_ui()

    def _toggle_connect(self):
        if self.hub is not None:
            return
        if self.monitor is not None:
            self.disconnect_monitor()
            return
        self.disconnect_monitor()
        ports = {1: self.ed_port[1].text().strip(), 2: self.ed_port[2].text().strip()}
        self.monitor = logic.CheckMonitor(self.states, ports)
        self.monitor.start()
        self.btn_connect.setText("DISCONNECT")
        theme.style(self.btn_connect, "button", "blocked")
        self.btn_refresh.setEnabled(True)

    def disconnect_monitor(self):
        if self.monitor is not None:
            self.monitor.stop()
            self.monitor = None
        self.btn_connect.setText("CONNECT (READ-ONLY)")
        theme.style(self.btn_connect, "button", "info")
        self.btn_refresh.setEnabled(False)

    def _on_refresh_params(self):
        if self.hub is not None:
            self.hub.refresh_params()
        elif self.monitor is not None:
            self.monitor.refresh_params()

    def _on_recheck_prearm(self):
        if self.hub is None:
            return
        def work():
            for did in (1, 2):
                if self.hub.get_conn_snapshot(did).get("link_ok"):
                    self.hub.run_prearm_checks(did)
        threading.Thread(target=work, daemon=True, name="RecheckPrearm").start()

    def refresh_ui(self):
        s1 = self.states[1].snapshot()
        s2 = self.states[2].snapshot()
        e1 = logic.evaluate_drone_checks(s1, s2, self.expected_alt[1], self.expected_speed)
        e2 = logic.evaluate_drone_checks(s2, s1, self.expected_alt[2], self.expected_speed)
        ready, green_cnt, total_cnt = logic.is_fleet_ready(e1, e2)

        if self.hub is not None:
            rec_st = self.hub.logger.recording_status() if hasattr(self.hub.logger, "recording_status") else {}
            ss1 = self.hub.service_snapshot(1)
            ss2 = self.hub.service_snapshot(2)
            cs1 = self.hub.get_conn_snapshot(1)
            cs2 = self.hub.get_conn_snapshot(2)
            ok1, grp1 = fl.evaluate_grouped_checks(
                1, service_snap=ss1, legacy_checks=e1,
                cells=fl.cells_for(1, self._cells, self.hub.is_proven_sim(1), ss1.get("params")),
                is_simulator=(cs1.get("medium") == "simulator"),
                rec_status=rec_st,
            )
            ok2, grp2 = fl.evaluate_grouped_checks(
                2, service_snap=ss2, legacy_checks=e2,
                cells=fl.cells_for(2, self._cells, self.hub.is_proven_sim(2), ss2.get("params")),
                is_simulator=(cs2.get("medium") == "simulator"),
                rec_status=rec_st,
            )
            for did, grp in ((1, grp1), (2, grp2)):         # a warning: it never changes READY
                st, det = mt.check_row(did)
                grp.append(("Motor Test", [("motor_test", "Motors on the bench", st, f"{st}: {det}")]))
                self.cards[did].show_before_flight(self.hub.before_flight[did])
            self.cards[1].apply_grouped_results(grp1)
            self.cards[2].apply_grouped_results(grp2)
            ready = bool(ready and ok1 and ok2)
            all_rows = [r for _g, rows in grp1 + grp2 for r in rows]
            green_cnt = sum(1 for r in all_rows if r[2] == fl.STATUS_GOOD)
            total_cnt = len(all_rows)
            has_red = any(r[2] == fl.STATUS_ACT for r in all_rows)
            watch = [f"D{d} {r[1]}" for d, g in ((1, grp1), (2, grp2)) for _g, rows in g for r in rows
                     if r[2] == fl.STATUS_WATCH]
        else:
            self.cards[1].apply_results(e1)
            self.cards[2].apply_results(e2)
            has_red = any(x[2] == "RED" for x in e1 + e2)
            watch = []

        self.last_ready = ready
        self._refresh_reload_button()
        st_txt = s1.get("rtk_status_text") or "NO BASE"
        age_s = s1.get("rtk_corr_age_s")
        age_str = f" ({age_s:.1f}s)" if age_s is not None else ""
        self.lbl_rtk_chk.setText(f"RTK Base: {st_txt}{age_str}")
        if ready:
            w_txt = f"  |  WATCH: {', '.join(watch)}" if watch else ""
            self.lbl_ready.setText(f"READY  —  {green_cnt} / {total_cnt} checks green{w_txt}")
            self.lbl_ready.setWordWrap(True)
            theme.style(self.lbl_ready, "badge", "ready", size="value")
        else:
            self.lbl_ready.setText(f"NOT READY  —  {green_cnt} / {total_cnt} checks green")
            theme.style(self.lbl_ready, "badge", "blocked" if has_red else "muted")

    def shutdown(self):
        self.timer.stop()
        self.disconnect_monitor()
