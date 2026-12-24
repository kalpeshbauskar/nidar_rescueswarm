"""CHECK page for NIDAR GCS: strictly read-only pre-flight checks for both drones."""
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QCheckBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from gcs import logic

STATUS_COLORS = {
    "GREEN": "#10b981",
    "RED": "#ef4444",
    "GREY": "#64748b",
}


class DroneCheckCard(QFrame):
    """Read-only green/red/grey checklist card for one drone."""

    CHECK_ORDER = (
        ("link", "Link"),
        ("gps", "GPS / RTK"),
        ("sats", "Satellites"),
        ("battery", "Battery"),
        ("fence", "Fence"),
        ("fence_alt", "FENCE_ALT_MAX"),
        ("wpnav_speed", "WPNAV_SPEED"),
        ("rtl_alt", "RTL_ALT"),
        ("rtl_loit", "RTL_LOIT_TIME"),
        ("plan_ok", "Plan OK"),
        ("rally_pt", "ABORT Rally"),
        ("pad_wait", "Pad Wait Pt"),
        ("bays", "Bays Closed"),
        ("camera", "Camera"),
        ("rtk", "RTK corrections"),
    )

    def __init__(self, drone_id: int, accent_hex: str, parent=None):
        super().__init__(parent)
        self.setObjectName("CheckCard")
        self.setStyleSheet("""
            QFrame#CheckCard {
                background-color: #111827;
                border: 1px solid #1f2937;
                border-radius: 8px;
            }
        """)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 12, 14, 12)
        lay.setSpacing(6)

        hdr = QLabel(f"DRONE {drone_id}  (expected sysid {drone_id})")
        hdr.setStyleSheet(f"color: {accent_hex}; font-weight: bold; font-size: 14px;")
        lay.addWidget(hdr)

        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(6)
        self.dots = {}
        self.vals = {}
        for r, (key, title) in enumerate(self.CHECK_ORDER):
            dot = QLabel("●")
            dot.setStyleSheet("color: #64748b; font-size: 15px;")
            dot.setFixedWidth(18)

            kl = QLabel(title)
            kl.setStyleSheet("color: #e2e8f0; font-size: 12px; font-weight: bold;")

            vl = QLabel("no data")
            vl.setStyleSheet("color: #64748b; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")

            grid.addWidget(dot, r, 0)
            grid.addWidget(kl, r, 1)
            grid.addWidget(vl, r, 2)
            self.dots[key] = dot
            self.vals[key] = vl
        grid.setColumnStretch(2, 1)
        lay.addLayout(grid)
        lay.addStretch(1)

    def apply_results(self, results: list):
        for key, _label, status, detail in results:
            col = STATUS_COLORS.get(status, "#64748b")
            self.dots[key].setStyleSheet(f"color: {col}; font-size: 15px;")
            self.vals[key].setText(detail)
            self.vals[key].setStyleSheet(
                f"color: {col}; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
            )


class CheckPage(QWidget):
    """Read-only pre-flight Check page showing READY only when ALL items are green."""

    kits_reloaded_confirmed = pyqtSignal()

    def __init__(self, port1="udpin:127.0.0.1:14600", port2="udpin:127.0.0.1:14610",
                 hub=None, parent=None):
        super().__init__(parent)
        self.hub = hub
        self._needs_kit_reload = False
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
            self.btn_connect.setStyleSheet(
                "QPushButton { background-color: #064e3b; color: #6ee7b7; border: 1px solid #10b981; "
                "border-radius: 5px; padding: 6px 14px; font-weight: bold; font-size: 11px; }"
            )
            self.btn_refresh.setEnabled(True)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_ui)
        self.timer.start(250)

    def _build_ui(self, port1: str, port2: str):
        root = QVBoxLayout(self)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)

        # Connection bar (read-only)
        bar = QFrame()
        bar.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        bl = QHBoxLayout(bar)
        bl.setContentsMargins(10, 8, 10, 8)
        bl.setSpacing(8)

        self.ed_port = {}
        for did, default_port in ((1, port1), (2, port2)):
            lbl = QLabel(f"D{did}:")
            lbl.setStyleSheet(f"color: {'#38bdf8' if did == 1 else '#34d399'}; font-weight: bold;")
            ed = QLineEdit(default_port)
            ed.setStyleSheet(
                "background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; "
                "border-radius: 4px; padding: 4px 6px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;"
            )
            bl.addWidget(lbl)
            bl.addWidget(ed, stretch=1)
            self.ed_port[did] = ed

        self.btn_connect = QPushButton("CONNECT (READ-ONLY)")
        self.btn_connect.setStyleSheet(
            "QPushButton { background-color: #0284c7; color: #ffffff; border-radius: 5px; "
            "padding: 6px 14px; font-weight: bold; font-size: 11px; }"
            "QPushButton:hover { background-color: #0ea5e9; }"
        )
        self.btn_connect.clicked.connect(self._toggle_connect)
        bl.addWidget(self.btn_connect)

        self.btn_refresh = QPushButton("REFRESH PARAMS")
        self.btn_refresh.setEnabled(False)
        self.btn_refresh.setStyleSheet(
            "QPushButton { background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; "
            "border-radius: 5px; padding: 6px 12px; font-weight: bold; font-size: 11px; }"
            "QPushButton:disabled { color: #475569; }"
        )
        self.btn_refresh.clicked.connect(self._on_refresh_params)
        bl.addWidget(self.btn_refresh)
        root.addWidget(bar)

        # Planned reference note
        self.lbl_plan_ref = QLabel("Planned reference: D1 25 m (RTL 15 m) | D2 32 m (RTL 20 m) | Speed 5.0 m/s  (grey = no data)")
        self.lbl_plan_ref.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        root.addWidget(self.lbl_plan_ref)

        # Big READY / NOT READY banner
        self.lbl_ready = QLabel("NOT READY  —  0 / 28 checks green")
        self.lbl_ready.setAlignment(Qt.AlignCenter)
        self.lbl_ready.setStyleSheet(
            "background-color: #1e293b; color: #94a3b8; border: 2px solid #475569; "
            "border-radius: 8px; padding: 12px; font-size: 20px; font-weight: bold;"
        )
        root.addWidget(self.lbl_ready)

        # G1: Post-flight "Kits reloaded" confirmation bar (enabled only when both disarmed)
        reload_bar = QFrame()
        reload_bar.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        rl = QHBoxLayout(reload_bar)
        rl.setContentsMargins(10, 6, 10, 6)
        self.lbl_reload = QLabel("Post-flight kit reload: not required yet.")
        self.lbl_reload.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        rl.addWidget(self.lbl_reload, stretch=1)
        self.btn_kits_reloaded = QPushButton("KITS RELOADED")
        self.btn_kits_reloaded.setEnabled(False)
        self.btn_kits_reloaded.setStyleSheet(
            "QPushButton { background-color: #1e293b; color: #64748b; border: 1px solid #334155; "
            "border-radius: 5px; padding: 5px 14px; font-weight: bold; font-size: 11px; }"
            "QPushButton:enabled { background-color: #059669; color: #ffffff; border: 1px solid #34d399; }"
        )
        self.btn_kits_reloaded.clicked.connect(self._on_kits_reloaded)
        rl.addWidget(self.btn_kits_reloaded)
        root.addWidget(reload_bar)

        # Stage 2: Allow flying without RTK (only before start, when no base is ready)
        rtk_bar = QFrame()
        rtk_bar.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        rkl = QHBoxLayout(rtk_bar)
        rkl.setContentsMargins(10, 6, 10, 6)
        self.chk_allow_no_rtk = QCheckBox("NO RTK BASE — accept flying WITHOUT RTK (before START only)")
        self.chk_allow_no_rtk.setStyleSheet("color: #fbbf24; font-weight: bold; font-size: 11px;")
        self.chk_allow_no_rtk.toggled.connect(self._on_allow_no_rtk_toggled)
        rkl.addWidget(self.chk_allow_no_rtk)
        self.lbl_rtk_chk = QLabel("RTK Base: NO BASE")
        self.lbl_rtk_chk.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        rkl.addStretch(1)
        rkl.addWidget(self.lbl_rtk_chk)
        root.addWidget(rtk_bar)

        # Side-by-side Drone 1 & Drone 2 cards
        cards_row = QHBoxLayout()
        cards_row.setSpacing(10)
        self.cards = {
            1: DroneCheckCard(1, "#38bdf8"),
            2: DroneCheckCard(2, "#34d399"),
        }
        cards_row.addWidget(self.cards[1])
        cards_row.addWidget(self.cards[2])
        root.addLayout(cards_row, stretch=1)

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
            can = self._both_disarmed()
            self.btn_kits_reloaded.setEnabled(can)
            if can:
                self.lbl_reload.setText("MISSION DONE — confirm physical kits are reloaded to unlock next START.")
                self.lbl_reload.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")
            else:
                self.lbl_reload.setText("MISSION DONE — wait until BOTH drones are disarmed before confirming reload.")
                self.lbl_reload.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")
        else:
            self.btn_kits_reloaded.setEnabled(False)
            self.lbl_reload.setText("Kits reloaded: confirmed / ready.")
            self.lbl_reload.setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")

    def _on_kits_reloaded(self):
        if not self._needs_kit_reload or not self._both_disarmed():
            return
        self._needs_kit_reload = False
        self._refresh_reload_button()
        self.kits_reloaded_confirmed.emit()

    def _on_allow_no_rtk_toggled(self, checked: bool):
        for did in (1, 2):
            with self.states[did].lock:
                self.states[did].rtk_allow_no_rtk = bool(checked)
        self.refresh_ui()

    def set_rtk_locked(self, locked: bool):
        self.chk_allow_no_rtk.setEnabled(not locked)

    def _toggle_connect(self):
        if self.hub is not None:
            return
        if self.monitor is not None:
            self.disconnect_monitor()
        else:
            self.connect_monitor()

    def connect_monitor(self):
        if self.hub is not None:
            return
        self.disconnect_monitor()
        ports = {1: self.ed_port[1].text().strip(), 2: self.ed_port[2].text().strip()}
        self.monitor = logic.CheckMonitor(self.states, ports)
        self.monitor.start()
        self.btn_connect.setText("DISCONNECT")
        self.btn_connect.setStyleSheet(
            "QPushButton { background-color: #b91c1c; color: #ffffff; border-radius: 5px; "
            "padding: 6px 14px; font-weight: bold; font-size: 11px; }"
        )
        self.btn_refresh.setEnabled(True)

    def disconnect_monitor(self):
        if self.monitor is not None:
            self.monitor.stop()
            self.monitor = None
        self.btn_connect.setText("CONNECT (READ-ONLY)")
        self.btn_connect.setStyleSheet(
            "QPushButton { background-color: #0284c7; color: #ffffff; border-radius: 5px; "
            "padding: 6px 14px; font-weight: bold; font-size: 11px; }"
        )
        self.btn_refresh.setEnabled(False)

    def _on_refresh_params(self):
        if self.hub is not None:
            self.hub.refresh_params()
        elif self.monitor is not None:
            self.monitor.refresh_params()

    def refresh_ui(self):
        s1 = self.states[1].snapshot()
        s2 = self.states[2].snapshot()
        e1 = logic.evaluate_drone_checks(s1, s2, self.expected_alt[1], self.expected_speed)
        e2 = logic.evaluate_drone_checks(s2, s1, self.expected_alt[2], self.expected_speed)
        self.cards[1].apply_results(e1)
        self.cards[2].apply_results(e2)

        ready, green_cnt, total_cnt = logic.is_fleet_ready(e1, e2)
        self.last_ready = ready
        self._refresh_reload_button()
        st_txt = s1.get("rtk_status_text") or "NO BASE"
        age_s = s1.get("rtk_corr_age_s")
        age_str = f" ({age_s:.1f}s)" if age_s is not None else ""
        self.lbl_rtk_chk.setText(f"RTK Base: {st_txt}{age_str}")
        if ready:
            self.lbl_ready.setText(f"READY  —  {green_cnt} / {total_cnt} checks green")
            self.lbl_ready.setStyleSheet(
                "background-color: #064e3b; color: #6ee7b7; border: 2px solid #10b981; "
                "border-radius: 8px; padding: 12px; font-size: 20px; font-weight: bold;"
            )
        else:
            has_red = any(x[2] == "RED" for x in e1 + e2)
            bg = "#450a0a" if has_red else "#1e293b"
            fg = "#fca5a5" if has_red else "#94a3b8"
            bd = "#ef4444" if has_red else "#475569"
            self.lbl_ready.setText(f"NOT READY  —  {green_cnt} / {total_cnt} checks green")
            self.lbl_ready.setStyleSheet(
                f"background-color: {bg}; color: {fg}; border: 2px solid {bd}; "
                "border-radius: 8px; padding: 12px; font-size: 20px; font-weight: bold;"
            )

    def shutdown(self):
        self.timer.stop()
        self.disconnect_monitor()
