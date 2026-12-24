"""CONNECT page for NIDAR GCS (first tab): serial/radio/UDP/TCP, baud rate,
FIND DRONES, strict sysid 1/2 routing, single-drone support, and port memory."""
import threading

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QComboBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from gcs import logic

COMMON_ENDPOINTS = (
    "/dev/ttyUSB0",
    "/dev/ttyUSB1",
    "/dev/ttyACM0",
    "/dev/ttyACM1",
    "udpin:127.0.0.1:14600",
    "udpin:127.0.0.1:14610",
    "tcp:127.0.0.1:5762",
    "tcp:127.0.0.1:5772",
)


class DroneConnectCard(QFrame):
    """Connection & link-status card for one drone slot (1 or 2)."""

    connect_requested = pyqtSignal(int, str, int)
    disconnect_requested = pyqtSignal(int)

    def __init__(self, did: int, accent_hex: str, initial_port: str,
                 initial_baud: int = logic.DEFAULT_BAUD, parent=None):
        super().__init__(parent)
        self.did = did
        self.accent_hex = accent_hex
        self.setObjectName("ConnectCard")
        self.setStyleSheet("""
            QFrame#ConnectCard {
                background-color: #111827;
                border: 1px solid #1f2937;
                border-radius: 8px;
            }
        """)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 12, 14, 12)
        lay.setSpacing(8)

        top = QHBoxLayout()
        hdr = QLabel(f"DRONE {did}  (expects SYSID {did})")
        hdr.setStyleSheet(f"color: {accent_hex}; font-weight: bold; font-size: 14px;")
        top.addWidget(hdr)
        top.addStretch(1)
        self.lbl_badge = QLabel("NOT CONNECTED")
        self.lbl_badge.setStyleSheet(
            "background-color: #1e293b; color: #94a3b8; border: 1px solid #475569; "
            "border-radius: 4px; padding: 3px 9px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 11px; font-weight: bold;"
        )
        top.addWidget(self.lbl_badge)
        lay.addLayout(top)

        # Port + Baud + Connect/Disconnect
        cfg = QGridLayout()
        cfg.setHorizontalSpacing(8)
        cfg.setVerticalSpacing(6)

        lbl_p = QLabel("Port:")
        lbl_p.setStyleSheet("color: #cbd5e1; font-size: 12px; font-weight: bold;")
        self.cmb_port = QComboBox()
        self.cmb_port.setEditable(True)
        self.cmb_port.setStyleSheet(
            "background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; "
            "border-radius: 4px; padding: 4px 6px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;"
        )
        self.set_port_options(list(COMMON_ENDPOINTS), initial_port)

        lbl_b = QLabel("Baud:")
        lbl_b.setStyleSheet("color: #cbd5e1; font-size: 12px; font-weight: bold;")
        self.cmb_baud = QComboBox()
        self.cmb_baud.setStyleSheet(
            "background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; "
            "border-radius: 4px; padding: 4px 6px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;"
        )
        for b in logic.BAUD_RATES:
            self.cmb_baud.addItem(str(b), b)
        idx = self.cmb_baud.findData(int(initial_baud))
        if idx >= 0:
            self.cmb_baud.setCurrentIndex(idx)

        self.btn_conn = QPushButton("CONNECT")
        self.btn_conn.setStyleSheet(
            "QPushButton { background-color: #0284c7; color: #ffffff; border-radius: 5px; "
            "padding: 6px 14px; font-weight: bold; font-size: 11px; }"
            "QPushButton:hover { background-color: #0ea5e9; }"
        )
        self.btn_conn.clicked.connect(self._on_conn_click)

        self.btn_disc = QPushButton("DISCONNECT")
        self.btn_disc.setStyleSheet(
            "QPushButton { background-color: #334155; color: #e2e8f0; border-radius: 5px; "
            "padding: 6px 12px; font-weight: bold; font-size: 11px; }"
            "QPushButton:hover { background-color: #475569; }"
        )
        self.btn_disc.clicked.connect(lambda: self.disconnect_requested.emit(self.did))

        cfg.addWidget(lbl_p, 0, 0)
        cfg.addWidget(self.cmb_port, 0, 1, 1, 2)
        cfg.addWidget(lbl_b, 1, 0)
        cfg.addWidget(self.cmb_baud, 1, 1)
        btns = QHBoxLayout()
        btns.setSpacing(6)
        btns.addWidget(self.btn_conn)
        btns.addWidget(self.btn_disc)
        cfg.addLayout(btns, 1, 2)
        cfg.setColumnStretch(1, 1)
        lay.addLayout(cfg)

        # Telemetry & identity readout grid
        info_box = QFrame()
        info_box.setStyleSheet("background-color: #090d16; border: 1px solid #1f2937; border-radius: 6px;")
        ig = QGridLayout(info_box)
        ig.setContentsMargins(10, 8, 10, 8)
        ig.setHorizontalSpacing(10)
        ig.setVerticalSpacing(5)
        self.vals = {}
        fields = (
            ("sysid", "System ID"),
            ("firmware", "Firmware"),
            ("medium", "Connected By"),
            ("quality", "Link Quality"),
            ("age", "Last Message"),
            ("comp191", "Onboard Computer"),
        )
        for r, (k, title) in enumerate(fields):
            kl = QLabel(title + ":")
            kl.setStyleSheet("color: #94a3b8; font-size: 11px;")
            vl = QLabel("--")
            vl.setStyleSheet("color: #e2e8f0; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")
            ig.addWidget(kl, r, 0)
            ig.addWidget(vl, r, 1)
            self.vals[k] = vl
        ig.setColumnStretch(1, 1)
        lay.addWidget(info_box)

        self.lbl_note = QLabel("")
        self.lbl_note.setWordWrap(True)
        self.lbl_note.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        lay.addWidget(self.lbl_note)
        lay.addStretch(1)

    def set_port_options(self, ports: list, select_port: str = None):
        cur = select_port if select_port is not None else self.cmb_port.currentText().strip()
        seen = []
        for p in ([cur] if cur else []) + list(ports) + list(COMMON_ENDPOINTS):
            if p and p not in seen:
                seen.append(p)
        self.cmb_port.blockSignals(True)
        self.cmb_port.clear()
        for p in seen:
            self.cmb_port.addItem(p)
        if cur:
            self.cmb_port.setCurrentText(cur)
        self.cmb_port.blockSignals(False)

    def set_port_and_baud(self, port: str, baud: int):
        self.cmb_port.setCurrentText(port)
        idx = self.cmb_baud.findData(int(baud))
        if idx >= 0:
            self.cmb_baud.setCurrentIndex(idx)

    def _on_conn_click(self):
        port = self.cmb_port.currentText().strip()
        baud = int(self.cmb_baud.currentData() or logic.DEFAULT_BAUD)
        self.connect_requested.emit(self.did, port, baud)

    def update_status(self, snap: dict):
        # Reflect auto-swapped port cleanly if user isn't mid-edit
        if snap.get("port") and not self.cmb_port.hasFocus():
            if self.cmb_port.currentText().strip() != snap["port"]:
                self.cmb_port.setCurrentText(snap["port"])
        req = bool(snap.get("connected_requested"))
        id_err = snap.get("identity_error")
        link_ok = bool(snap.get("link_ok"))
        med = snap.get("medium") or "disconnected"

        if id_err:
            self.lbl_badge.setText("IDENTITY ERROR")
            self.lbl_badge.setStyleSheet(
                "background-color: #450a0a; color: #fca5a5; border: 1px solid #ef4444; "
                "border-radius: 4px; padding: 3px 9px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
            )
            self.lbl_note.setText(id_err)
            self.lbl_note.setStyleSheet("color: #f87171; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
        elif not req:
            self.lbl_badge.setText("NOT CONNECTED")
            self.lbl_badge.setStyleSheet(
                "background-color: #1e293b; color: #94a3b8; border: 1px solid #475569; "
                "border-radius: 4px; padding: 3px 9px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
            )
            self.lbl_note.setText("Disconnected (single-drone mode OK).")
            self.lbl_note.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        elif link_ok:
            self.lbl_badge.setText("CONNECTED")
            self.lbl_badge.setStyleSheet(
                "background-color: #064e3b; color: #6ee7b7; border: 1px solid #10b981; "
                "border-radius: 4px; padding: 3px 9px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
            )
            if med == "USB":
                self.lbl_note.setText("USB is for bench only — START MISSION disabled.")
                self.lbl_note.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;")
            elif med != "simulator":
                self.lbl_note.setText("Real drone (Stage 1: watch & ABORT only; plan upload blocked).")
                self.lbl_note.setStyleSheet("color: #38bdf8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
            else:
                self.lbl_note.setText("Simulator link active.")
                self.lbl_note.setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        else:
            self.lbl_badge.setText("NO LINK (retrying...)")
            self.lbl_badge.setStyleSheet(
                "background-color: #451a03; color: #fbbf24; border: 1px solid #f59e0b; "
                "border-radius: 4px; padding: 3px 9px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
            )
            err = snap.get("last_open_error")
            self.lbl_note.setText(err if err else "Waiting for heartbeat (auto-reconnecting)...")
            self.lbl_note.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")

        sysid = snap.get("sysid") or snap.get("seen_sysid")
        self.vals["sysid"].setText(str(sysid) if sysid is not None else "--")
        self.vals["firmware"].setText(snap.get("firmware_version") or "--")
        med_txt = f"{med} ({snap.get('baud', logic.DEFAULT_BAUD)} baud)" if (req and med not in ("simulator", "network", "disconnected")) else med
        self.vals["medium"].setText(med_txt)
        lq = snap.get("link_quality_pct")
        self.vals["quality"].setText(f"{lq}%" if lq is not None and req else "--")
        age = snap.get("link_age_s")
        self.vals["age"].setText(f"{age:.1f} s" if age is not None and req else "--")
        if not req:
            self.vals["comp191"].setText("--")
            self.vals["comp191"].setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")
        elif snap.get("comp191_present"):
            self.vals["comp191"].setText("PRESENT (comp 191)")
            self.vals["comp191"].setStyleSheet("color: #34d399; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")
        else:
            self.vals["comp191"].setText("NOT SEEN")
            self.vals["comp191"].setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")


class ConnectPage(QWidget):
    """First tab: connect one or two drones via USB/radio/UDP/TCP, FIND DRONES, sysid routing."""

    probe_finished = pyqtSignal(list)

    def __init__(self, hub, ports_config_path: str = None, probe_fn=None, parent=None):
        super().__init__(parent)
        self.hub = hub
        self.ports_config_path = ports_config_path or logic.PORTS_CONFIG_PATH
        self._probe_fn = probe_fn or logic.probe_serial_ports
        self._probing = False
        self._last_found = []

        self.probe_finished.connect(self._on_probe_finished)
        self._build_ui()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_ui)
        self.timer.start(250)

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)

        # Toolbar
        bar = QFrame()
        bar.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        bl = QHBoxLayout(bar)
        bl.setContentsMargins(10, 8, 10, 8)
        bl.setSpacing(8)

        self.btn_refresh = QPushButton("REFRESH PORTS")
        self.btn_refresh.setStyleSheet(
            "QPushButton { background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; "
            "border-radius: 5px; padding: 6px 12px; font-weight: bold; font-size: 11px; }"
        )
        self.btn_refresh.clicked.connect(self.refresh_serial_ports)
        bl.addWidget(self.btn_refresh)

        self.btn_find = QPushButton("FIND DRONES")
        self.btn_find.setStyleSheet(
            "QPushButton { background-color: #059669; color: #ffffff; border-radius: 5px; "
            "padding: 6px 14px; font-weight: bold; font-size: 11px; }"
            "QPushButton:hover { background-color: #10b981; }"
        )
        self.btn_find.clicked.connect(self.start_find_drones)
        bl.addWidget(self.btn_find)

        self.btn_apply_found = QPushButton("USE FOUND PORTS")
        self.btn_apply_found.setEnabled(False)
        self.btn_apply_found.setStyleSheet(
            "QPushButton { background-color: #0369a1; color: #ffffff; border-radius: 5px; "
            "padding: 6px 12px; font-weight: bold; font-size: 11px; }"
            "QPushButton:disabled { background-color: #1e293b; color: #64748b; }"
        )
        self.btn_apply_found.clicked.connect(self._apply_found_ports)
        bl.addWidget(self.btn_apply_found)

        self.lbl_scan = QLabel("Baud default 115200 (SIYI HM30 USB: /dev/ttyUSB0 or /dev/ttyACM0). Works with 1 or 2 drones.")
        self.lbl_scan.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        bl.addWidget(self.lbl_scan, stretch=1)
        root.addWidget(bar)

        # Red identity / duplicate / firmware banner
        self.lbl_id_err = QLabel("")
        self.lbl_id_err.setVisible(False)
        self.lbl_id_err.setWordWrap(True)
        self.lbl_id_err.setStyleSheet(
            "background-color: #450a0a; color: #fca5a5; border: 2px solid #ef4444; "
            "border-radius: 6px; padding: 8px 12px; font-size: 13px; font-weight: bold;"
        )
        root.addWidget(self.lbl_id_err)

        # Drone 1 & Drone 2 cards side-by-side
        row = QHBoxLayout()
        row.setSpacing(10)
        self.cards = {
            1: DroneConnectCard(1, "#38bdf8", self.hub.ports.get(1, "/dev/ttyUSB0"),
                                self.hub.bauds.get(1, logic.DEFAULT_BAUD)),
            2: DroneConnectCard(2, "#34d399", self.hub.ports.get(2, "/dev/ttyUSB1"),
                                self.hub.bauds.get(2, logic.DEFAULT_BAUD)),
        }
        for did in (1, 2):
            self.cards[did].connect_requested.connect(self._on_connect_slot)
            self.cards[did].disconnect_requested.connect(self._on_disconnect_slot)
            row.addWidget(self.cards[did])
        root.addLayout(row)

        # FIND DRONES results table
        self.tbl_found = QTableWidget(0, 4)
        self.tbl_found.setHorizontalHeaderLabels(["Port", "Baud", "Description", "Detected Drone"])
        self.tbl_found.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_found.setMaximumHeight(160)
        self.tbl_found.setStyleSheet(
            "QTableWidget { background-color: #090d16; color: #e2e8f0; border: 1px solid #1f2937; "
            "gridline-color: #1f2937; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; }"
            "QHeaderView::section { background-color: #111827; color: #38bdf8; border: 1px solid #1f2937; padding: 4px; }"
        )
        root.addWidget(self.tbl_found)

    def refresh_serial_ports(self):
        devs = [p["device"] for p in logic.list_available_serial_ports()]
        for did in (1, 2):
            self.cards[did].set_port_options(devs)
        self.lbl_scan.setText(f"Found {len(devs)} serial port(s): {', '.join(devs) if devs else 'none'}")

    def start_find_drones(self):
        if self._probing:
            return
        self._probing = True
        self.btn_find.setEnabled(False)
        self.lbl_scan.setText("Scanning serial ports for MAVLink heartbeats...")

        def worker():
            try:
                res = self._probe_fn()
            except Exception as e:
                res = [{"port": "-", "baud": 0, "description": "", "sysid": None,
                        "is_arducopter": False, "status": f"scan error: {e}"}]
            self.probe_finished.emit(res)

        threading.Thread(target=worker, daemon=True, name="FindDrones").start()

    def _on_probe_finished(self, results: list):
        self._probing = False
        self.btn_find.setEnabled(True)
        self._last_found = results or []
        self.tbl_found.setRowCount(len(self._last_found))
        valid_cnt = 0
        for r, item in enumerate(self._last_found):
            self.tbl_found.setItem(r, 0, QTableWidgetItem(str(item.get("port", ""))))
            self.tbl_found.setItem(r, 1, QTableWidgetItem(str(item.get("baud", ""))))
            self.tbl_found.setItem(r, 2, QTableWidgetItem(str(item.get("description", ""))))
            self.tbl_found.setItem(r, 3, QTableWidgetItem(str(item.get("status", ""))))
            if item.get("sysid") in (1, 2) and item.get("is_arducopter"):
                valid_cnt += 1
        self.btn_apply_found.setEnabled(valid_cnt > 0)
        self.lbl_scan.setText(f"FIND DRONES finished: {len(self._last_found)} port(s) checked, {valid_cnt} ArduCopter drone(s) answered.")

    def _apply_found_ports(self):
        for item in self._last_found:
            sid = item.get("sysid")
            if sid in (1, 2) and item.get("is_arducopter"):
                self.cards[sid].set_port_and_baud(item["port"], item["baud"])
        self._save_current_ports()

    def _save_current_ports(self):
        cfg = {
            did: {
                "port": self.cards[did].cmb_port.currentText().strip(),
                "baud": int(self.cards[did].cmb_baud.currentData() or logic.DEFAULT_BAUD),
            }
            for did in (1, 2)
        }
        logic.save_ports(cfg, self.ports_config_path)

    def _on_connect_slot(self, did: int, port: str, baud: int):
        self._save_current_ports()
        self.hub.connect_drone(did, port, baud)

    def _on_disconnect_slot(self, did: int):
        self.hub.disconnect_drone(did)

    def refresh_ui(self):
        for did in (1, 2):
            self.cards[did].update_status(self.hub.get_conn_snapshot(did))
        has_err, err_msg = self.hub.has_identity_error()
        self.lbl_id_err.setVisible(has_err)
        if has_err:
            self.lbl_id_err.setText(f"BLOCKED (uploads & START disabled): {err_msg}")
