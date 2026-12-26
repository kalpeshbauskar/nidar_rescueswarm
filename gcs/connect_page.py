"""CONNECT page for NIDAR GCS (first tab): serial/radio/UDP/TCP, baud rate,
FIND DRONES, strict sysid 1/2 routing, single-drone support, and port memory."""
import threading

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QPushButton,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from gcs import theme
from gcs import error_help
from gcs import flight_logic as fl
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
    hm30_toggled = pyqtSignal(int, bool)

    def __init__(self, did: int, accent_hex: str, initial_port: str,
                 initial_baud: int = logic.DEFAULT_BAUD, parent=None):
        super().__init__(parent)
        self.did = did
        self.accent_hex = accent_hex
        self.setObjectName("ConnectCard")
        theme.style(self, "card")
        lay = QVBoxLayout(self)
        lay.setContentsMargins(14, 12, 14, 12)
        lay.setSpacing(8)

        top = QHBoxLayout()
        hdr = QLabel(f"DRONE {did}  (expects SYSID {did})")
        theme.style(hdr, None, accent_hex, size="title")
        top.addWidget(hdr)
        top.addStretch(1)
        self.lbl_badge = QLabel("NOT CONNECTED")
        theme.style(self.lbl_badge, "badge", "muted")
        top.addWidget(self.lbl_badge)
        lay.addLayout(top)

        # Port + Baud + Connect/Disconnect
        cfg = QGridLayout()
        cfg.setHorizontalSpacing(8)
        cfg.setVerticalSpacing(6)

        lbl_p = QLabel("Port:")
        theme.style(lbl_p, tone="muted")
        self.cmb_port = QComboBox()
        self.cmb_port.setEditable(True)
        self.set_port_options(list(COMMON_ENDPOINTS), initial_port)

        lbl_b = QLabel("Baud:")
        theme.style(lbl_b, tone="muted")
        self.cmb_baud = QComboBox()
        for b in logic.BAUD_RATES:
            self.cmb_baud.addItem(str(b), b)
        idx = self.cmb_baud.findData(int(initial_baud))
        if idx >= 0:
            self.cmb_baud.setCurrentIndex(idx)

        self.btn_conn = QPushButton("CONNECT")
        theme.style(self.btn_conn, "button", "info")
        self.btn_conn.clicked.connect(self._on_conn_click)

        self.btn_disc = QPushButton("DISCONNECT")
        theme.style(self.btn_disc, "button", "text")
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
        self.chk_hm30 = QCheckBox("Confirm HM30 / Radio link (not flight controller USB)")
        theme.style(self.chk_hm30, tone="muted")
        self.hm30_port = None         # the port this tick was given for; a tick never moves to another port
        self.chk_hm30.toggled.connect(self._on_hm30_toggled)
        cfg.addWidget(self.chk_hm30, 2, 0, 1, 3)
        self.lbl_usb_info = QLabel("")
        self.lbl_usb_info.setWordWrap(True)
        theme.style(self.lbl_usb_info, tone="muted")
        cfg.addWidget(self.lbl_usb_info, 3, 0, 1, 3)
        cfg.setColumnStretch(1, 1)
        lay.addLayout(cfg)

        # Telemetry & identity readout grid
        info_box = QFrame()
        theme.style(info_box, "well")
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
            ("rtk", "RTK Fix / Sats / Acc"),
            ("rtcm", "RTK Fixed / RTCM Rate"),
        )
        for r, (k, title) in enumerate(fields):
            kl = QLabel(title + ":")
            theme.style(kl, tone="muted")
            vl = QLabel("--")
            theme.style(vl, tone="text")
            ig.addWidget(kl, r, 0)
            ig.addWidget(vl, r, 1)
            self.vals[k] = vl
        ig.setColumnStretch(1, 1)
        lay.addWidget(info_box)

        self.lbl_note = QLabel("")
        self.lbl_note.setWordWrap(True)
        theme.style(self.lbl_note, tone="muted")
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

    def _on_hm30_toggled(self, checked: bool):
        self.hm30_toggled.emit(self.did, bool(checked))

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
            theme.style(self.lbl_badge, "badge", "blocked")
            self.lbl_note.setText(error_help.explain_link(snap))
            theme.style(self.lbl_note, tone="blocked")
        elif not req:
            self.lbl_badge.setText("NOT CONNECTED")
            theme.style(self.lbl_badge, "badge", "muted")
            self.lbl_note.setText("Disconnected (single-drone mode OK).")
            theme.style(self.lbl_note, tone="muted")
        elif link_ok:
            self.lbl_badge.setText("CONNECTED")
            theme.style(self.lbl_badge, "badge", "ready")
            if med == "USB":
                self.lbl_note.setText("USB is for bench only — START MISSION disabled.")
                theme.style(self.lbl_note, tone="check")
            elif med != "simulator":
                self.lbl_note.setText("Real drone (Stage 1: watch & ABORT only; plan upload blocked).")
                theme.style(self.lbl_note, tone="info")
            else:
                self.lbl_note.setText("Simulator link active.")
                theme.style(self.lbl_note, tone="ready")
        else:
            self.lbl_badge.setText("NO LINK (retrying...)")
            theme.style(self.lbl_badge, "badge", "check")
            self.lbl_note.setText(error_help.explain_link(snap) + " (Trying again by itself.)")
            theme.style(self.lbl_note, tone="check")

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
            theme.style(self.vals["comp191"], tone="muted")
        elif snap.get("comp191_present"):
            self.vals["comp191"].setText("PRESENT (comp 191)")
            theme.style(self.vals["comp191"], tone="ready")
        else:
            self.vals["comp191"].setText("NOT SEEN")
            theme.style(self.vals["comp191"], tone="check")

        gf = snap.get("gps_fix") or "--"
        gs = snap.get("satellites")
        eph = snap.get("gps_eph_m")
        acc_txt = f"{eph:.2f} m" if eph is not None else "--"
        self.vals["rtk"].setText(f"{gf} | {snap.get('gps_sats') or gs or '--'} | {acc_txt}" if req else "--")
        fix_s = snap.get("rtk_fixed_s", 0.0)
        bps = snap.get("rtcm_bps", 0.0)
        self.vals["rtcm"].setText(f"FIXED {fix_s:.0f} s | {bps:.0f} B/s" if req else "--")

        looks_fc = bool(snap.get("usb_looks_like_fc"))
        det_reason = snap.get("usb_detect_reason") or ""
        hm30_ok = bool(snap.get("hm30_confirmed"))
        if looks_fc:
            if self.chk_hm30.isChecked():
                self.chk_hm30.blockSignals(True)
                self.chk_hm30.setChecked(False)
                self.chk_hm30.blockSignals(False)
            self.chk_hm30.setEnabled(False)
            self.lbl_usb_info.setText(f"REFUSED HM30 CONFIRM: {det_reason} (flight controller USB)")
            theme.style(self.lbl_usb_info, tone="blocked")
        else:
            self.chk_hm30.setEnabled(True)
            # A tick for a port that is not connected yet is kept until CONNECT
            waiting = self.hm30_port is not None and self.hm30_port != (snap.get("port") or "")
            if self.chk_hm30.isChecked() != hm30_ok and not waiting:
                self.chk_hm30.blockSignals(True)
                self.chk_hm30.setChecked(hm30_ok)
                self.chk_hm30.blockSignals(False)
            if det_reason:
                self.lbl_usb_info.setText(f"USB check: {det_reason}")
                theme.style(self.lbl_usb_info, None, "ready" if hm30_ok else "check")
            else:
                self.lbl_usb_info.setText("")


class ConnectPage(QWidget):
    """First tab: connect one or two drones via USB/radio/UDP/TCP, FIND DRONES, sysid routing."""

    probe_finished = pyqtSignal(list)

    def __init__(self, hub, rtk_manager=None, ports_config_path: str = None, probe_fn=None, parent=None):
        super().__init__(parent)
        self.hub = hub
        self.rtk = rtk_manager
        self._rtk_problem = ""
        self.ports_config_path = ports_config_path or logic.PORTS_CONFIG_PATH
        self._probe_fn = probe_fn or logic.probe_serial_ports
        self._probing = False
        self._last_found = []
        self._port_meta = {}

        self.probe_finished.connect(self._on_probe_finished)
        self._build_ui()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_ui)
        self.timer.start(250)

    def _build_ui(self):
        root = theme.scroll_layout(self, 10, 10)

        # Toolbar
        bar = QFrame()
        theme.style(bar, "card")
        bl = QHBoxLayout(bar)
        bl.setContentsMargins(10, 8, 10, 8)
        bl.setSpacing(8)

        self.btn_refresh = QPushButton("REFRESH PORTS")
        theme.style(self.btn_refresh, "button", "text")
        self.btn_refresh.clicked.connect(self.refresh_serial_ports)
        bl.addWidget(self.btn_refresh)

        self.btn_find = QPushButton("FIND DRONES")
        theme.style(self.btn_find, "button", "ready")
        self.btn_find.clicked.connect(self.start_find_drones)
        bl.addWidget(self.btn_find)

        self.btn_apply_found = QPushButton("USE FOUND PORTS")
        self.btn_apply_found.setEnabled(False)
        theme.style(self.btn_apply_found, "button", "info")
        self.btn_apply_found.clicked.connect(self._apply_found_ports)
        bl.addWidget(self.btn_apply_found)

        self.lbl_scan = QLabel("Baud default 115200 (SIYI HM30 USB: /dev/ttyUSB0 or /dev/ttyACM0). Works with 1 or 2 drones.")
        theme.style(self.lbl_scan, tone="muted")
        bl.addWidget(self.lbl_scan, stretch=1)
        root.addWidget(bar)

        # Red identity / duplicate / firmware banner
        self.lbl_id_err = QLabel("")
        self.lbl_id_err.setVisible(False)
        self.lbl_id_err.setWordWrap(True)
        theme.style(self.lbl_id_err, "badge", "blocked", size="title")
        root.addWidget(self.lbl_id_err)

        # Drone 1 & Drone 2 cards side-by-side
        row = QHBoxLayout()
        row.setSpacing(10)
        self.cards = {
            1: DroneConnectCard(1, "info", self.hub.ports.get(1, "/dev/ttyUSB0"),
                                self.hub.bauds.get(1, logic.DEFAULT_BAUD)),
            2: DroneConnectCard(2, "info", self.hub.ports.get(2, "/dev/ttyUSB1"),
                                self.hub.bauds.get(2, logic.DEFAULT_BAUD)),
        }
        for did in (1, 2):
            self.cards[did].connect_requested.connect(self._on_connect_slot)
            self.cards[did].disconnect_requested.connect(self._on_disconnect_slot)
            self.cards[did].hm30_toggled.connect(self._on_hm30_toggled)
            row.addWidget(self.cards[did])
        root.addLayout(row)

        # FIND DRONES results table
        self.tbl_found = QTableWidget(0, 4)
        self.tbl_found.setHorizontalHeaderLabels(["Port", "Baud", "Description", "Detected Drone"])
        self.tbl_found.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_found.setMaximumHeight(120)
        root.addWidget(self.tbl_found)

        # Stage 2: RTK Base (ZED-F9P) Panel
        rtk_box = QFrame()
        rtk_box.setObjectName("RtkCard")
        theme.style(rtk_box, "card")
        rl = QVBoxLayout(rtk_box)
        rl.setContentsMargins(12, 8, 12, 8)
        rl.setSpacing(6)

        rt_hdr = QHBoxLayout()
        rt_title = QLabel("RTK BASE (ZED-F9P USB — NO INTERNET REQUIRED)")
        theme.style(rt_title, tone="info")
        rt_hdr.addWidget(rt_title)
        rt_hdr.addStretch(1)
        self.lbl_rtk_badge = QLabel("NO BASE")
        theme.style(self.lbl_rtk_badge, "badge", "muted")
        rt_hdr.addWidget(self.lbl_rtk_badge)
        rl.addLayout(rt_hdr)

        r_cfg = QHBoxLayout()
        self.cmb_rtk_port = QComboBox(); self.cmb_rtk_port.setEditable(True)
        for p in ("/dev/ttyACM0", "/dev/ttyUSB0", "/dev/ttyACM1"):
            self.cmb_rtk_port.addItem(p)
        self.cmb_rtk_baud = QComboBox()
        for b in (38400, 57600, 115200, 230400, 460800):
            self.cmb_rtk_baud.addItem(str(b), b)
        self.cmb_rtk_baud.setCurrentIndex(2)  # 115200 default
        self.cmb_rtk_mode = QComboBox()
        self.cmb_rtk_mode.addItems(["SURVEY-IN", "FIXED"])
        self.sp_svin_dur = QSpinBox(); self.sp_svin_dur.setRange(10, 600); self.sp_svin_dur.setValue(60); self.sp_svin_dur.setSuffix(" s")
        self.sp_svin_acc = QDoubleSpinBox(); self.sp_svin_acc.setRange(0.2, 10.0); self.sp_svin_acc.setValue(2.0); self.sp_svin_acc.setSuffix(" m")
        self.ed_fix_lat = QLineEdit(); self.ed_fix_lat.setPlaceholderText("Fixed Lat")
        self.ed_fix_lon = QLineEdit(); self.ed_fix_lon.setPlaceholderText("Fixed Lon")
        self.ed_fix_alt = QLineEdit(); self.ed_fix_alt.setPlaceholderText("Alt m")
        self.btn_rtk_conn = QPushButton("CONNECT BASE")
        theme.style(self.btn_rtk_conn, "button", "info")
        self.btn_rtk_conn.clicked.connect(self._on_rtk_connect)
        self.btn_rtk_disc = QPushButton("DISCONNECT BASE")
        theme.style(self.btn_rtk_disc, "button", "text")
        self.btn_rtk_disc.clicked.connect(self._on_rtk_disconnect)
        for w in (QLabel("Port:"), self.cmb_rtk_port, QLabel("Baud:"), self.cmb_rtk_baud,
                  self.cmb_rtk_mode, self.sp_svin_dur, self.sp_svin_acc,
                  self.ed_fix_lat, self.ed_fix_lon, self.ed_fix_alt,
                  self.btn_rtk_conn, self.btn_rtk_disc):
            r_cfg.addWidget(w)
        rl.addLayout(r_cfg)

        self.lbl_rtk_stats = QLabel("Base: NO BASE (app works normally without RTK) | RTCM: 0 B/s | Bad CRC dropped: 0")
        theme.style(self.lbl_rtk_stats, tone="muted")
        rl.addWidget(self.lbl_rtk_stats)
        root.addWidget(rtk_box)

    def refresh_serial_ports(self):
        ports = logic.list_available_serial_ports()
        self._port_meta = {p["device"]: p for p in ports}
        devs = [p["device"] for p in ports]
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
        card = self.cards[did]
        ticked = card.chk_hm30.isChecked() and card.hm30_port == port
        self.hub.connect_drone(did, port, baud)      # forgets the details of the old port
        self._send_port_meta(did, port, ticked)

    def _send_port_meta(self, did: int, port: str, hm30: bool):
        """Tell the hub what is plugged into `port` NOW. Unknown serial device: HM30 cannot be confirmed."""
        serial = port.startswith("/dev/")
        if serial:
            self._port_meta = {p["device"]: p for p in logic.list_available_serial_ports()}
        meta = self._port_meta.get(port, {})
        if serial and hm30 and not (meta.get("hwid") or meta.get("description")):
            hm30 = False
            self.lbl_scan.setText(f"DRONE {did}: {port} is not a known USB device, HM30 can NOT be confirmed.")
        self.hub.set_port_usb_meta(did, description=meta.get("description", ""), hwid=meta.get("hwid", ""),
                                   hm30_confirmed=hm30)

    def _on_hm30_toggled(self, did: int, checked: bool):
        port = self.cards[did].cmb_port.currentText().strip()
        self.cards[did].hm30_port = port if checked else None
        if port == self.hub.ports[did]:
            self._send_port_meta(did, port, bool(checked))

    def _on_disconnect_slot(self, did: int):
        self.hub.disconnect_drone(did)

    def _on_rtk_connect(self):
        if self.rtk is None:
            return
        port = self.cmb_rtk_port.currentText().strip()
        baud = int(self.cmb_rtk_baud.currentData() or 115200)
        mode = self.cmb_rtk_mode.currentText()
        self._rtk_problem, lat, lon, alt = "", 0.0, 0.0, 0.0
        if mode == "FIXED":
            try:
                lat, lon, alt = (float(e.text()) for e in (self.ed_fix_lat, self.ed_fix_lon, self.ed_fix_alt))
                good = abs(lat) <= 90.0 and abs(lon) <= 180.0 and abs(alt) < 9000.0 and (abs(lat) > 1e-4 or abs(lon) > 1e-4)
            except ValueError:
                good = False
            if not good:
                self._rtk_problem = "NOT CONNECTED: FIXED needs the exact latitude, longitude and height of the base antenna. Use SURVEY-IN if you do not know them."
                return
        self.rtk.connect(port, baud, mode, self.sp_svin_dur.value(), self.sp_svin_acc.value(), (lat, lon, alt))

    def _on_rtk_disconnect(self):
        self._rtk_problem = ""
        if self.rtk is not None:
            self.rtk.disconnect()

    def refresh_ui(self):
        for did in (1, 2):
            self.cards[did].update_status(dict(self.hub.get_conn_snapshot(did),
                                               gps_sats=" ".join((fl.gps_sats_text(self.hub.service_snapshot(did)),
                                                                  fl.gps_used_text(self.hub.service_snapshot(did)))).strip()))
        has_err, err_msg = self.hub.has_identity_error()
        self.lbl_id_err.setVisible(has_err)
        if has_err:
            self.lbl_id_err.setText(f"BLOCKED (uploads & START disabled): {err_msg}")
        if self.rtk is not None:
            rs = self.rtk.snapshot()
            st = rs["status"]
            self.lbl_rtk_badge.setText(st)
            if st == "READY":
                theme.style(self.lbl_rtk_badge, "badge", "ready")
            elif st == "CORRECTIONS LOST":
                theme.style(self.lbl_rtk_badge, "badge", "blocked")
            elif st == "SURVEYING":
                theme.style(self.lbl_rtk_badge, "badge", "check")
            else:
                theme.style(self.lbl_rtk_badge, "badge", "muted")
            sats = rs["base_sats"] if rs["base_sats"] is not None else "--"
            acc = f"{rs['base_acc_m']:.2f} m" if rs["base_acc_m"] is not None else "--"
            age = f"{rs['corr_age_s']:.1f} s" if rs["corr_age_s"] is not None else "--"
            self.lbl_rtk_stats.setText(
                f"Status: {st} | Mode: {rs['mode']} | Sats: {sats} | Acc: {acc} | "
                f"Age: {age} | Rate: {rs['bytes_per_sec']:.0f} B/s | Bad CRC dropped: {rs['bad_crc_count']}"
                + (f" | Survey: {rs['survey_s']} s" if rs["survey_s"] is not None else "")
                + (" | THE BASE REFUSED OUR SETTINGS: is it a ZED-F9P?" if rs["refused"] else "")
            )
            if self._rtk_problem:
                self.lbl_rtk_stats.setText(self._rtk_problem)
