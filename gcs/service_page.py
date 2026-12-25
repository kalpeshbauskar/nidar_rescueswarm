"""SERVICE page for NIDAR GCS (Stage 3): Sensors, Parameters & Backup, Calibration,
Arm & Tests, Logs, and Failsafe View — usable at 1366x768, single shared link."""
import os
import threading
import time

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from gcs import motor_test as mt
from gcs import theme
from gcs.motor_picture import MotorPicture
from gcs.mission_record import warning_text
from gcs import error_help
from gcs import flight_logic as fl
from gcs import service_logic as sl
from gcs import single_flight_logic as sfl


def _scrollable(widget: QWidget) -> QScrollArea:
    sc = QScrollArea()
    sc.setWidgetResizable(True)
    sc.setFrameShape(QFrame.NoFrame)
    sc.setWidget(widget)
    return sc


def _card(title: str):
    box = QFrame()
    box.setObjectName("SvcCard")
    theme.style(box, "card")
    lay = QVBoxLayout(box)
    lay.setContentsMargins(10, 8, 10, 8)
    lay.setSpacing(6)
    lbl = QLabel(title)
    theme.heading(lbl)
    lay.addWidget(lbl)
    return box, lay


class _Choice(QComboBox):
    """The mouse wheel scrolls the page and never changes an answer."""

    def wheelEvent(self, ev):
        ev.ignore()


class ServicePage(QWidget):
    """Stage 3 SERVICE page (6 sub-tabs in order, safe at 1366x768)."""

    _async_result = pyqtSignal(str, bool, str, object)
    _log_dl_progress = pyqtSignal(int)
    _motor_event = pyqtSignal(int, str, object, str)

    def __init__(self, hub, video_readers: dict = None,
                 backup_dir: str = sl.DEFAULT_BACKUP_DIR, parent=None):
        super().__init__(parent)
        self.hub = hub
        self.video_readers = video_readers or {}
        self.backup_dir = backup_dir
        self.selected_did = 1
        self._mission_locked = False
        self._session_backup_done = {1: False, 2: False}
        self._session_backup = {
            1: sl.load_latest_backup(1, self.backup_dir),
            2: sl.load_latest_backup(2, self.backup_dir),
        }
        self._backup_busy = {1: False, 2: False}
        self._change_times = {1: {}, 2: {}}
        self._prop_tick_checked = {1: False, 2: False}
        self._prop_tick_ts = {1: None, 2: None}
        self._arm_deadline = {1: None, 2: None}
        self._arm_mode = {}
        self._conn_epochs = {1: 0, 2: 0}
        self._rc_cal_active = False
        self._rc_cal_minmax = {}
        self._rc_cal_trims = {}
        self._accel_step = {1: 0, 2: 0}
        self._rc_fs_started_mono = {1: None, 2: None}
        self._test_records = {1: {}, 2: {}}
        self._log_entries = {1: [], 2: []}
        self._last_lock_state = {"connected": False, "writes_enabled": False}
        self.motor_run = None
        self._motor_rec = {1: mt.latest(1), 2: mt.latest(2)}
        self._motor_now = ("", None, "")
        self.motor_rows, self._motor_rows_for = {}, None
        self._motor_event.connect(self._on_motor_event)

        self._async_result.connect(self._on_async_result)
        self._log_dl_progress.connect(lambda pct: self.prog_log.setValue(pct))
        self._build_ui()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_ui)
        self.timer.start(250)

    def set_mission_locked(self, locked: bool):
        self._mission_locked = bool(locked)

    def _drone_name(self, did: int = None) -> str:
        d = did or self.selected_did
        return f"DRONE {d}"

    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(6)

        # ── Top Bar: Large Drone Selector + Lock/Disconnected + Always-visible DISARM & STOP ──
        top = QFrame()
        theme.style(top, "card")
        tl = QHBoxLayout(top)
        tl.setContentsMargins(10, 6, 10, 6)
        tl.setSpacing(8)

        self.btn_sel = {}
        for did in (1, 2):
            b = QPushButton(f"DRONE {did}")
            b.setCheckable(True)
            b.setChecked(did == 1)
            b.setMinimumHeight(theme.BUTTON_PX)
            b.clicked.connect(lambda _, d=did: self.select_drone(d))
            self.btn_sel[did] = b
            tl.addWidget(b)

        self.lbl_selected = QLabel("SELECTED: DRONE 1")
        theme.style(self.lbl_selected, tone="info", size="value")
        tl.addWidget(self.lbl_selected)

        self.lbl_conn_state = QLabel("DISCONNECTED")
        theme.style(self.lbl_conn_state, "badge", "muted")
        tl.addWidget(self.lbl_conn_state)
        tl.addStretch(1)

        self.btn_motor_stop = QPushButton("MOTOR STOP")
        self.btn_motor_stop.setMinimumHeight(theme.BUTTON_PX)
        theme.style(self.btn_motor_stop, "button", "blocked")
        self.btn_motor_stop.clicked.connect(self._on_motor_stop)
        tl.addWidget(self.btn_motor_stop)

        self.btn_disarm = QPushButton("DISARM DRONE 1")
        self.btn_disarm.setMinimumHeight(theme.BUTTON_PX)
        theme.style(self.btn_disarm, "button", "blocked")
        self.btn_disarm.clicked.connect(self._on_disarm_clicked)
        tl.addWidget(self.btn_disarm)
        root.addWidget(top)

        self.lbl_reply = QLabel("Ready — select a connected drone.")
        self.lbl_reply.setWordWrap(True)
        theme.style(self.lbl_reply, "badge", "muted")
        root.addWidget(self.lbl_reply)

        # ── 6 Sub-Tabs in Exact Order ──
        self.subtabs = QTabWidget()
        self.subtabs.addTab(_scrollable(self._build_sensors_tab()), "1. Sensors && Health")
        self.subtabs.addTab(_scrollable(self._build_params_tab()), "2. Parameters && Backup")
        self.subtabs.addTab(_scrollable(self._build_cal_tab()), "3. Calibration")
        self.subtabs.addTab(_scrollable(self._build_tests_tab()), "4. Arm && Tests")
        self.subtabs.addTab(_scrollable(self._build_logs_tab()), "5. Logs")
        self.subtabs.addTab(_scrollable(self._build_failsafe_tab()), "6. Failsafe View")
        root.addWidget(self.subtabs, stretch=1)
        self._update_selector_styles()

    def _update_selector_styles(self):
        for did, b in self.btn_sel.items():
            b.setChecked(did == self.selected_did)
        self.lbl_selected.setText(f"SELECTED: DRONE {self.selected_did}")
        theme.style(self.lbl_selected, None, "info", size="value")
        self.btn_disarm.setText(f"DISARM DRONE {self.selected_did}")

    def select_drone(self, did: int):
        new_did = 1 if did == 1 else 2
        if new_did != self.selected_did:
            # Item 1 & 3: Clear prop-off ticks and RC cal capture when switching drone
            self._prop_tick_checked = {1: False, 2: False}
            self._prop_tick_ts = {1: None, 2: None}
            self.chk_props_off.blockSignals(True)
            self.chk_props_off.setChecked(False)
            self.chk_props_off.blockSignals(False)
            self._rc_cal_active = False
            self._rc_cal_minmax = {}
            self._rc_cal_trims = {}
            self.btn_rc_start.setText("1. START RC CAL (MOVE STICKS)")
            self.lbl_rc_cal.setText("RC calibration: idle (cleared on drone switch)")
        self.selected_did = new_did
        self._update_selector_styles()
        self.refresh_ui()

    def _set_reply(self, txt: str, color: str = "#cbd5e1"):
        self.lbl_reply.setText(txt)
        theme.style(self.lbl_reply, "badge", color)

    # ---------------------------------------------------------- Tab 1: Sensors & Health
    def _build_sensors_tab(self) -> QWidget:
        w = QWidget()
        grid = QGridLayout(w)
        grid.setSpacing(8)

        c_pre, l_pre = _card("PRE-ARM & STATUS MESSAGES (PLAIN ENGLISH)")
        self.lbl_prearm = QLabel("No pre-arm messages yet.")
        self.lbl_prearm.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        self.lbl_prearm.setWordWrap(True)
        theme.style(self.lbl_prearm, tone="text")
        l_pre.addWidget(self.lbl_prearm)
        grid.addWidget(c_pre, 0, 0, 1, 2)

        c_hlth, l_hlth = _card("SENSORS, BATTERY & VIBRATION")
        self.lbl_sensors = QLabel("--")
        self.lbl_sensors.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        self.lbl_sensors.setWordWrap(True)
        theme.style(self.lbl_sensors, tone="text")
        l_hlth.addWidget(self.lbl_sensors)
        grid.addWidget(c_hlth, 1, 0)

        c_rc, l_rc = _card("RADIO INPUT BARS (RC CHANNELS 1–8)")
        rc_grid = QGridLayout()
        self.rc_bars = []
        self.rc_vals = []
        for i in range(8):
            kl = QLabel(f"Ch {i + 1}:")
            theme.style(kl, tone="muted")
            pb = QProgressBar()
            pb.setRange(900, 2100)
            pb.setValue(1500)
            pb.setFixedHeight(22)
            pb.setTextVisible(False)
            vl = QLabel("--")
            theme.style(vl, tone="text")
            rc_grid.addWidget(kl, i, 0)
            rc_grid.addWidget(pb, i, 1)
            rc_grid.addWidget(vl, i, 2)
            self.rc_bars.append(pb)
            self.rc_vals.append(vl)
        rc_grid.setColumnStretch(1, 1)
        l_rc.addLayout(rc_grid)
        grid.addWidget(c_rc, 1, 1)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        return w

    # ---------------------------------------------------------- Tab 2: Parameters & Backup
    def _build_params_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setSpacing(6)

        self.lbl_param_warn = QLabel("")
        self.lbl_param_warn.setVisible(False)
        self.lbl_param_warn.setWordWrap(True)
        theme.style(self.lbl_param_warn, "badge", "check")
        lay.addWidget(self.lbl_param_warn)

        bar = QHBoxLayout()
        self.btn_read_params = QPushButton("READ ALL PARAMS")
        theme.style(self.btn_read_params, "button", "info")
        self.btn_read_params.clicked.connect(self._on_read_all_params)
        bar.addWidget(self.btn_read_params)

        self.ed_param_search = QLineEdit()
        self.ed_param_search.setPlaceholderText("Search parameter (e.g. RTL_ALT, WPNAV)...")
        self.ed_param_search.textChanged.connect(self._refresh_param_tables)
        bar.addWidget(self.ed_param_search, stretch=1)

        self.btn_edit_param = QPushButton("EDIT SELECTED")
        theme.style(self.btn_edit_param, "button", "ready")
        self.btn_edit_param.clicked.connect(self._on_edit_param)
        bar.addWidget(self.btn_edit_param)

        self.btn_save_params = QPushButton("SAVE FILE")
        theme.style(self.btn_save_params, "button", "text")
        self.btn_save_params.clicked.connect(self._on_save_param_file)
        bar.addWidget(self.btn_save_params)

        self.btn_load_params = QPushButton("LOAD FILE")
        theme.style(self.btn_load_params, "button", "text")
        self.btn_load_params.clicked.connect(self._on_load_param_file)
        bar.addWidget(self.btn_load_params)
        lay.addLayout(bar)

        row = QHBoxLayout()
        # Left: All parameters
        c_all, l_all = _card("PARAMETERS (PLAIN UNITS)")
        self.tbl_params = QTableWidget(0, 3)
        self.tbl_params.setHorizontalHeaderLabels(["Name", "Raw Value", "Units (Plain)"])
        self.tbl_params.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_params.setMinimumHeight(210)
        self.tbl_params.setSelectionBehavior(QTableWidget.SelectRows)
        l_all.addWidget(self.tbl_params)
        row.addWidget(c_all, stretch=1)

        # Right: Profiles + Changes + Restore Backup
        right = QVBoxLayout()
        c_prof, l_prof = _card("PROFILES (DIFFERENCES ONLY — NEVER AUTO-WRITTEN)")
        ph = QHBoxLayout()
        self.cmb_profile = QComboBox()
        self.cmb_profile.addItems(["NIDAR MISSION (Simulator Values)", "FIRST REAL FLIGHT (Drone Backup)"])
        self.cmb_profile.currentIndexChanged.connect(self._refresh_param_tables)
        ph.addWidget(self.cmb_profile, stretch=1)
        l_prof.addLayout(ph)
        self.tbl_profile = QTableWidget(0, 3)
        self.tbl_profile.setHorizontalHeaderLabels(["Parameter", "Current", "Profile Target"])
        self.tbl_profile.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_profile.setMinimumHeight(105)
        l_prof.addWidget(self.tbl_profile)
        right.addWidget(c_prof)

        c_chg, l_chg = _card("CHANGES SINCE LAST BACKUP & RESTORE")
        ch_bar = QHBoxLayout()
        self.lbl_backup_info = QLabel("No backup yet (auto-saved before 1st write).")
        theme.style(self.lbl_backup_info, tone="muted")
        ch_bar.addWidget(self.lbl_backup_info, stretch=1)
        self.btn_backup_now = QPushButton("BACKUP NOW")
        theme.style(self.btn_backup_now, "button", "info")
        self.btn_backup_now.setToolTip("Reads every parameter again and saves them. Changes nothing on the drone.")
        self.btn_backup_now.clicked.connect(self._on_backup_now)
        ch_bar.addWidget(self.btn_backup_now)
        self.btn_restore_backup = QPushButton("RESTORE BACKUP")
        theme.style(self.btn_restore_backup, "button", "check")
        self.btn_restore_backup.clicked.connect(self._on_restore_backup)
        ch_bar.addWidget(self.btn_restore_backup)
        l_chg.addLayout(ch_bar)
        self.tbl_changes = QTableWidget(0, 4)
        self.tbl_changes.setHorizontalHeaderLabels(["Name", "Old (Backup)", "New (Now)", "Time"])
        self.tbl_changes.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_changes.setMinimumHeight(105)
        l_chg.addWidget(self.tbl_changes)
        right.addWidget(c_chg)

        row.addLayout(right, stretch=1)
        lay.addLayout(row)
        return w

    # ---------------------------------------------------------- Tab 3: Calibration
    def _build_cal_tab(self) -> QWidget:
        w = QWidget()
        grid = QGridLayout(w)
        grid.setSpacing(8)

        c_imu, l_imu = _card("SENSOR CALIBRATIONS (DISARMED ONLY)")
        b_row = QHBoxLayout()
        self.btn_cal_gyro = QPushButton("CALIBRATE GYRO")
        self.btn_cal_level = QPushButton("CALIBRATE LEVEL")
        self.btn_cal_baro = QPushButton("CALIBRATE BARO")
        self.btn_cal_gyro.clicked.connect(lambda: self._send_cal_cmd("Gyro Cal", sl.MAV_CMD_PREFLIGHT_CALIBRATION, p1=1))
        self.btn_cal_level.clicked.connect(lambda: self._send_cal_cmd("Level Cal", sl.MAV_CMD_PREFLIGHT_CALIBRATION, p5=2))
        self.btn_cal_baro.clicked.connect(lambda: self._send_cal_cmd("Baro Cal", sl.MAV_CMD_PREFLIGHT_CALIBRATION, p3=1))
        for b in (self.btn_cal_gyro, self.btn_cal_level, self.btn_cal_baro):
            theme.style(b, "button", "info")
            b_row.addWidget(b)
        l_imu.addLayout(b_row)

        acc_row = QHBoxLayout()
        self.btn_cal_accel = QPushButton("START 6-POS ACCEL")
        self.btn_cal_accel.clicked.connect(self._on_start_accel)
        self.btn_cal_accel_pos = QPushButton("NEXT ACCEL POSITION")
        self.btn_cal_accel_pos.clicked.connect(self._on_next_accel_pos)
        for b in (self.btn_cal_accel, self.btn_cal_accel_pos):
            theme.style(b, "button", "info")
            acc_row.addWidget(b)
        l_imu.addLayout(acc_row)

        mag_row = QHBoxLayout()
        self.btn_mag_start = QPushButton("START COMPASS CAL")
        self.btn_mag_acc = QPushButton("ACCEPT COMPASS")
        self.btn_mag_can = QPushButton("CANCEL COMPASS")
        self.btn_mag_start.clicked.connect(lambda: self._send_cal_cmd("Compass Start", sl.MAV_CMD_DO_START_MAG_CAL, p1=0, p2=1, p3=1))
        self.btn_mag_acc.clicked.connect(lambda: self._send_cal_cmd("Compass Accept", sl.MAV_CMD_DO_ACCEPT_MAG_CAL, p1=0))
        self.btn_mag_can.clicked.connect(lambda: self._send_cal_cmd("Compass Cancel", sl.MAV_CMD_DO_CANCEL_MAG_CAL, p1=0))
        for b in (self.btn_mag_start, self.btn_mag_acc, self.btn_mag_can):
            theme.style(b, "button", "text")
            mag_row.addWidget(b)
        l_imu.addLayout(mag_row)

        self.lbl_cal_reply = QLabel("Drone calibration reply: --")
        self.lbl_cal_reply.setWordWrap(True)
        theme.style(self.lbl_cal_reply, tone="check")
        l_imu.addWidget(self.lbl_cal_reply)

        self.btn_reboot = QPushButton("REBOOT NEEDED — REBOOT AUTOPILOT")
        self.btn_reboot.setVisible(False)
        theme.style(self.btn_reboot, "button", "check")
        self.btn_reboot.clicked.connect(lambda: self._send_cal_cmd("Reboot Autopilot", sl.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, p1=1))
        l_imu.addWidget(self.btn_reboot)
        grid.addWidget(c_imu, 0, 0)

        # Battery & Radio calibration
        c_batt, l_batt = _card("BATTERY MULTIMETER & RADIO CALIBRATION")
        bg = QGridLayout()
        self.ed_mm_v = QLineEdit(); self.ed_mm_v.setPlaceholderText("Multimeter V")
        self.ed_mm_a = QLineEdit(); self.ed_mm_a.setPlaceholderText("Multimeter A (opt)")
        self.btn_batt_suggest = QPushButton("SUGGEST && WRITE BATT CAL")
        theme.style(self.btn_batt_suggest, "button", "ready")
        self.btn_batt_suggest.clicked.connect(self._on_batt_cal)
        bg.addWidget(QLabel("Measured Voltage:"), 0, 0); bg.addWidget(self.ed_mm_v, 0, 1)
        bg.addWidget(QLabel("Measured Current:"), 1, 0); bg.addWidget(self.ed_mm_a, 1, 1)
        bg.addWidget(self.btn_batt_suggest, 2, 0, 1, 2)
        l_batt.addLayout(bg)

        rc_row = QHBoxLayout()
        self.btn_rc_start = QPushButton("1. START RC CAL (MOVE STICKS)")
        self.btn_rc_trim = QPushButton("2. CAPTURE CENTRED TRIM")
        self.btn_rc_save = QPushButton("3. SAVE RC CAL")
        self.btn_rc_start.clicked.connect(self._on_rc_cal_toggle)
        self.btn_rc_trim.clicked.connect(self._on_rc_cal_capture_trim)
        self.btn_rc_save.clicked.connect(self._on_rc_cal_save)
        for b in (self.btn_rc_start, self.btn_rc_trim, self.btn_rc_save):
            theme.style(b, "button", "info")
            rc_row.addWidget(b)
        l_batt.addLayout(rc_row)
        self.lbl_rc_cal = QLabel("RC calibration: idle")
        self.lbl_rc_cal.setWordWrap(True)
        theme.style(self.lbl_rc_cal, tone="muted")
        l_batt.addWidget(self.lbl_rc_cal)
        grid.addWidget(c_batt, 0, 1)
        return w

    # ---------------------------------------------------------- Tab 4: Arm & Tests
    def _build_tests_tab(self) -> QWidget:
        w = QWidget()
        grid = QGridLayout(w)
        grid.setSpacing(8)

        # Arm & Motor Test
        c_arm, l_all = _card("BENCH ARM & MOTOR TEST (NO TAKEOFF BUTTON)")
        side = QHBoxLayout()
        l_all.addLayout(side)
        self.motor_picture = MotorPicture()
        side.addWidget(self.motor_picture, alignment=Qt.AlignTop)
        l_arm = QVBoxLayout()
        l_arm.setSpacing(6)
        side.addLayout(l_arm, stretch=1)
        self.chk_props_off = QCheckBox("PROPELLERS ARE REMOVED (cleared on disconnect or reboot)")
        theme.style(self.chk_props_off, tone="check")
        self.chk_props_off.toggled.connect(self._on_props_toggled)
        l_arm.addWidget(self.chk_props_off)

        a_row = QHBoxLayout()
        self.btn_arm = QPushButton("ARM (BENCH ONLY, 30s AUTO-DISARM)")
        theme.style(self.btn_arm, "button", "check")
        self.btn_arm.clicked.connect(self._on_arm_clicked)
        a_row.addWidget(self.btn_arm)
        self.lbl_arm_live = QLabel("Disarmed | Outputs: --")
        theme.style(self.lbl_arm_live, tone="muted")
        a_row.addWidget(self.lbl_arm_live, stretch=1)
        l_arm.addLayout(a_row)

        m_row = QHBoxLayout()
        self.sp_motor_thr = QDoubleSpinBox(); self.sp_motor_thr.setRange(1.0, 100.0); self.sp_motor_thr.setValue(15.0); self.sp_motor_thr.setSuffix(" %")
        self.sp_motor_dur = QDoubleSpinBox(); self.sp_motor_dur.setRange(0.1, 30.0); self.sp_motor_dur.setValue(2.0); self.sp_motor_dur.setSuffix(" s")
        self.sp_motor_pause = QDoubleSpinBox(); self.sp_motor_pause.setRange(1.0, 60.0); self.sp_motor_pause.setValue(3.0); self.sp_motor_pause.setSuffix(" s")
        self.btn_test_all = QPushButton("TEST ALL MOTORS")
        theme.style(self.btn_test_all, "button", "check")
        self.btn_test_all.clicked.connect(self._on_test_all)
        self.cb_motor = _Choice()
        self.cb_motor.setMinimumWidth(230)
        self.btn_motor_test = QPushButton("TEST THIS MOTOR")
        theme.style(self.btn_motor_test, "button", "info")
        self.btn_motor_test.clicked.connect(self._on_motor_test)
        m_row.addWidget(self.btn_test_all)
        for text, widget in (("Throttle", self.sp_motor_thr), ("Time", self.sp_motor_dur), ("Pause", self.sp_motor_pause)):
            m_row.addWidget(QLabel(text))
            m_row.addWidget(widget)
        m_row.addStretch(1)
        l_arm.addLayout(m_row)
        one_row = QHBoxLayout()
        one_row.addWidget(QLabel("Only one motor"))
        one_row.addWidget(self.cb_motor)
        one_row.addWidget(self.btn_motor_test)
        one_row.addStretch(1)
        l_arm.addLayout(one_row)
        self.lbl_motor_now = QLabel()
        self.lbl_motor_now.setWordWrap(True)
        self.lbl_motor_now.setMinimumHeight(70)
        l_arm.addWidget(self.lbl_motor_now, stretch=1)
        self.lbl_motor_saved = QLabel()
        self.lbl_motor_saved.setWordWrap(True)
        theme.style(self.lbl_motor_saved, tone="muted")
        l_arm.addWidget(self.lbl_motor_saved)
        self.motor_grid = QGridLayout()
        self.motor_grid.setHorizontalSpacing(12)
        self.motor_grid.setVerticalSpacing(4)
        l_all.addLayout(self.motor_grid)
        grid.addWidget(c_arm, 0, 0, 1, 2)

        # Kit Bay & RC Failsafe (Lidar removed)
        c_kit, l_kit = _card("KIT BAY & RC FAILSAFE TESTS")
        k_row = QHBoxLayout()
        self.sp_bay = QSpinBox(); self.sp_bay.setRange(1, 5); self.sp_bay.setPrefix("Bay ")
        self.btn_bay_open = QPushButton("OPEN BAY")
        self.btn_bay_close = QPushButton("CLOSE BAY")
        self.btn_bay_open.clicked.connect(lambda: self._on_bay_test(True))
        self.btn_bay_close.clicked.connect(lambda: self._on_bay_test(False))
        for x in (self.sp_bay, self.btn_bay_open, self.btn_bay_close):
            k_row.addWidget(x)
        l_kit.addLayout(k_row)

        fs_row = QHBoxLayout()
        self.btn_rc_fs = QPushButton("CHECK RC FAILSAFE")
        self.btn_rc_fs.setToolTip("TX OFF while disarmed")
        self.btn_rc_fs.clicked.connect(self._on_rc_failsafe_check)
        self.btn_export_rec = QPushButton("SAVE RECORD")
        theme.style(self.btn_export_rec, "button", "ready")
        self.btn_export_rec.clicked.connect(self._on_export_test_record)
        fs_row.addWidget(self.btn_rc_fs); fs_row.addWidget(self.btn_export_rec)
        l_kit.addLayout(fs_row)
        grid.addWidget(c_kit, 1, 0, Qt.AlignTop)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)

        # Camera & Radio/Mode live test
        c_cam, l_cam = _card("CAMERA & RADIO / MODE TEST")
        cam_row = QHBoxLayout()
        self.lbl_cam_preview = QLabel("NO VIDEO")
        self.lbl_cam_preview.setFixedSize(320, 180)
        self.lbl_cam_preview.setAlignment(Qt.AlignCenter)
        theme.style(self.lbl_cam_preview, "badge", "muted")
        self.lbl_cam_stats = QLabel("Camera FPS: -- | Detector: --\nMode: --")
        theme.style(self.lbl_cam_stats, tone="text")
        cam_row.addWidget(self.lbl_cam_preview)
        cam_row.addWidget(self.lbl_cam_stats, stretch=1)
        l_cam.addLayout(cam_row)
        grid.addWidget(c_cam, 1, 1)
        return w

    # ---------------------------------------------------------- Tab 5: Logs (no delete!)
    def _build_logs_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        bar = QHBoxLayout()
        self.btn_list_logs = QPushButton("LIST LOGS")
        theme.style(self.btn_list_logs, "button", "info")
        self.btn_list_logs.clicked.connect(self._on_list_logs)
        self.btn_dl_log = QPushButton("DOWNLOAD SELECTED")
        theme.style(self.btn_dl_log, "button", "ready")
        self.btn_dl_log.clicked.connect(self._on_download_log)
        self.prog_log = QProgressBar(); self.prog_log.setRange(0, 100); self.prog_log.setFixedWidth(180)
        bar.addWidget(self.btn_list_logs); bar.addWidget(self.btn_dl_log); bar.addWidget(self.prog_log); bar.addStretch(1)
        lay.addLayout(bar)

        self.tbl_logs = QTableWidget(0, 3)
        self.tbl_logs.setHorizontalHeaderLabels(["Log ID", "Size (bytes)", "UTC Timestamp"])
        self.tbl_logs.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_logs.setSelectionBehavior(QTableWidget.SelectRows)
        lay.addWidget(self.tbl_logs)
        return w

    # ---------------------------------------------------------- Tab 6: Failsafe View (read-only)
    def _build_failsafe_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        c_fs, l_fs = _card("FAILSAFE CONFIGURATION (READ-ONLY)")
        self.tbl_failsafe = QTableWidget(0, 2)
        self.tbl_failsafe.setHorizontalHeaderLabels(["Condition", "Drone Action"])
        self.tbl_failsafe.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        l_fs.addWidget(self.tbl_failsafe)
        lay.addWidget(c_fs)
        return w

    # ---------------------------------------------------------- Write Guards & Async Helpers
    def _confirm_long_preview(self, title: str, header: str, body: str) -> bool:
        """Item 7: Scrollable confirmation dialog showing ALL changes (never truncated)."""
        dlg = QDialog(self)
        dlg.setWindowTitle(title)
        dlg.resize(560, 420)
        lay = QVBoxLayout(dlg)
        lbl = QLabel(header)
        lbl.setWordWrap(True)
        lay.addWidget(lbl)
        txt = QPlainTextEdit()
        txt.setReadOnly(True)
        txt.setPlainText(body)
        lay.addWidget(txt, stretch=1)
        btns = QDialogButtonBox(QDialogButtonBox.Yes | QDialogButtonBox.No)
        btns.accepted.connect(dlg.accept)
        btns.rejected.connect(dlg.reject)
        lay.addWidget(btns)
        return dlg.exec_() == QDialog.Accepted

    def _ensure_write_allowed(self, did: int = None) -> bool:
        first_check = did is None         # pages check again, with the drone, after their own question
        did = did or self.selected_did
        s1, s2 = self.hub.service_snapshot(1), self.hub.service_snapshot(2)
        lk = self._lock_state(s1, s2, did)
        if not lk["connected"]:
            QMessageBox.warning(self, "Disconnected", f"{self._drone_name(did)} is DISCONNECTED — writes blocked.")
            return False
        if lk["page_locked"]:
            QMessageBox.warning(self, "Locked", f"SERVICE page is LOCKED ({lk['lock_reason']}).")
            return False
        if first_check and self.hub.record.active():
            if QMessageBox.warning(self, f"MANUAL INTERVENTION — {self._drone_name(did)}",
                                   warning_text(did, "a SERVICE command") + "\n\nContinue?",
                                   QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                return False
        # Item 2: BACKUP FIRST requires ALL parameters (received == param_total_count, fresh)
        if not self._session_backup_done[did]:
            snap = s1 if did == 1 else s2
            params = snap["params"]
            expected_cnt = snap["param_total_count"]
            ok, path_or_err, rec = sl.save_param_backup(
                did, params, self.backup_dir, expected_count=expected_cnt
            )
            if not ok:
                self.hub.request_all_params(did)
                QMessageBox.critical(
                    self, "Backup Required",
                    f"Cannot write to {self._drone_name(did)} because full parameter backup failed:\n"
                    f"{path_or_err}\n\nRequested fresh parameters from drone — wait for all params and retry.",
                )
                return False
            self._session_backup_done[did] = True
            self._session_backup[did] = rec
            self._set_reply(f"{self._drone_name(did)}: Auto-backup saved ({rec['param_count']} params) to {os.path.basename(path_or_err)}", "#34d399")
        return True

    def _run_bg(self, tag: str, fn):
        threading.Thread(target=fn, daemon=True, name=f"Svc_{tag}").start()

    def _on_async_result(self, tag: str, ok: bool, msg: str, payload):
        # Item 4: Always route using the drone ID carried with the result, NOT selected_did NOW!
        did = payload.get("did", self.selected_did) if isinstance(payload, dict) else self.selected_did
        if tag == "backup_read":
            return self._finish_backup_now(did, ok, msg, payload)
        self._set_reply(f"[{self._drone_name(did)}] {msg}", "#34d399" if ok else "#f87171")
        if tag in ("cal", "arm", "bay"):
            self.lbl_cal_reply.setText(f"{self._drone_name(did)}: {msg}")
        if tag == "arm" and not ok:
            # Item 6: Clear 30 s auto-disarm deadline if ARM was refused
            self._arm_deadline[did] = None
        elif tag == "bay" and ok and isinstance(payload, dict) and payload.get("opened"):
            self._prompt_bay_observation(did, payload["bay"])
        elif tag == "param_write" and ok and isinstance(payload, dict):
            self._change_times[did][payload["name"]] = time.strftime("%H:%M:%S")
        elif tag == "list_logs" and ok and isinstance(payload, dict):
            entries = payload.get("entries", [])
            self._log_entries[did] = entries
            if did == self.selected_did:
                self.tbl_logs.setRowCount(len(entries))
                for r, it in enumerate(entries):
                    self.tbl_logs.setItem(r, 0, QTableWidgetItem(str(it["id"])))
                    self.tbl_logs.setItem(r, 1, QTableWidgetItem(str(it["size"])))
                    self.tbl_logs.setItem(r, 2, QTableWidgetItem(str(it["time_utc"])))
        self._refresh_param_tables()

    # ---------------------------------------------------------- Button Actions
    def _on_disarm_clicked(self):
        self._cancel_motor_run("DISARM pressed")
        did = self.selected_did
        snap = self.hub.service_snapshot(did)
        alt = snap["telemetry"].get("rel_alt_m")
        if alt is not None and alt > 1.0:
            QMessageBox.critical(
                self, f"DISARM {self._drone_name()}",
                f"{self._drone_name()} is at {alt:.1f} m (> 1 m) — force-disarm is REFUSED. Sending normal DISARM only.",
            )
            p2 = 0
        else:
            p2 = 0
        ans = QMessageBox.question(self, f"Confirm DISARM — {self._drone_name()}",
                                   f"Send DISARM to {self._drone_name()} now?")
        if ans != QMessageBox.Yes:
            return
        self._run_bg("disarm", lambda: self._do_cmd(did, "DISARM", sl.MAV_CMD_COMPONENT_ARM_DISARM, p1=0, p2=p2))

    def _do_cmd(self, did: int, label: str, cmd_id: int, tag: str = "cal", extra: dict = None, **kw):
        t0 = time.monotonic()
        ok, _res, msg = self.hub.send_command_long_ack(did, cmd_id, **kw)
        if not ok:
            msg += "\n" + self.hub.explain_failure(did, cmd_id, msg, t0, label=label)
        payload = {"did": did}
        if extra:
            payload.update(extra)
        self._async_result.emit(tag, ok, f"{label}: {msg}", payload)

    def _on_read_all_params(self):
        did = self.selected_did
        if not self.hub.drones[did].is_link_ok():
            return self._set_reply(f"{self._drone_name()}: DISCONNECTED", "#f87171")
        ok = self.hub.request_all_params(did)
        self._set_reply(f"{self._drone_name()}: Requested all parameters..." if ok else "NO LINK", "#38bdf8" if ok else "#f87171")

    def _on_edit_param(self):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        row = self.tbl_params.currentRow()
        if row < 0:
            return self._set_reply("Select a parameter row first.", "#fbbf24")
        name = self.tbl_params.item(row, 0).text()
        snap = self.hub.service_snapshot(did)
        old_v = snap["params"].get(name)
        from PyQt5.QtWidgets import QInputDialog
        val, ok = QInputDialog.getDouble(
            self, f"Edit {name} — {self._drone_name()}",
            f"{self._drone_name()} | {name}\nCurrent: {old_v:g} ({sl.format_param_human(name, old_v)})\nNew raw value:",
            float(old_v or 0.0), -1e9, 1e9, 4,
        )
        if not ok:
            return
        warn_rng = sl.check_param_range_warning(name, val)
        prompt_txt = (
            f"Write {name} on {self._drone_name()}?\n\n"
            f"Old: {old_v:g} ({sl.format_param_human(name, old_v)})\n"
            f"New: {val:g} ({sl.format_param_human(name, val)})"
        )
        if warn_rng:
            prompt_txt += f"\n\n{warn_rng}"
        ans = QMessageBox.warning(
            self, f"Confirm Write — {self._drone_name()}",
            prompt_txt,
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No if warn_rng else QMessageBox.Yes,
        )
        if ans != QMessageBox.Yes:
            return

        if not self._ensure_write_allowed(did):
            return
        def worker():
            w_ok, _rb, msg = self.hub.set_param_verified(did, name, val)
            if not w_ok:
                msg += "\n" + error_help.explain_param_failure(msg)
            self._async_result.emit("param_write", w_ok, f"{name}: {msg}", {"did": did, "name": name})

        self._run_bg("param_set", worker)

    def _on_save_param_file(self):
        did = self.selected_did
        params = self.hub.service_snapshot(did)["params"]
        if not params:
            return self._set_reply("No parameters loaded to save.", "#fbbf24")
        path, _ = QFileDialog.getSaveFileName(self, f"Save {self._drone_name()} Params", f"drone{did}.parm", "Param Files (*.parm *.param)")
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(sl.format_param_file_lines(params))
            self._set_reply(f"Saved {len(params)} params to {os.path.basename(path)}", "#34d399")

    def _on_load_param_file(self):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        path, _ = QFileDialog.getOpenFileName(self, f"Load Params to {self._drone_name()}", "", "Param Files (*.parm *.param *.params *.json);;All (*)")
        if not path:
            return
        ok, loaded, msg = sl.parse_param_file(path)
        if not ok:
            QMessageBox.critical(self, "Rejected Parameter File", msg)
            return
        cur = self.hub.service_snapshot(did)["params"]
        safe = {k: v for k, v in loaded.items() if not sl.is_protected_param(k)}
        skipped = len(loaded) - len(safe)
        diffs = sl.compare_profile(safe, cur)
        if not diffs:
            return self._set_reply(f"{self._drone_name()}: File matches current params ({skipped} protected skipped).", "#34d399")
        preview = sl.format_profile_preview(diffs)
        if not self._confirm_long_preview(
            f"Confirm Load — {self._drone_name(did)}",
            f"Write {len(diffs)} changed parameter(s) to {self._drone_name(did)}? "
            f"(Skipped {skipped} protected calibration/SYSID/SERIAL params)",
            preview,
        ):
            return
        if not self._ensure_write_allowed(did):
            return
        self._write_param_batch(did, {d["name"]: d["target"] for d in diffs}, "Load File")

    def _on_backup_now(self):
        """Read ALL parameters again and save them as today's backup. Writes nothing to the drone."""
        did = self.selected_did
        s1, s2 = self.hub.service_snapshot(1), self.hub.service_snapshot(2)
        lk = self._lock_state(s1, s2, did)
        if not lk["writes_enabled"]:
            return self._set_reply(f"{self._drone_name(did)}: NO BACKUP MADE. "
                                   f"{lk['lock_reason'] or 'The drone is DISCONNECTED'}.", "#f87171")
        if self._backup_busy[did]:
            return
        self._backup_busy[did] = True
        self.btn_backup_now.setEnabled(False)
        self._set_reply(f"{self._drone_name(did)}: Reading all parameters for the backup, please wait...", "#38bdf8")

        def worker():
            params, total, epoch, msg = None, 0, 0, ""
            try:
                params, total, epoch, msg = self.hub.read_all_params_fresh(did)
            except Exception as e:
                msg = f"Reading failed: {e}"
            self._async_result.emit("backup_read", params is not None, msg,
                                    {"did": did, "params": params, "total": total, "epoch": epoch})
        self._run_bg("backup", worker)

    def _finish_backup_now(self, did: int, ok: bool, msg: str, data: dict):
        name = self._drone_name(did)
        try:
            if not ok:
                return self._set_reply(f"{name}: NO BACKUP MADE. {msg}. Check the link, then press BACKUP NOW again.", "#f87171")
            old = sl.load_latest_backup(did, self.backup_dir) or {}
            changes = [c for c in sl.compute_param_changes(old.get("params") or {}, data["params"], self._change_times[did])
                       if not sfl.is_self_changing_param(c["name"])]
            if changes and not self._confirm_long_preview(
                f"BACKUP NOW — {name}",
                f"{len(changes)} parameter(s) on {name} differ from the last backup ({old.get('timestamp_human')}).\n"
                "Save only if you know why each one changed. RESTORE BACKUP will then return to these NEW values. "
                "The older backup file is kept.",
                sl.format_changes_preview(changes),
            ):
                return self._set_reply(f"{name}: NO BACKUP MADE. You did not accept the changed values.", "#fbbf24")
            if self.hub.service_snapshot(did).get("conn_epoch", 0) != data["epoch"]:
                return self._set_reply(f"{name}: NO BACKUP MADE. The connection restarted. Press BACKUP NOW again.", "#f87171")
            ok, path_or_err, rec = sl.save_param_backup(did, data["params"], self.backup_dir, expected_count=data["total"])
            if not ok:
                return self._set_reply(f"{name}: NO BACKUP MADE. {path_or_err}", "#f87171")
            self._session_backup[did], self._session_backup_done[did] = rec, True
            self._set_reply(f"{name}: BACKUP SAVED, {rec['param_count']} parameters, {rec['timestamp_human']} "
                            f"({os.path.basename(path_or_err)})", "#34d399")
        finally:
            self._backup_busy[did] = False
            self._refresh_param_tables()

    def _on_restore_backup(self):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        bk = self._session_backup.get(did)
        if not bk:
            return QMessageBox.warning(self, "No Backup", f"No backup found for {self._drone_name(did)}.")
        cur = self.hub.service_snapshot(did)["params"]
        changes = sl.compute_param_changes(bk["params"], cur, self._change_times[did])
        if not changes:
            return self._set_reply(f"{self._drone_name(did)}: Already matches backup ({bk['timestamp_human']}).", "#34d399")
        preview = sl.format_changes_preview(changes)
        if not self._confirm_long_preview(
            f"Preview Restore Backup — {self._drone_name(did)}",
            f"Restore ALL {len(changes)} parameter(s) on {self._drone_name(did)} from backup ({bk['timestamp_human']})?",
            preview,
        ):
            return
        if not self._ensure_write_allowed(did):
            return
        self._write_param_batch(did, {c["name"]: c["old"] for c in changes}, "Restore Backup")

    def _write_param_batch(self, did: int, updates: dict, label: str):
        def worker():
            ok_cnt, fails = 0, []
            for k, v in updates.items():
                w_ok, _rb, msg = self.hub.set_param_verified(did, k, v)
                if w_ok:
                    ok_cnt += 1
                    self._change_times[did][k] = time.strftime("%H:%M:%S")
                else:
                    fails.append(f"{k} ({msg})")
            if fails:
                self._async_result.emit("batch", False, f"{label}: {ok_cnt} OK, FAILED: {', '.join(fails)}\n"
                                        "MISMATCH = the drone kept another value. NO REPLY = not confirmed: read the "
                                        "parameters again.", {"did": did})
            else:
                self._async_result.emit("batch", True, f"{label}: {ok_cnt}/{len(updates)} verified OK", {"did": did})

        self._run_bg("batch", worker)

    def _send_cal_cmd(self, label: str, cmd_id: int, **kw):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        ans = QMessageBox.question(self, f"Confirm {label} — {self._drone_name(did)}",
                                   f"Run {label} on {self._drone_name(did)} (must be disarmed)?")
        if ans != QMessageBox.Yes or not self._ensure_write_allowed(did):
            return
        self._run_bg("cal", lambda: self._do_cmd(did, label, cmd_id, **kw))

    def _on_start_accel(self):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        self._accel_step[did] = 0
        self._run_bg("cal", lambda: self._do_cmd(did, "6-Pos Accel Start", sl.MAV_CMD_PREFLIGHT_CALIBRATION, p5=1))

    def _on_next_accel_pos(self):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        self._accel_step[did] = (self._accel_step[did] % 6) + 1
        pos = self._accel_step[did]
        self._run_bg("cal", lambda: self._do_cmd(did, f"Accel Pos {pos}/6", sl.MAV_CMD_ACCELCAL_VEHICLE_POS, p1=pos))

    def _on_batt_cal(self):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        snap = self.hub.service_snapshot(did)
        try:
            mv = float(self.ed_mm_v.text().strip())
        except ValueError:
            return self._set_reply("Enter measured multimeter voltage.", "#fbbf24")
        ma = None
        if self.ed_mm_a.text().strip():
            try:
                ma = float(self.ed_mm_a.text().strip())
            except ValueError:
                return self._set_reply("Invalid multimeter current.", "#fbbf24")
        sug = sl.suggest_battery_cal(
            mv, snap["telemetry"].get("battery_v"), snap["params"].get("BATT_VOLT_MULT", 10.1),
            ma, snap["telemetry"].get("battery_a"), snap["params"].get("BATT_AMP_PERVLT", 17.0),
        )
        if not sug:
            return self._set_reply("Need live drone battery reading (> 0.5 V) to suggest cal.", "#f87171")
        preview = "\n".join(f"  {k}: {snap['params'].get(k, '--')} -> {v}" for k, v in sug.items())
        ans = QMessageBox.question(self, f"Confirm Battery Cal — {self._drone_name(did)}",
                                   f"Write suggested battery calibration to {self._drone_name(did)}?\n\n{preview}")
        if ans == QMessageBox.Yes and self._ensure_write_allowed(did):
            self._write_param_batch(did, sug, "Battery Cal")

    def _on_rc_cal_toggle(self):
        if not self._rc_cal_active:
            self._rc_cal_active = True
            self._rc_cal_minmax = {}
            self._rc_cal_trims = {}
            self.btn_rc_start.setText("1. STOP RC MOVE CAPTURE")
            self.lbl_rc_cal.setText("Step 1: move all sticks & switches to full extremes...")
        else:
            self._rc_cal_active = False
            self.btn_rc_start.setText("1. START RC CAL (MOVE STICKS)")

    def _on_rc_cal_capture_trim(self):
        did = self.selected_did
        rc = self.hub.service_snapshot(did)["rc_channels"]
        if not rc:
            return self._set_reply(f"{self._drone_name(did)}: No RC channels received.", "#f87171")
        self._rc_cal_active = False
        self.btn_rc_start.setText("1. START RC CAL (MOVE STICKS)")
        self._rc_cal_trims = {i + 1: rc[i] for i in range(min(8, len(rc))) if 800 <= rc[i] <= 2200}
        self.lbl_rc_cal.setText(
            "Step 2 TRIM captured: " + ", ".join(f"CH{k}={v}" for k, v in sorted(self._rc_cal_trims.items()))
        )

    def _on_rc_cal_save(self):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        ok, updates, msg = sl.validate_rc_calibration(self._rc_cal_minmax, self._rc_cal_trims)
        if not ok:
            return QMessageBox.warning(self, f"RC Calibration Refused — {self._drone_name(did)}", msg)
        ans = QMessageBox.question(self, f"Save RC Cal — {self._drone_name(did)}",
                                   f"Save {len(updates)} RC min/max/trim values to {self._drone_name(did)}?")
        if ans == QMessageBox.Yes and self._ensure_write_allowed(did):
            self._rc_cal_active = False
            self.btn_rc_start.setText("1. START RC CAL (MOVE STICKS)")
            self._write_param_batch(did, updates, "RC Cal")

    def _on_props_toggled(self, checked: bool):
        did = self.selected_did
        self._prop_tick_checked[did] = bool(checked)
        self._prop_tick_ts[did] = time.monotonic() if checked else None

    def _on_arm_clicked(self):
        did = self.selected_did
        peer = 2 if did == 1 else 1
        ok, msg = sl.check_arm_allowed(
            did, self.hub.service_snapshot(did), self.hub.service_snapshot(peer),
            self._prop_tick_checked[did], prop_tick_ts=self._prop_tick_ts[did],
            mission_locked=self._mission_locked,
        )
        if not ok:
            QMessageBox.warning(self, f"ARM Refused — {self._drone_name(did)}", msg)
            return
        ans = QMessageBox.warning(
            self, f"Confirm Bench ARM — {self._drone_name(did)}",
            f"PROPELLERS ARE REMOVED.\nSend bench ARM to {self._drone_name(did)}?\n"
            f"(Will auto-disarm after 30 s. No takeoff.)",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if ans != QMessageBox.Yes:
            return
        # Item 1 & 8: Re-read tick & safety checks AFTER confirmation box closes
        ok2, msg2 = sl.check_arm_allowed(
            did, self.hub.service_snapshot(did), self.hub.service_snapshot(peer),
            self._prop_tick_checked[did], prop_tick_ts=self._prop_tick_ts[did],
            mission_locked=self._mission_locked,
        )
        if not ok2:
            QMessageBox.warning(self, f"ARM Refused — {self._drone_name(did)}", msg2)
            return
        self.hub.arm_origin[did] = "service"
        self._arm_deadline[did] = time.monotonic() + sl.AUTO_DISARM_TIMEOUT_S
        self._arm_mode[did] = self.hub.drones[did].mode     # another mode later = a pilot took over

        def worker():
            t0 = time.monotonic()
            a_ok, _r, a_msg = self.hub.send_command_long_ack(did, sl.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=0)
            self._test_records[did]["arm_disarm"] = "PASS" if a_ok else f"FAIL ({a_msg})"
            if not a_ok:
                a_msg += "\n" + self.hub.explain_failure(did, sl.MAV_CMD_COMPONENT_ARM_DISARM, a_msg, t0, label="ARM")
            self._async_result.emit("arm", a_ok, f"ARM: {a_msg}", {"did": did})

        self._run_bg("arm", worker)

    # ---- motor test
    def _lock_state(self, s1: dict, s2: dict, did: int) -> dict:
        lk = sl.compute_service_lock_state(s1, s2, self._mission_locked, did)
        if self.motor_run and self.motor_run.alive():       # also locked in the pauses, when the drone is disarmed
            lk.update(page_locked=True, writes_enabled=False, lock_reason="MOTOR TEST running")
        return lk

    def _motor_frame(self, did: int = None):
        return mt.frame_from_params(self.hub.service_snapshot(did or self.selected_did)["params"])

    def _motor_problem(self, did: int, turning: bool = False) -> str:
        """'' or why no motor may turn. turning: our own motor turns, so the drone reports ARMED."""
        own, peer = (self.hub.drones[d].snapshot() for d in ((1, 2) if did == 1 else (2, 1)))
        ok, msg = sl.check_motor_test_allowed(
            {"telemetry": dict(own, armed=own["armed"] and not turning)}, self._prop_tick_checked[did],
            self._prop_tick_ts[did], self.sp_motor_thr.value(), self.sp_motor_dur.value(),
            peer_snap={"telemetry": peer}, mission_locked=self._mission_locked)
        return "" if ok else msg

    def _on_test_all(self):
        frame = self._motor_frame()
        if not frame.motors:
            return QMessageBox.warning(self, f"Motor Test Refused — {self._drone_name()}",
                                       f"{frame.text}: the number of motors is not known.\n"
                                       "Press BACKUP NOW in 2. Parameters & Backup to read all settings, then try again.")
        self._start_motor_test(frame, frame.motors, new_record=True)

    def _on_motor_test(self):
        m = self.cb_motor.currentData()
        if m is not None:
            self._start_motor_test(self._motor_frame(), [m])

    def _start_motor_test(self, frame, motors: list, new_record: bool = False):
        did = self.selected_did
        title = f"Motor Test — {self._drone_name(did)}"

        def why_not():
            busy = "A motor test" if self.motor_run and self.motor_run.alive() else self.hub.active_run(did)
            return f"{busy} is still running." if busy else self._motor_problem(did)
        why = why_not()
        if why:
            return QMessageBox.warning(self, f"Motor Test Refused — {self._drone_name(did)}", why)
        s = {"throttle_pct": self.sp_motor_thr.value(), "seconds": self.sp_motor_dur.value(),
             "pause_s": self.sp_motor_pause.value()}
        what = f"all {len(motors)} motors, one at a time" if new_record else motors[0].name
        warn = sl.check_motor_test_warning(s["throttle_pct"], s["seconds"])
        ans = QMessageBox.warning(
            self, title, f"PROPELLERS OFF? Drone held down? Everyone clear?\n\nTest {what} on {self._drone_name(did)}: "
            f"{s['throttle_pct']:.0f}% for {s['seconds']:.1f} s"
            + (f", {s['pause_s']:.0f} s pause between motors.\nMOTOR STOP ends the whole test." if new_record else ".")
            + (f"\n\nWARNING:\n{warn}" if warn else ""),
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ans != QMessageBox.Yes:
            return
        why = why_not()                 # the box can stay open for minutes
        if why:
            return QMessageBox.warning(self, f"Motor Test Refused — {self._drone_name(did)}", why)
        rec = self._motor_rec[did]
        if new_record or rec is None or rec["settings"]["frame"] != frame.text or rec["date"][:10] != time.strftime("%Y-%m-%d"):
            rec = mt.new_record(did, frame, frame.motors or motors, s, before=rec)
        for m in motors:
            if not any(r["order"] == m.order for r in rec["motors"]):
                rec["motors"] += mt.new_record(did, frame, [m], s)["motors"]
        rec["motors"].sort(key=lambda r: r["order"])
        self._motor_rec[did] = rec
        self._motor_now = ("waiting", motors[0], "0")
        self.motor_run = mt.MotorTestRun(
            self.hub, did, rec, motors, s, lambda turning: self._motor_problem(did, turning),
            lambda kind, m, txt: self._motor_event.emit(did, kind, m, txt))
        self.motor_run.start()
        self.refresh_ui()

    def _on_motor_event(self, did: int, kind: str, motor, txt: str):
        self._motor_now = (kind, motor, txt)
        if kind == "ended":
            self._set_reply(f"[{self._drone_name(did)}] Motor test {txt}", "ready" if txt == "FINISHED" else "blocked")
        self._refresh_motor_test()

    def _refresh_motor_test(self):
        did = self.selected_did
        frame, rec = self._motor_frame(did), self._motor_rec[did]
        busy = bool(self.motor_run and self.motor_run.alive())
        choices = frame.motors or [mt.Motor(i) for i in range(1, mt.MAX_MOTORS + 1)]
        if [m.name for m in choices] != [self.cb_motor.itemText(i) for i in range(self.cb_motor.count())]:
            self.cb_motor.clear()
            for m in choices:
                self.cb_motor.addItem(m.name, m)
        kind, m, txt = self._motor_now if self.motor_run and self.motor_run.did == did else ("", None, "")
        running = m.order if kind == "running" else None
        if kind == "running":
            shown, tone = f"RUNNING: {m.name}" + (f"\nshould turn {m.turn} seen from above" if m.turn else ""), "check"
        elif kind == "waiting":
            shown, tone = f"NEXT: {m.name}\nin {txt} s", "info"
        elif kind == "ended":
            shown = "TEST FINISHED\nAnswer the questions for each motor below." if txt == "FINISHED" else txt
            tone = "ready" if txt == "FINISHED" else "blocked"
        elif kind == "done":
            shown, tone = f"{m.name} stopped", "info"
        else:
            n = len(frame.motors)
            shown, tone = f"{frame.text}" + (f": {n} motors" if n else ""), "text" if frame.known else "check"
        self.lbl_motor_now.setText(shown)
        theme.style(self.lbl_motor_now, None, tone, size="big" if len(shown) < 90 else "value")
        rows = rec["motors"] if rec else []
        self.motor_picture.show_motors(frame.motors, running, {r["order"]: r["verdict"] for r in rows})

        if [(r["order"], r["name"]) for r in rows] != self._motor_rows_for:
            self._build_motor_rows(rows)
        hint = mt.hints(rows)
        for r in rows:
            w = self.motor_rows[r["order"]]
            w["verdict"].setText(r["verdict"])
            theme.style(w["verdict"], None, {mt.OK: "ready", mt.NOT_OK: "blocked"}.get(r["verdict"], "check"))
            for k in ("amps", "vibration"):
                w[k].setText("--" if r[k] is None else f"{r[k]:.1f}")
            w["hint"].setText("; ".join(x for x in (r["fault"], f"CHECK (hint, not proof): {hint[r['order']]}"
                                                    if r["order"] in hint else "") if x))
            theme.style(w["hint"], tone="blocked" if r["fault"] else "check")
            w["hint"].setVisible(bool(w["hint"].text()))
            for k, cb in w["ask"].items():
                want = {None: "?", True: "YES", False: "NO"}[r.get(k)]
                cb.setEnabled(bool(r["ran"]) and r.get(k, 0) != 0 or bool(r["ran"]) and r["order"] != running)
                if cb.currentText() != want:
                    cb.blockSignals(True)
                    cb.setCurrentText(want)
                    cb.blockSignals(False)
            w["repeat"].setEnabled(not busy and self._last_lock_state["writes_enabled"])
        self.lbl_motor_saved.setText(
            f"{self._drone_name(did)}, {rec['settings']['frame']}, {rec['date']}. Current is above idle, in A. Vibration in m/s\u00b2."
            if rec else "No motor test saved for this drone.")

    def _build_motor_rows(self, rows: list):
        while self.motor_grid.count():
            w = self.motor_grid.takeAt(0).widget()
            if w:
                w.setParent(None)
                w.deleteLater()
        self.motor_rows, self._motor_rows_for = {}, [(r["order"], r["name"]) for r in rows]
        if not rows:
            return
        for c, t in enumerate(["MOTOR", "RESULT", "CURRENT", "VIBRATION"] + [q[1] for q in mt.QUESTIONS] + [""]):
            lbl = QLabel(t)
            lbl.setWordWrap(True)
            theme.style(lbl, tone="muted")
            self.motor_grid.addWidget(lbl, 0, c)
        for i, r in enumerate(rows):
            o = r["order"]
            w = {"name": QLabel(r["name"] + (f", should turn {r['turn']}" if r["turn"] else "")), "hint": QLabel(), "ask": {}, "repeat": QPushButton("REPEAT")}
            w["hint"].setWordWrap(True)
            for k in ("verdict", "amps", "vibration"):
                w[k] = QLabel()
            for c, k in enumerate(("name", "verdict", "amps", "vibration")):
                self.motor_grid.addWidget(w[k], 1 + 2 * i, c)
            for c, (k, *_rest) in enumerate(mt.QUESTIONS):
                cb = w["ask"][k] = _Choice()
                cb.addItems(["?", "YES", "NO"])
                cb.currentTextChanged.connect(lambda t, o=o, k=k: self._on_motor_answer(o, k, t))
                self.motor_grid.addWidget(cb, 1 + 2 * i, 4 + c)
            theme.style(w["repeat"], "button", "info")
            w["repeat"].clicked.connect(lambda _, o=o: self._on_motor_repeat(o))
            self.motor_grid.addWidget(w["repeat"], 1 + 2 * i, 8)
            self.motor_grid.addWidget(w["hint"], 2 + 2 * i, 0, 1, 9)
            self.motor_rows[o] = w
        self.motor_grid.setColumnStretch(0, 1)

    def _on_motor_answer(self, order: int, key: str, text: str):
        rec = self._motor_rec[self.selected_did]
        row = next(r for r in rec["motors"] if r["order"] == order)
        mt.answer(row, key, {"YES": True, "NO": False}.get(text))
        mt.save(rec)
        self.hub.logger.log_command("MOTOR_TEST_ANSWER", self.selected_did, row["verdict"], f"{row['name']}: {key} = {text}")
        self._refresh_motor_test()

    def _on_motor_repeat(self, order: int):
        frame = self._motor_frame()
        m = next((m for m in frame.motors if m.order == order), None) or mt.Motor(order)
        self._start_motor_test(frame, [m])

    def _cancel_motor_run(self, why: str):
        """Send the stop at once, before anything that can wait."""
        r = self.motor_run
        if r is not None and r.alive():
            r.stop(why)
            self.hub.send_command_long(r.did, mt.CMD_MOTOR_TEST, p1=1)

    def shutdown(self):
        self.timer.stop()
        self._cancel_motor_run("GCS closed")
        if self.motor_run is not None:
            self.motor_run.th.join(2.0)

    def _on_motor_stop(self):
        self._cancel_motor_run("MOTOR STOP pressed")
        for did in (1, 2):
            if self.hub.drones[did].is_link_ok():
                self._run_bg(f"mstop{did}", lambda d=did: self._do_cmd(d, "MOTOR STOP", sl.MAV_CMD_DO_MOTOR_TEST, p1=1, p2=0, p3=0, p4=0, p5=0))

    def _on_bay_test(self, open_door: bool):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        bay = self.sp_bay.value()
        if open_door:
            ans = QMessageBox.warning(
                self, f"Safety Check — {self._drone_name(did)}",
                f"Is it safe for a kit to drop on {self._drone_name(did)} (Bay {bay})?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
            )
            if ans != QMessageBox.Yes or not self._ensure_write_allowed(did):
                return
        servo_num = 8 + bay
        pwm = 2000 if open_door else 1000
        self._run_bg("bay", lambda: self._do_cmd(
            did, f"Bay {bay} {'OPEN' if open_door else 'CLOSE'}",
            sl.MAV_CMD_DO_SET_SERVO, tag="bay", extra={"bay": bay, "opened": open_door},
            p1=servo_num, p2=pwm,
        ))

    def _prompt_bay_observation(self, did: int, expected_bay: int):
        moved, ok = QInputDialog.getInt(
            self, f"Kit Bay Observation — {self._drone_name(did)}",
            f"Which bay actually moved? (expected Bay {expected_bay})", expected_bay, 1, 5,
        )
        if not ok:
            self._test_records[did]["kit_bays"] = "NOT DONE"
            return
        passed, verdict = sl.confirm_kit_bay_observation(expected_bay, moved)
        self._test_records[did]["kit_bays"] = verdict
        self._set_reply(f"[{self._drone_name(did)}] Kit bay: {verdict}", "#34d399" if passed else "#f87171")

    def _on_rc_failsafe_check(self):
        did = self.selected_did
        snap = self.hub.service_snapshot(did)
        if snap["telemetry"].get("armed"):
            return QMessageBox.warning(self, "Disarm First", "Drone MUST be disarmed for RC failsafe check.")
        if self._rc_fs_started_mono[did] is None:
            self._rc_fs_started_mono[did] = time.monotonic()
            QMessageBox.information(
                self, f"RC Failsafe Started — {self._drone_name(did)}",
                f"1. Confirm {self._drone_name(did)} is DISARMED.\n"
                f"2. Switch OFF the RC transmitter now.\n"
                f"3. Click 'CHECK RC FAILSAFE' again after turning TX off.",
            )
            return
        passed, verdict = sl.evaluate_rc_failsafe(
            snap["telemetry"].get("armed"), self._rc_fs_started_mono[did],
            snap["statustexts_mono"], snap["rc_channels"], snap["telemetry"].get("mode"),
        )
        self._test_records[did]["rc_failsafe"] = "PASS" if passed else verdict
        QMessageBox.information(self, f"RC Failsafe Result — {self._drone_name(did)}", verdict)

    def _on_export_test_record(self):
        did = self.selected_did
        txt = sl.format_test_record(did, dict(self._test_records[did], motor_test=mt.check_row(did)[1]))
        path, _ = QFileDialog.getSaveFileName(self, f"Save Test Record — {self._drone_name(did)}",
                                              f"drone{did}_service_record.txt", "Text (*.txt)")
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(txt)
            self._set_reply(f"Saved test record to {os.path.basename(path)}", "#34d399")

    def _on_list_logs(self):
        did = self.selected_did
        if not self.hub.drones[did].is_link_ok():
            return self._set_reply(f"{self._drone_name(did)}: DISCONNECTED", "#f87171")
        self._run_bg("logs", lambda: self._do_list_logs(did))

    def _do_list_logs(self, did: int):
        ok, entries, msg = self.hub.request_log_list(did)
        self._async_result.emit("list_logs", ok, f"Logs: {msg}", {"did": did, "entries": entries})

    def _on_download_log(self):
        did = self.selected_did
        row = self.tbl_logs.currentRow()
        if row < 0 or row >= len(self._log_entries[did]):
            return self._set_reply("Select a log entry first.", "#fbbf24")
        entry = self._log_entries[did][row]
        path, _ = QFileDialog.getSaveFileName(self, f"Download Log #{entry['id']}", f"drone{did}_log{entry['id']}.bin", "Bin (*.bin)")
        if not path:
            return
        self.prog_log.setValue(0)
        self._run_bg("dl_log", lambda: self._do_dl_log(did, entry["id"], entry["size"], path))

    def _do_dl_log(self, did: int, lid: int, sz: int, path: str):
        ok, msg = self.hub.download_log_file(did, lid, sz, path, progress_cb=lambda p: self._log_dl_progress.emit(p))
        self._async_result.emit("dl_log", ok, msg, {"did": did})

    # ---------------------------------------------------------- Periodic UI Refresh
    def _refresh_param_tables(self):
        did = self.selected_did
        snap = self.hub.service_snapshot(did)
        params = snap["params"]
        flt = self.ed_param_search.text().strip().upper()

        # Safety warnings (Addition 5)
        warns = sl.check_param_safety_warnings(params)
        self.lbl_param_warn.setVisible(bool(warns))
        if warns:
            self.lbl_param_warn.setText("SAFETY WARNINGS:\n• " + "\n• ".join(warns))

        names = [n for n in sorted(params) if (not flt or flt in n.upper())]
        self.tbl_params.setRowCount(len(names))
        for r, n in enumerate(names):
            v = params[n]
            self.tbl_params.setItem(r, 0, QTableWidgetItem(n))
            self.tbl_params.setItem(r, 1, QTableWidgetItem(f"{v:g}"))
            self.tbl_params.setItem(r, 2, QTableWidgetItem(sl.format_param_human(n, v)))

        # Profile comparison (Addition 3: differences only)
        if self.cmb_profile.currentIndex() == 0:
            prof = sl.NIDAR_MISSION_PROFILE.get(did, {})
        else:
            bk = self._session_backup.get(did)
            prof = bk["params"] if bk else {}
        diffs = sl.compare_profile(prof, params)
        self.tbl_profile.setRowCount(len(diffs))
        for r, d in enumerate(diffs):
            self.tbl_profile.setItem(r, 0, QTableWidgetItem(d["name"]))
            self.tbl_profile.setItem(r, 1, QTableWidgetItem(d["current_fmt"]))
            self.tbl_profile.setItem(r, 2, QTableWidgetItem(d["target_fmt"]))

        # Changes since last backup (Addition 2)
        bk = self._session_backup.get(did)
        if bk:
            self.lbl_backup_info.setText(f"Backup D{did}: {bk['timestamp_human']} ({bk['param_count']} params)")
            chgs = sl.compute_param_changes(bk["params"], params, self._change_times[did])
        else:
            self.lbl_backup_info.setText(f"No backup for D{did} yet (auto-saved before 1st write).")
            chgs = []
        self.tbl_changes.setRowCount(len(chgs))
        for r, c in enumerate(chgs):
            self.tbl_changes.setItem(r, 0, QTableWidgetItem(c["name"]))
            self.tbl_changes.setItem(r, 1, QTableWidgetItem(c["old_fmt"]))
            self.tbl_changes.setItem(r, 2, QTableWidgetItem(c["new_fmt"]))
            self.tbl_changes.setItem(r, 3, QTableWidgetItem(c["time"]))

        # Failsafe tab
        fs_rows = sl.build_failsafe_summary(params)
        self.tbl_failsafe.setRowCount(len(fs_rows))
        for r, (cond, act) in enumerate(fs_rows):
            self.tbl_failsafe.setItem(r, 0, QTableWidgetItem(cond))
            self.tbl_failsafe.setItem(r, 1, QTableWidgetItem(act))

    def refresh_ui(self):
        did = self.selected_did
        s1, s2 = self.hub.service_snapshot(1), self.hub.service_snapshot(2)
        snap = s1 if did == 1 else s2
        lk = self._lock_state(s1, s2, did)
        self._last_lock_state = lk

        # Detect disconnect / reconnect via conn_epoch -> clear prop ticks, RC cal, accel & backup flag
        for d_chk in (1, 2):
            ds = s1 if d_chk == 1 else s2
            ep = ds.get("conn_epoch", 0)
            if ep != self._conn_epochs[d_chk] or (not ds["telemetry"].get("link_ok") and self._prop_tick_checked[d_chk]):
                self._conn_epochs[d_chk] = ep
                self._prop_tick_checked[d_chk] = False
                self._prop_tick_ts[d_chk] = None
                self._accel_step[d_chk] = 0
                self._session_backup_done[d_chk] = False
                if d_chk == did:
                    self.chk_props_off.blockSignals(True)
                    self.chk_props_off.setChecked(False)
                    self.chk_props_off.blockSignals(False)
                    self._rc_cal_active = False
                    self._rc_cal_minmax = {}
                    self._rc_cal_trims = {}

        # Auto-disarm after 30 s bench arm (Item 6: NEVER above 0.5 m or in flight, NEVER on Single Flight/Pilot!)
        for d_chk in (1, 2):
            tel_chk = (s1 if d_chk == 1 else s2)["telemetry"]
            origin_chk = getattr(self.hub, "arm_origin", {}).get(d_chk) or "service"
            if not tel_chk.get("armed") or origin_chk in ("single_flight", "fly", "pilot"):
                self._arm_deadline[d_chk] = None
                continue
            dl = self._arm_deadline.get(d_chk)
            if dl is not None and time.monotonic() >= dl:
                self._arm_deadline[d_chk] = None
                if self.hub.air_state(d_chk) != "GROUND" or tel_chk.get("mode") != self._arm_mode.get(d_chk):
                    self._set_reply(f"{self._drone_name(d_chk)}: STILL ARMED. Not disarmed automatically "
                                    "(mode changed or not surely on the ground). Press DISARM.", "#f87171")
                elif sl.should_auto_disarm(
                    bool(tel_chk.get("armed")), tel_chk.get("rel_alt_m"),
                    tel_chk.get("mode"), bool(tel_chk.get("had_flight")),
                    arm_origin=origin_chk,
                ):
                    self._run_bg(f"autodis{d_chk}", lambda x=d_chk: self._do_cmd(x, "Auto-Disarm 30s", sl.MAV_CMD_COMPONENT_ARM_DISARM, p1=0))

        if not lk["connected"]:
            self.lbl_conn_state.setText("DISCONNECTED (old values greyed)")
            theme.style(self.lbl_conn_state, "badge", "muted")
        elif lk["page_locked"]:
            self.lbl_conn_state.setText(f"LOCKED ({lk['lock_reason']})")
            theme.style(self.lbl_conn_state, "badge", "blocked")
        else:
            self.lbl_conn_state.setText("CONNECTED (READY)")
            theme.style(self.lbl_conn_state, "badge", "ready")

        # Addition 7: DISARM always available when connected; writes locked when disconnected or armed/mission
        self.btn_disarm.setEnabled(lk["disarm_enabled"])
        self.btn_motor_stop.setEnabled(lk["connected"])
        for w in (
            self.btn_edit_param, self.btn_load_params, self.btn_restore_backup,
            self.btn_cal_gyro, self.btn_cal_level, self.btn_cal_baro,
            self.btn_cal_accel, self.btn_cal_accel_pos,
            self.btn_mag_start, self.btn_mag_acc, self.btn_mag_can,
            self.btn_batt_suggest, self.btn_rc_trim, self.btn_rc_save,
            self.btn_arm, self.btn_motor_test, self.btn_test_all, self.btn_bay_open, self.btn_bay_close,
        ):
            w.setEnabled(lk["writes_enabled"])
        self._refresh_motor_test()
        self.btn_backup_now.setEnabled(lk["writes_enabled"] and not self._backup_busy[did])

        # Grey out sensor text when disconnected (Addition 6)
        txt_col = "text" if lk["connected"] else "muted"
        theme.style(self.lbl_sensors, None, txt_col)
        theme.style(self.lbl_prearm, None, txt_col)

        tel = snap["telemetry"]
        pre = list(snap["prearm_messages"])
        self.lbl_prearm.setText("\n".join(pre[-6:]) if pre else "No pre-arm blocks reported.")

        hlth = sl.decode_sensor_health(snap["sensors_present"], snap["sensors_enabled"], snap["sensors_health"])
        hlth_s = ", ".join(f"{n}:{st}" for n, st in hlth)
        vib = snap["vibration"]
        vib_s = f"X={vib[0]:.1f} Y={vib[1]:.1f} Z={vib[2]:.1f} (clip {vib[3]}/{vib[4]}/{vib[5]})" if vib else "--"
        batt_s = f"{tel.get('battery_v') or 0:.2f} V, {tel.get('battery_a') or 0:.1f} A, {tel.get('battery_pct') or '--'}%"
        fw_s = snap["conn"].get("firmware_version") or "--"
        self.lbl_sensors.setText(
            f"Firmware:    {fw_s}\n"
            f"GPS / Sats:  {tel.get('gps_fix') or '--'} ({tel.get('satellites') or '--'} sats)\n"
            f"Each GPS:    {fl.gps_full_text(snap) or '--'}\n"
            f"Battery:     {batt_s}\n"
            f"Vibration:   {vib_s}\n"
            f"Sensors:     {hlth_s}"
        )

        # RC channels & live RC calibration min/max
        rc = snap["rc_channels"]
        for i in range(8):
            val = rc[i] if i < len(rc) else 0
            if val and 800 <= val <= 2200:
                self.rc_bars[i].setValue(val)
                self.rc_vals[i].setText(str(val))
                if self._rc_cal_active:
                    lo, hi = self._rc_cal_minmax.get(i + 1, (val, val))
                    self._rc_cal_minmax[i + 1] = (min(lo, val), max(hi, val))
            else:
                self.rc_vals[i].setText("--")
        if self._rc_cal_active and self._rc_cal_minmax:
            self.lbl_rc_cal.setText("Captured: " + ", ".join(f"CH{k}:{v[0]}-{v[1]}" for k, v in sorted(self._rc_cal_minmax.items())))

        self.btn_reboot.setVisible(bool(snap["reboot_needed"]))
        servos = snap["servo_outputs"]
        self.lbl_arm_live.setText(
            f"{'ARMED' if tel.get('armed') else 'DISARMED'} | Mode: {tel.get('mode') or '--'} | "
            f"Out: {servos[:4] if servos else '--'}"
        )

        # Camera Test live preview
        vr = self.video_readers.get(did)
        fps = tel.get("cam_fps")
        det_age = tel.get("detector_age_s")
        self.lbl_cam_stats.setText(
            f"Camera FPS: {f'{fps:.1f}' if fps is not None else '--'} | "
            f"Detector: {'OK' if (det_age is not None and det_age < 12) else '--'}\n"
            f"Flight Mode: {tel.get('mode') or '--'}"
        )
        if vr is not None:
            frame, v_lbl, v_fps = vr.get_frame()
            if frame is not None:
                h_im, w_im, _ = frame.shape
                qimg = QImage(frame.data, w_im, h_im, 3 * w_im, QImage.Format_RGB888).rgbSwapped()
                self.lbl_cam_preview.setPixmap(QPixmap.fromImage(qimg).scaled(
                    self.lbl_cam_preview.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
                ))
            else:
                self.lbl_cam_preview.setText(v_lbl)

        self._refresh_param_tables()
