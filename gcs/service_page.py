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
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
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

from gcs import service_logic as sl


def _scrollable(widget: QWidget) -> QScrollArea:
    sc = QScrollArea()
    sc.setWidgetResizable(True)
    sc.setFrameShape(QFrame.NoFrame)
    sc.setStyleSheet("QScrollArea { background: transparent; border: none; }")
    sc.setWidget(widget)
    return sc


def _card(title: str):
    box = QFrame()
    box.setObjectName("SvcCard")
    box.setStyleSheet(
        "QFrame#SvcCard { background-color: #111827; border: 1px solid #1f2937; border-radius: 6px; }"
    )
    lay = QVBoxLayout(box)
    lay.setContentsMargins(10, 8, 10, 8)
    lay.setSpacing(6)
    lbl = QLabel(title)
    lbl.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 11px;")
    lay.addWidget(lbl)
    return box, lay


class ServicePage(QWidget):
    """Stage 3 SERVICE page (6 sub-tabs in order, safe at 1366x768)."""

    _async_result = pyqtSignal(str, bool, str, object)
    _log_dl_progress = pyqtSignal(int)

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
        self._change_times = {1: {}, 2: {}}
        self._prop_tick_ts = {1: None, 2: None}
        self._arm_deadline = {1: None, 2: None}
        self._rc_cal_active = False
        self._rc_cal_minmax = {}
        self._accel_step = 0
        self._test_records = {1: {}, 2: {}}
        self._log_entries = {1: [], 2: []}
        self._last_lock_state = {"connected": False, "writes_enabled": False}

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
        top.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        tl = QHBoxLayout(top)
        tl.setContentsMargins(10, 6, 10, 6)
        tl.setSpacing(8)

        self.btn_sel = {}
        for did, col in ((1, "#38bdf8"), (2, "#34d399")):
            b = QPushButton(f"DRONE {did}")
            b.setCheckable(True)
            b.setChecked(did == 1)
            b.setMinimumHeight(32)
            b.clicked.connect(lambda _, d=did: self.select_drone(d))
            self.btn_sel[did] = b
            tl.addWidget(b)

        self.lbl_selected = QLabel("SELECTED: DRONE 1")
        self.lbl_selected.setStyleSheet("color: #38bdf8; font-size: 16px; font-weight: bold; padding: 0 8px;")
        tl.addWidget(self.lbl_selected)

        self.lbl_conn_state = QLabel("DISCONNECTED")
        self.lbl_conn_state.setStyleSheet(
            "background-color: #1e293b; color: #94a3b8; border: 1px solid #475569; "
            "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
        )
        tl.addWidget(self.lbl_conn_state)
        tl.addStretch(1)

        self.btn_motor_stop = QPushButton("MOTOR STOP")
        self.btn_motor_stop.setMinimumHeight(32)
        self.btn_motor_stop.setStyleSheet(
            "QPushButton { background-color: #991b1b; color: #ffffff; border: 1px solid #ef4444; "
            "border-radius: 5px; padding: 4px 12px; font-weight: bold; font-size: 11px; }"
        )
        self.btn_motor_stop.clicked.connect(self._on_motor_stop)
        tl.addWidget(self.btn_motor_stop)

        self.btn_disarm = QPushButton("DISARM DRONE 1")
        self.btn_disarm.setMinimumHeight(32)
        self.btn_disarm.setStyleSheet(
            "QPushButton { background-color: #b91c1c; color: #ffffff; border: 2px solid #f87171; "
            "border-radius: 5px; padding: 4px 14px; font-weight: bold; font-size: 12px; }"
            "QPushButton:disabled { background-color: #1e293b; color: #475569; border-color: #334155; }"
        )
        self.btn_disarm.clicked.connect(self._on_disarm_clicked)
        tl.addWidget(self.btn_disarm)
        root.addWidget(top)

        self.lbl_reply = QLabel("Ready — select a connected drone.")
        self.lbl_reply.setWordWrap(True)
        self.lbl_reply.setStyleSheet(
            "background-color: #090d16; color: #cbd5e1; border: 1px solid #1f2937; "
            "border-radius: 4px; padding: 4px 8px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;"
        )
        root.addWidget(self.lbl_reply)

        # ── 6 Sub-Tabs in Exact Order ──
        self.subtabs = QTabWidget()
        self.subtabs.setStyleSheet("""
            QTabBar::tab { padding: 6px 14px; font-size: 11px; }
            QTableWidget { background-color: #090d16; color: #e2e8f0; gridline-color: #1f2937; border: 1px solid #1f2937; font-size: 11px; }
            QHeaderView::section { background-color: #111827; color: #38bdf8; border: 1px solid #1f2937; padding: 4px; font-weight: bold; }
        """)
        self.subtabs.addTab(_scrollable(self._build_sensors_tab()), "1. Sensors && Health")
        self.subtabs.addTab(_scrollable(self._build_params_tab()), "2. Parameters && Backup")
        self.subtabs.addTab(_scrollable(self._build_cal_tab()), "3. Calibration")
        self.subtabs.addTab(_scrollable(self._build_tests_tab()), "4. Arm && Tests")
        self.subtabs.addTab(_scrollable(self._build_logs_tab()), "5. Logs")
        self.subtabs.addTab(_scrollable(self._build_failsafe_tab()), "6. Failsafe View")
        root.addWidget(self.subtabs, stretch=1)
        self._update_selector_styles()

    def _update_selector_styles(self):
        for did, col in ((1, "#0284c7"), (2, "#059669")):
            sel = (did == self.selected_did)
            self.btn_sel[did].setChecked(sel)
            self.btn_sel[did].setStyleSheet(
                f"QPushButton {{ background-color: {col if sel else '#1e293b'}; color: #ffffff; "
                f"border: 1px solid {col if sel else '#334155'}; border-radius: 5px; "
                "padding: 5px 14px; font-weight: bold; font-size: 12px; }}"
            )
        txt_col = "#38bdf8" if self.selected_did == 1 else "#34d399"
        self.lbl_selected.setText(f"SELECTED: DRONE {self.selected_did}")
        self.lbl_selected.setStyleSheet(f"color: {txt_col}; font-size: 16px; font-weight: bold; padding: 0 8px;")
        self.btn_disarm.setText(f"DISARM DRONE {self.selected_did}")

    def select_drone(self, did: int):
        self.selected_did = 1 if did == 1 else 2
        self._update_selector_styles()
        self.refresh_ui()

    def _set_reply(self, txt: str, color: str = "#cbd5e1"):
        self.lbl_reply.setText(txt)
        self.lbl_reply.setStyleSheet(
            f"background-color: #090d16; color: {color}; border: 1px solid #1f2937; "
            "border-radius: 4px; padding: 4px 8px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
        )

    # ---------------------------------------------------------- Tab 1: Sensors & Health
    def _build_sensors_tab(self) -> QWidget:
        w = QWidget()
        grid = QGridLayout(w)
        grid.setSpacing(8)

        c_pre, l_pre = _card("PRE-ARM & STATUS MESSAGES (PLAIN ENGLISH)")
        self.lbl_prearm = QLabel("No pre-arm messages yet.")
        self.lbl_prearm.setWordWrap(True)
        self.lbl_prearm.setStyleSheet("color: #e2e8f0; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        l_pre.addWidget(self.lbl_prearm)
        grid.addWidget(c_pre, 0, 0, 1, 2)

        c_hlth, l_hlth = _card("SENSORS, BATTERY, VIBRATION & RANGEFINDER")
        self.lbl_sensors = QLabel("--")
        self.lbl_sensors.setWordWrap(True)
        self.lbl_sensors.setStyleSheet("color: #e2e8f0; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        l_hlth.addWidget(self.lbl_sensors)
        grid.addWidget(c_hlth, 1, 0)

        c_rc, l_rc = _card("RADIO INPUT BARS (RC CHANNELS 1–8)")
        rc_grid = QGridLayout()
        self.rc_bars = []
        self.rc_vals = []
        for i in range(8):
            kl = QLabel(f"Ch {i + 1}:")
            kl.setStyleSheet("color: #94a3b8; font-size: 11px;")
            pb = QProgressBar()
            pb.setRange(900, 2100)
            pb.setValue(1500)
            pb.setFixedHeight(12)
            pb.setTextVisible(False)
            vl = QLabel("--")
            vl.setStyleSheet("color: #e2e8f0; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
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
        self.lbl_param_warn.setStyleSheet(
            "background-color: #451a03; color: #fbbf24; border: 1px solid #f59e0b; "
            "border-radius: 5px; padding: 6px 10px; font-weight: bold; font-size: 11px;"
        )
        lay.addWidget(self.lbl_param_warn)

        bar = QHBoxLayout()
        self.btn_read_params = QPushButton("READ ALL PARAMS")
        self.btn_read_params.setStyleSheet("background-color: #0284c7; color: #ffffff; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
        self.btn_read_params.clicked.connect(self._on_read_all_params)
        bar.addWidget(self.btn_read_params)

        self.ed_param_search = QLineEdit()
        self.ed_param_search.setPlaceholderText("Search parameter (e.g. RTL_ALT, WPNAV)...")
        self.ed_param_search.setStyleSheet("background-color: #090d16; color: #e2e8f0; border: 1px solid #334155; border-radius: 4px; padding: 4px 6px;")
        self.ed_param_search.textChanged.connect(self._refresh_param_tables)
        bar.addWidget(self.ed_param_search, stretch=1)

        self.btn_edit_param = QPushButton("EDIT SELECTED")
        self.btn_edit_param.setStyleSheet("background-color: #059669; color: #ffffff; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
        self.btn_edit_param.clicked.connect(self._on_edit_param)
        bar.addWidget(self.btn_edit_param)

        self.btn_save_params = QPushButton("SAVE FILE")
        self.btn_save_params.setStyleSheet("background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
        self.btn_save_params.clicked.connect(self._on_save_param_file)
        bar.addWidget(self.btn_save_params)

        self.btn_load_params = QPushButton("LOAD FILE")
        self.btn_load_params.setStyleSheet("background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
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
        self.lbl_backup_info.setStyleSheet("color: #94a3b8; font-size: 10px;")
        ch_bar.addWidget(self.lbl_backup_info, stretch=1)
        self.btn_restore_backup = QPushButton("RESTORE BACKUP")
        self.btn_restore_backup.setStyleSheet("background-color: #b45309; color: #ffffff; border-radius: 4px; padding: 4px 10px; font-weight: bold;")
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
            b.setStyleSheet("background-color: #0284c7; color: #ffffff; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
            b_row.addWidget(b)
        l_imu.addLayout(b_row)

        acc_row = QHBoxLayout()
        self.btn_cal_accel = QPushButton("START 6-POS ACCEL")
        self.btn_cal_accel.clicked.connect(self._on_start_accel)
        self.btn_cal_accel_pos = QPushButton("NEXT ACCEL POSITION")
        self.btn_cal_accel_pos.clicked.connect(self._on_next_accel_pos)
        for b in (self.btn_cal_accel, self.btn_cal_accel_pos):
            b.setStyleSheet("background-color: #0369a1; color: #ffffff; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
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
            b.setStyleSheet("background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
            mag_row.addWidget(b)
        l_imu.addLayout(mag_row)

        self.lbl_cal_reply = QLabel("Drone calibration reply: --")
        self.lbl_cal_reply.setWordWrap(True)
        self.lbl_cal_reply.setStyleSheet("color: #fbbf24; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        l_imu.addWidget(self.lbl_cal_reply)

        self.btn_reboot = QPushButton("REBOOT NEEDED — REBOOT AUTOPILOT")
        self.btn_reboot.setVisible(False)
        self.btn_reboot.setStyleSheet("background-color: #b45309; color: #ffffff; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
        self.btn_reboot.clicked.connect(lambda: self._send_cal_cmd("Reboot Autopilot", sl.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, p1=1))
        l_imu.addWidget(self.btn_reboot)
        grid.addWidget(c_imu, 0, 0)

        # Battery & Radio calibration
        c_batt, l_batt = _card("BATTERY MULTIMETER & RADIO CALIBRATION")
        bg = QGridLayout()
        self.ed_mm_v = QLineEdit(); self.ed_mm_v.setPlaceholderText("Multimeter V")
        self.ed_mm_a = QLineEdit(); self.ed_mm_a.setPlaceholderText("Multimeter A (opt)")
        self.btn_batt_suggest = QPushButton("SUGGEST & WRITE BATT CAL")
        self.btn_batt_suggest.setStyleSheet("background-color: #059669; color: #ffffff; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
        self.btn_batt_suggest.clicked.connect(self._on_batt_cal)
        bg.addWidget(QLabel("Measured Voltage:"), 0, 0); bg.addWidget(self.ed_mm_v, 0, 1)
        bg.addWidget(QLabel("Measured Current:"), 1, 0); bg.addWidget(self.ed_mm_a, 1, 1)
        bg.addWidget(self.btn_batt_suggest, 2, 0, 1, 2)
        l_batt.addLayout(bg)

        rc_row = QHBoxLayout()
        self.btn_rc_start = QPushButton("START RC CAL (MOVE STICKS)")
        self.btn_rc_save = QPushButton("SAVE RC MIN/MAX/TRIM")
        self.btn_rc_start.clicked.connect(self._on_rc_cal_toggle)
        self.btn_rc_save.clicked.connect(self._on_rc_cal_save)
        for b in (self.btn_rc_start, self.btn_rc_save):
            b.setStyleSheet("background-color: #0369a1; color: #ffffff; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
            rc_row.addWidget(b)
        l_batt.addLayout(rc_row)
        self.lbl_rc_cal = QLabel("RC calibration: idle")
        self.lbl_rc_cal.setWordWrap(True)
        self.lbl_rc_cal.setStyleSheet("color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        l_batt.addWidget(self.lbl_rc_cal)
        grid.addWidget(c_batt, 0, 1)
        return w

    # ---------------------------------------------------------- Tab 4: Arm & Tests
    def _build_tests_tab(self) -> QWidget:
        w = QWidget()
        grid = QGridLayout(w)
        grid.setSpacing(8)

        # Arm & Motor Test
        c_arm, l_arm = _card("BENCH ARM & MOTOR TEST (NO TAKEOFF BUTTON)")
        self.chk_props_off = QCheckBox("PROPELLERS ARE REMOVED (expires after 5 min)")
        self.chk_props_off.setStyleSheet("color: #fbbf24; font-weight: bold; font-size: 11px;")
        self.chk_props_off.toggled.connect(self._on_props_toggled)
        l_arm.addWidget(self.chk_props_off)

        a_row = QHBoxLayout()
        self.btn_arm = QPushButton("ARM (BENCH ONLY, 30s AUTO-DISARM)")
        self.btn_arm.setStyleSheet("background-color: #b45309; color: #ffffff; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
        self.btn_arm.clicked.connect(self._on_arm_clicked)
        a_row.addWidget(self.btn_arm)
        self.lbl_arm_live = QLabel("Disarmed | Outputs: --")
        self.lbl_arm_live.setStyleSheet("color: #cbd5e1; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;")
        a_row.addWidget(self.lbl_arm_live, stretch=1)
        l_arm.addLayout(a_row)

        m_row = QHBoxLayout()
        self.sp_motor_idx = QSpinBox(); self.sp_motor_idx.setRange(1, 8); self.sp_motor_idx.setPrefix("M")
        self.sp_motor_thr = QDoubleSpinBox(); self.sp_motor_thr.setRange(1.0, 10.0); self.sp_motor_thr.setValue(6.0); self.sp_motor_thr.setSuffix(" %")
        self.sp_motor_dur = QDoubleSpinBox(); self.sp_motor_dur.setRange(0.5, 2.0); self.sp_motor_dur.setValue(1.5); self.sp_motor_dur.setSuffix(" s")
        self.btn_motor_test = QPushButton("RUN MOTOR TEST")
        self.btn_motor_test.setStyleSheet("background-color: #0284c7; color: #ffffff; border-radius: 4px; padding: 5px 10px; font-weight: bold;")
        self.btn_motor_test.clicked.connect(self._on_motor_test)
        for widget in (self.sp_motor_idx, self.sp_motor_thr, self.sp_motor_dur, self.btn_motor_test):
            m_row.addWidget(widget)
        l_arm.addLayout(m_row)
        grid.addWidget(c_arm, 0, 0)

        # Kit Bay & Lidar & RC Failsafe
        c_kit, l_kit = _card("KIT BAY, LIDAR & RC FAILSAFE TESTS")
        k_row = QHBoxLayout()
        self.sp_bay = QSpinBox(); self.sp_bay.setRange(1, 5); self.sp_bay.setPrefix("Bay ")
        self.btn_bay_open = QPushButton("OPEN BAY")
        self.btn_bay_close = QPushButton("CLOSE BAY")
        self.btn_bay_open.clicked.connect(lambda: self._on_bay_test(True))
        self.btn_bay_close.clicked.connect(lambda: self._on_bay_test(False))
        for x in (self.sp_bay, self.btn_bay_open, self.btn_bay_close):
            k_row.addWidget(x)
        l_kit.addLayout(k_row)

        ld_row = QHBoxLayout()
        self.ed_lidar_ref = QLineEdit(); self.ed_lidar_ref.setPlaceholderText("Measured height (m)")
        self.btn_lidar_cmp = QPushButton("COMPARE LIDAR")
        self.btn_lidar_cmp.clicked.connect(self._on_lidar_compare)
        self.lbl_lidar_live = QLabel("Lidar: --")
        ld_row.addWidget(self.ed_lidar_ref); ld_row.addWidget(self.btn_lidar_cmp); ld_row.addWidget(self.lbl_lidar_live)
        l_kit.addLayout(ld_row)

        fs_row = QHBoxLayout()
        self.btn_rc_fs = QPushButton("CHECK RC FAILSAFE")
        self.btn_rc_fs.setToolTip("TX OFF while disarmed")
        self.btn_rc_fs.clicked.connect(self._on_rc_failsafe_check)
        self.btn_export_rec = QPushButton("SAVE RECORD")
        self.btn_export_rec.setStyleSheet("background-color: #059669; color: #ffffff; border-radius: 4px; padding: 4px 8px; font-weight: bold;")
        self.btn_export_rec.clicked.connect(self._on_export_test_record)
        fs_row.addWidget(self.btn_rc_fs); fs_row.addWidget(self.btn_export_rec)
        l_kit.addLayout(fs_row)
        grid.addWidget(c_kit, 0, 1)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)

        # Camera & Radio/Mode live test
        c_cam, l_cam = _card("CAMERA & RADIO / MODE TEST")
        cam_row = QHBoxLayout()
        self.lbl_cam_preview = QLabel("NO VIDEO")
        self.lbl_cam_preview.setFixedSize(220, 124)
        self.lbl_cam_preview.setAlignment(Qt.AlignCenter)
        self.lbl_cam_preview.setStyleSheet("background-color: #090d16; border: 1px solid #334155; color: #64748b;")
        self.lbl_cam_stats = QLabel("Camera FPS: -- | Detector: --\nMode: --")
        self.lbl_cam_stats.setStyleSheet("color: #e2e8f0; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        cam_row.addWidget(self.lbl_cam_preview)
        cam_row.addWidget(self.lbl_cam_stats, stretch=1)
        l_cam.addLayout(cam_row)
        grid.addWidget(c_cam, 1, 0, 1, 2)
        return w

    # ---------------------------------------------------------- Tab 5: Logs (no delete!)
    def _build_logs_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        bar = QHBoxLayout()
        self.btn_list_logs = QPushButton("LIST LOGS")
        self.btn_list_logs.setStyleSheet("background-color: #0284c7; color: #ffffff; border-radius: 4px; padding: 5px 12px; font-weight: bold;")
        self.btn_list_logs.clicked.connect(self._on_list_logs)
        self.btn_dl_log = QPushButton("DOWNLOAD SELECTED")
        self.btn_dl_log.setStyleSheet("background-color: #059669; color: #ffffff; border-radius: 4px; padding: 5px 12px; font-weight: bold;")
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
    def _ensure_write_allowed(self) -> bool:
        did = self.selected_did
        s1, s2 = self.hub.service_snapshot(1), self.hub.service_snapshot(2)
        lk = sl.compute_service_lock_state(s1, s2, self._mission_locked, did)
        if not lk["connected"]:
            QMessageBox.warning(self, "Disconnected", f"{self._drone_name()} is DISCONNECTED — writes blocked.")
            return False
        if lk["page_locked"]:
            QMessageBox.warning(self, "Locked", f"SERVICE page is LOCKED ({lk['lock_reason']}).")
            return False
        # Addition 1: BACKUP FIRST before first write to this drone
        if not self._session_backup_done[did]:
            params = s1["params"] if did == 1 else s2["params"]
            ok, path_or_err, rec = sl.save_param_backup(did, params, self.backup_dir)
            if not ok:
                QMessageBox.critical(
                    self, "Backup Required",
                    f"Cannot write to {self._drone_name()} because automatic parameter backup failed:\n{path_or_err}",
                )
                return False
            self._session_backup_done[did] = True
            self._session_backup[did] = rec
            self._set_reply(f"{self._drone_name()}: Auto-backup saved to {os.path.basename(path_or_err)}", "#34d399")
        return True

    def _run_bg(self, tag: str, fn):
        threading.Thread(target=fn, daemon=True, name=f"Svc_{tag}").start()

    def _on_async_result(self, tag: str, ok: bool, msg: str, payload):
        self._set_reply(f"[{self._drone_name()}] {msg}", "#34d399" if ok else "#f87171")
        if tag == "cal":
            self.lbl_cal_reply.setText(f"{self._drone_name()}: {msg}")
        elif tag == "param_write" and ok and isinstance(payload, dict):
            did = payload["did"]
            self._change_times[did][payload["name"]] = time.strftime("%H:%M:%S")
        elif tag == "list_logs" and ok and isinstance(payload, list):
            self._log_entries[self.selected_did] = payload
            self.tbl_logs.setRowCount(len(payload))
            for r, it in enumerate(payload):
                self.tbl_logs.setItem(r, 0, QTableWidgetItem(str(it["id"])))
                self.tbl_logs.setItem(r, 1, QTableWidgetItem(str(it["size"])))
                self.tbl_logs.setItem(r, 2, QTableWidgetItem(str(it["time_utc"])))
        self._refresh_param_tables()

    # ---------------------------------------------------------- Button Actions
    def _on_disarm_clicked(self):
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

    def _do_cmd(self, did: int, label: str, cmd_id: int, **kw):
        ok, _res, msg = self.hub.send_command_long_ack(did, cmd_id, **kw)
        self._async_result.emit("cal", ok, f"{label}: {msg}", None)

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
        ans = QMessageBox.question(
            self, f"Confirm Write — {self._drone_name()}",
            f"Write {name} on {self._drone_name()}?\n\n"
            f"Old: {old_v:g} ({sl.format_param_human(name, old_v)})\n"
            f"New: {val:g} ({sl.format_param_human(name, val)})",
        )
        if ans != QMessageBox.Yes:
            return

        def worker():
            w_ok, _rb, msg = self.hub.set_param_verified(did, name, val)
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
        preview = "\n".join(f"  {d['name']}: {d['current_fmt']} -> {d['target_fmt']}" for d in diffs[:15])
        ans = QMessageBox.question(
            self, f"Confirm Load — {self._drone_name()}",
            f"Write {len(diffs)} changed parameter(s) to {self._drone_name()}?\n"
            f"(Skipped {skipped} protected calibration/SYSID/SERIAL params)\n\n{preview}",
        )
        if ans != QMessageBox.Yes:
            return
        self._write_param_batch(did, {d["name"]: d["target"] for d in diffs}, "Load File")

    def _on_restore_backup(self):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        bk = self._session_backup.get(did)
        if not bk:
            return QMessageBox.warning(self, "No Backup", f"No backup found for {self._drone_name()}.")
        cur = self.hub.service_snapshot(did)["params"]
        changes = sl.compute_param_changes(bk["params"], cur, self._change_times[did])
        if not changes:
            return self._set_reply(f"{self._drone_name()}: Already matches backup ({bk['timestamp_human']}).", "#34d399")
        preview = "\n".join(f"  {c['name']}: {c['new_fmt']} -> {c['old_fmt']}" for c in changes[:15])
        ans = QMessageBox.question(
            self, f"Preview Restore Backup — {self._drone_name()}",
            f"Restore {len(changes)} parameter(s) on {self._drone_name()} from backup ({bk['timestamp_human']})?\n\n{preview}",
        )
        if ans != QMessageBox.Yes:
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
                self._async_result.emit("batch", False, f"{label}: {ok_cnt} OK, FAILED: {', '.join(fails[:4])}", None)
            else:
                self._async_result.emit("batch", True, f"{label}: {ok_cnt}/{len(updates)} verified OK", None)

        self._run_bg("batch", worker)

    def _send_cal_cmd(self, label: str, cmd_id: int, **kw):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        ans = QMessageBox.question(self, f"Confirm {label} — {self._drone_name()}",
                                   f"Run {label} on {self._drone_name()} (must be disarmed)?")
        if ans != QMessageBox.Yes:
            return
        self._run_bg("cal", lambda: self._do_cmd(did, label, cmd_id, **kw))

    def _on_start_accel(self):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        self._accel_step = 0
        self._run_bg("cal", lambda: self._do_cmd(did, "6-Pos Accel Start", sl.MAV_CMD_PREFLIGHT_CALIBRATION, p5=1))

    def _on_next_accel_pos(self):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        self._accel_step = (self._accel_step % 6) + 1
        pos = self._accel_step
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
        ans = QMessageBox.question(self, f"Confirm Battery Cal — {self._drone_name()}",
                                   f"Write suggested battery calibration to {self._drone_name()}?\n\n{preview}")
        if ans == QMessageBox.Yes:
            self._write_param_batch(did, sug, "Battery Cal")

    def _on_rc_cal_toggle(self):
        if not self._rc_cal_active:
            self._rc_cal_active = True
            self._rc_cal_minmax = {}
            self.btn_rc_start.setText("STOP RC CAL CAPTURE")
            self.lbl_rc_cal.setText("RC calibration: move all sticks & switches to full extremes...")
        else:
            self._rc_cal_active = False
            self.btn_rc_start.setText("START RC CAL (MOVE STICKS)")

    def _on_rc_cal_save(self):
        if not self._ensure_write_allowed():
            return
        if not self._rc_cal_minmax:
            return self._set_reply("Start RC cal and move sticks first.", "#fbbf24")
        did = self.selected_did
        updates = {}
        for ch, (lo, hi) in self._rc_cal_minmax.items():
            updates[f"RC{ch}_MIN"] = float(lo)
            updates[f"RC{ch}_MAX"] = float(hi)
            updates[f"RC{ch}_TRIM"] = float((lo + hi) // 2 if ch != 3 else lo)
        ans = QMessageBox.question(self, f"Save RC Cal — {self._drone_name()}",
                                   f"Save {len(updates)} RC min/max/trim values to {self._drone_name()}?")
        if ans == QMessageBox.Yes:
            self._rc_cal_active = False
            self.btn_rc_start.setText("START RC CAL (MOVE STICKS)")
            self._write_param_batch(did, updates, "RC Cal")

    def _on_props_toggled(self, checked: bool):
        self._prop_tick_ts[self.selected_did] = time.monotonic() if checked else None

    def _on_arm_clicked(self):
        did = self.selected_did
        peer = 2 if did == 1 else 1
        ok, msg = sl.check_arm_allowed(
            did, self.hub.service_snapshot(did), self.hub.service_snapshot(peer),
            self.chk_props_off.isChecked(),
        )
        if not ok:
            QMessageBox.warning(self, f"ARM Refused — {self._drone_name()}", msg)
            return
        ans = QMessageBox.warning(
            self, f"Confirm Bench ARM — {self._drone_name()}",
            f"PROPELLERS ARE REMOVED.\nSend bench ARM to {self._drone_name()}?\n"
            f"(Will auto-disarm after 30 s. No takeoff.)",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if ans != QMessageBox.Yes:
            return
        self._arm_deadline[did] = time.monotonic() + sl.AUTO_DISARM_TIMEOUT_S

        def worker():
            a_ok, _r, a_msg = self.hub.send_command_long_ack(did, sl.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=0)
            self._test_records[did]["arm_disarm"] = "PASS" if a_ok else f"FAIL ({a_msg})"
            self._async_result.emit("cal", a_ok, f"ARM: {a_msg}", None)

        self._run_bg("arm", worker)

    def _on_motor_test(self):
        did = self.selected_did
        thr = self.sp_motor_thr.value()
        dur = self.sp_motor_dur.value()
        ok, msg = sl.check_motor_test_allowed(
            self.hub.service_snapshot(did), self.chk_props_off.isChecked(),
            self._prop_tick_ts[did], thr, dur,
        )
        if not ok:
            QMessageBox.warning(self, f"Motor Test Refused — {self._drone_name()}", msg)
            return
        m_idx = self.sp_motor_idx.value()
        ans = QMessageBox.question(self, f"Confirm Motor Test — {self._drone_name()}",
                                   f"Spin Motor {m_idx} on {self._drone_name()} at {thr:.0f}% for {dur:.1f} s?")
        if ans != QMessageBox.Yes:
            return

        def worker():
            m_ok, _r, m_msg = self.hub.send_command_long_ack(
                did, sl.MAV_CMD_DO_MOTOR_TEST, p1=m_idx, p2=0, p3=thr, p4=dur, p5=1,
            )
            self._test_records[did]["motor_test"] = "PASS" if m_ok else f"FAIL ({m_msg})"
            self._async_result.emit("cal", m_ok, f"Motor {m_idx}: {m_msg}", None)

        self._run_bg("motor", worker)

    def _on_motor_stop(self):
        did = self.selected_did
        self._run_bg("mstop", lambda: self._do_cmd(did, "MOTOR STOP", sl.MAV_CMD_DO_MOTOR_TEST, p1=1, p2=0, p3=0, p4=0, p5=0))

    def _on_bay_test(self, open_door: bool):
        if not self._ensure_write_allowed():
            return
        did = self.selected_did
        bay = self.sp_bay.value()
        servo_num = 8 + bay
        pwm = 2000 if open_door else 1000
        self._run_bg("bay", lambda: self._do_cmd(did, f"Bay {bay} {'OPEN' if open_door else 'CLOSE'}",
                                                 sl.MAV_CMD_DO_SET_SERVO, p1=servo_num, p2=pwm))
        self._test_records[did]["kit_bays"] = "PASS"

    def _on_lidar_compare(self):
        did = self.selected_did
        rf = self.hub.service_snapshot(did).get("rangefinder_m")
        if rf is None:
            return self._set_reply(f"{self._drone_name()}: No rangefinder data.", "#fbbf24")
        try:
            ref = float(self.ed_lidar_ref.text().strip())
        except ValueError:
            return self._set_reply("Enter measured height (m).", "#fbbf24")
        err = abs(rf - ref)
        ok = err <= 0.25
        self._test_records[did]["lidar"] = "PASS" if ok else f"FAIL (diff {err:.2f}m)"
        self._set_reply(f"{self._drone_name()} Lidar: {rf:.2f} m vs {ref:.2f} m (diff {err:.2f} m)", "#34d399" if ok else "#f87171")

    def _on_rc_failsafe_check(self):
        did = self.selected_did
        snap = self.hub.service_snapshot(did)
        if snap["telemetry"].get("armed"):
            return QMessageBox.warning(self, "Disarm First", "Drone MUST be disarmed for RC failsafe check.")
        texts = " | ".join(t for _, t in snap["statustexts"][-10:])
        fs_seen = ("failsafe" in texts.lower()) or (snap["telemetry"].get("mode") in ("RTL", "LAND"))
        self._test_records[did]["rc_failsafe"] = "PASS" if fs_seen else "NOT DONE"
        QMessageBox.information(
            self, f"RC Failsafe Check — {self._drone_name()}",
            f"1. Confirm {self._drone_name()} is DISARMED.\n"
            f"2. Switch OFF the RC transmitter.\n"
            f"3. Status observed: {'FAILSAFE REPORTED (PASS)' if fs_seen else 'waiting for TX off / failsafe message'}",
        )

    def _on_export_test_record(self):
        did = self.selected_did
        txt = sl.format_test_record(did, self._test_records[did])
        path, _ = QFileDialog.getSaveFileName(self, f"Save Test Record — {self._drone_name()}",
                                              f"drone{did}_service_record.txt", "Text (*.txt)")
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(txt)
            self._set_reply(f"Saved test record to {os.path.basename(path)}", "#34d399")

    def _on_list_logs(self):
        did = self.selected_did
        if not self.hub.drones[did].is_link_ok():
            return self._set_reply(f"{self._drone_name()}: DISCONNECTED", "#f87171")
        self._run_bg("logs", lambda: self._do_list_logs(did))

    def _do_list_logs(self, did: int):
        ok, entries, msg = self.hub.request_log_list(did)
        self._async_result.emit("list_logs", ok, f"Logs: {msg}", entries)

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
        self._async_result.emit("dl_log", ok, msg, None)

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
        lk = sl.compute_service_lock_state(s1, s2, self._mission_locked, did)
        self._last_lock_state = lk

        # Auto-disarm after 30 s bench arm
        for d_chk in (1, 2):
            dl = self._arm_deadline.get(d_chk)
            if dl is not None and time.monotonic() >= dl:
                self._arm_deadline[d_chk] = None
                if (s1 if d_chk == 1 else s2)["telemetry"].get("armed"):
                    self._run_bg(f"autodis{d_chk}", lambda x=d_chk: self._do_cmd(x, "Auto-Disarm 30s", sl.MAV_CMD_COMPONENT_ARM_DISARM, p1=0))

        # Expire prop-off tick after 5 min
        if self._prop_tick_ts.get(did) and (time.monotonic() - self._prop_tick_ts[did]) > sl.PROP_TICK_EXPIRY_S:
            self._prop_tick_ts[did] = None
            if self.chk_props_off.isChecked():
                self.chk_props_off.setChecked(False)

        if not lk["connected"]:
            self.lbl_conn_state.setText("DISCONNECTED (old values greyed)")
            self.lbl_conn_state.setStyleSheet(
                "background-color: #1e293b; color: #94a3b8; border: 1px solid #475569; "
                "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
            )
        elif lk["page_locked"]:
            self.lbl_conn_state.setText(f"LOCKED ({lk['lock_reason']})")
            self.lbl_conn_state.setStyleSheet(
                "background-color: #450a0a; color: #fca5a5; border: 1px solid #ef4444; "
                "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
            )
        else:
            self.lbl_conn_state.setText("CONNECTED (READY)")
            self.lbl_conn_state.setStyleSheet(
                "background-color: #064e3b; color: #6ee7b7; border: 1px solid #10b981; "
                "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;"
            )

        # Addition 7: DISARM always available when connected; writes locked when disconnected or armed/mission
        self.btn_disarm.setEnabled(lk["disarm_enabled"])
        self.btn_motor_stop.setEnabled(lk["connected"])
        for w in (
            self.btn_edit_param, self.btn_load_params, self.btn_restore_backup,
            self.btn_cal_gyro, self.btn_cal_level, self.btn_cal_baro,
            self.btn_cal_accel, self.btn_cal_accel_pos,
            self.btn_mag_start, self.btn_mag_acc, self.btn_mag_can,
            self.btn_batt_suggest, self.btn_rc_save,
            self.btn_arm, self.btn_motor_test, self.btn_bay_open, self.btn_bay_close,
        ):
            w.setEnabled(lk["writes_enabled"])

        # Grey out sensor text when disconnected (Addition 6)
        txt_col = "#e2e8f0" if lk["connected"] else "#64748b"
        self.lbl_sensors.setStyleSheet(f"color: {txt_col}; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")
        self.lbl_prearm.setStyleSheet(f"color: {txt_col}; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;")

        tel = snap["telemetry"]
        pre = list(snap["prearm_messages"])
        self.lbl_prearm.setText("\n".join(pre[-6:]) if pre else "No pre-arm blocks reported.")

        hlth = sl.decode_sensor_health(snap["sensors_present"], snap["sensors_enabled"], snap["sensors_health"])
        hlth_s = ", ".join(f"{n}:{st}" for n, st in hlth)
        vib = snap["vibration"]
        vib_s = f"X={vib[0]:.1f} Y={vib[1]:.1f} Z={vib[2]:.1f} (clip {vib[3]}/{vib[4]}/{vib[5]})" if vib else "--"
        rf_s = f"{snap['rangefinder_m']:.2f} m" if snap["rangefinder_m"] is not None else "--"
        batt_s = f"{tel.get('battery_v') or 0:.2f} V, {tel.get('battery_a') or 0:.1f} A, {tel.get('battery_pct') or '--'}%"
        fw_s = snap["conn"].get("firmware_version") or "--"
        self.lbl_sensors.setText(
            f"Firmware:    {fw_s}\n"
            f"GPS / Sats:  {tel.get('gps_fix') or '--'} ({tel.get('satellites') or '--'} sats)\n"
            f"Battery:     {batt_s}\n"
            f"Rangefinder: {rf_s}\n"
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
        self.lbl_lidar_live.setText(f"Lidar: {rf_s}")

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
