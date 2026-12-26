#!/usr/bin/env python3
"""Unified NIDAR Ground Station: PLAN, CHECK, FLY, REPORT over ONE shared connection per drone.

  python3 gcs/main.py --simulator

Reuses control_centre.py for FLY and REPORT without editing control_centre.py or nidar_ardupilot/.
"""
import argparse
import fcntl
import os
import signal
import sys
import threading
import time

DEFAULT_LOCK_PATH = "/tmp/nidar_gcs.lock"

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

if os.environ.get("QT_QPA_PLATFORM") is None and os.environ.get("DISPLAY"):
    os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
_QT_PLUGIN_DIR = "/usr/lib/x86_64-linux-gnu/qt5/plugins"
if os.path.isdir(_QT_PLUGIN_DIR):
    os.environ.setdefault("QT_QPA_PLATFORM_PLUGIN_PATH", _QT_PLUGIN_DIR)
os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
os.environ.setdefault("LIBGL_DRI3_DISABLE", "1")

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QApplication,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from gcs import theme
import control_centre as cc
from gcs.check_page import CheckPage
from gcs.connect_page import ConnectPage
from gcs.drone_hub import SharedDroneHub, is_local_127_endpoint
from gcs import flight_logic as fl
from gcs import motor_test as mt
from gcs.fly_page import FlyPage
from gcs.kit_share import KitShare
from gcs.launcher import LAUNCH_DELAY_D2_S, MissionLauncher
from gcs.plan_page import PlanPage
from gcs.report_page import ReportPage
from gcs.rtk import RtkBaseManager
from gcs.service_page import ServicePage
from gcs import single_flight_logic as sfl
from gcs.single_flight_page import SingleFlightPage

SETUP_TIMER_S = 5 * 60


class GcsMainWindow(QMainWindow):
    def __init__(self, args, d2_delay_s: float = LAUNCH_DELAY_D2_S, auto_start_hub: bool = True):
        super().__init__()
        self.args = args
        self.setWindowTitle("NIDAR Ground Station // Connect · Plan · Check · Fly · Report · Service")
        self.resize(1366, 768)
        self.setMinimumSize(1024, 680)

        self._event_lock = threading.Lock()
        self._event_queue = []
        self.first_takeoff_monotonic = None
        self.first_takeoff_wall = None
        self.mission_started_wall = None
        self.mission_stopped_wall = None
        self._mission_sound_13_fired = False
        self._mission_sound_27_fired = False
        self._timer_restored = False
        self._active_failsafe = None
        self._ack_failsafe_keys = set()
        self.setup_started_monotonic = None
        self._mission_locked = False
        self._needs_kit_reload = False
        self.planned_area = {}             # hectares per drone, from PLAN
        self._saved_events = 0

        ports = {1: args.drone1, 2: args.drone2}
        self.logger = cc.SessionLogger(
            os.path.expanduser(args.log_dir),
            meta={
                "app": "nidar_gcs",
                "simulator": bool(args.simulator),
                "drone1": args.drone1,
                "drone2": args.drone2,
            },
        )
        self.hub = SharedDroneHub(
            ports, self.logger,
            event_cb=self._post_event,
            on_first_takeoff=self._on_first_takeoff,
        )
        if getattr(args, "share_kits", False):
            self.hub.kit_share = KitShare(self.hub)
        self.launcher = MissionLauncher(
            self.hub, simulator_flag=bool(args.simulator), d2_delay_s=d2_delay_s
        )
        self.force_close = False
        self.hub.set_cancel_launch_callback(self.launcher.cancel)
        self.rtk_manager = RtkBaseManager(self.hub)

        self._build_ui(args, ports)

        if self.hub.kit_share is not None:
            self._post_event("SHARE", "Kit sharing is ON (works only with two simulators)")
        if auto_start_hub:
            self.hub.start()
            self.fly_page.start_video()

        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self._refresh_all)
        self.ui_timer.start(200)

    def _build_ui(self, args, ports: dict):
        central = QWidget()
        root = QVBoxLayout(central)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        # ── Always-visible top bar (every page): mode, 5-min setup timer, ABORT ──
        hdr = QFrame()
        hdr.setObjectName("GlobalHeader")
        theme.style(hdr, "card")
        hl = QHBoxLayout(hdr)
        hl.setContentsMargins(8, 5, 8, 5)
        hl.setSpacing(8)

        # 5-minute Setup Timer (hidden after START MISSION)
        self.lbl_setup_timer = QLabel("SETUP: 05:00")
        theme.style(self.lbl_setup_timer, "badge", "muted")
        hl.addWidget(self.lbl_setup_timer)

        # Large Mission Time (Req E1-E5 & Change 8: Bonus <=15m, Limit only after 15m)
        self.lbl_mission_timer = QLabel("MISSION: --:--")
        theme.style(self.lbl_mission_timer, "badge", "muted", size="title")
        hl.addWidget(self.lbl_mission_timer)

        self.lbl_mission_sub = QLabel("15m Bonus: 15:00 left")
        theme.style(self.lbl_mission_sub, tone="muted")
        hl.addWidget(self.lbl_mission_sub)

        self.lbl_rtk_hdr = QLabel("RTK: NO BASE")
        theme.style(self.lbl_rtk_hdr, "badge", "muted")
        hl.addWidget(self.lbl_rtk_hdr)

        hl.addStretch(1)
        # ── Second bar on every page: SIMULATOR / REAL DRONE, and what is really being saved ──
        self._central = central
        central.setObjectName("Central")
        bar = QHBoxLayout()
        bar.setSpacing(6)
        self.mode_badge = QLabel("")
        self.mode_badge.setAlignment(Qt.AlignCenter)
        self.lbl_data_rec, self.lbl_free = QLabel(""), QLabel("")
        self.lbl_video_rec = {1: QLabel(""), 2: QLabel("")}
        bar.addWidget(self.mode_badge, 1)
        for w in (self.lbl_data_rec, self.lbl_video_rec[1], self.lbl_video_rec[2], self.lbl_free):
            bar.addWidget(w)
        root.addLayout(bar)
        root.addWidget(hdr)
        root.addWidget(self._build_command_bar())
        root.addWidget(self.lbl_abort_state)

        # ── Global FAILSAFE BANNER on every page (stays until operator confirms) ──
        self.danger_frame = QFrame()
        self.danger_frame.setVisible(False)
        theme.style(self.danger_frame, "alarm")
        dl = QHBoxLayout(self.danger_frame)
        self.lbl_danger = QLabel("")
        self.lbl_danger.setWordWrap(True)
        self.lbl_danger.setTextInteractionFlags(Qt.TextSelectableByMouse)      # to copy the position
        theme.style(self.lbl_danger, tone="text", size="value")
        self.btn_danger_confirm = QPushButton("CONFIRM")
        theme.style(self.btn_danger_confirm, "button", "text")
        self.btn_danger_confirm.clicked.connect(self._on_confirm_danger)
        dl.addWidget(self.lbl_danger, 1)
        dl.addWidget(self.btn_danger_confirm)
        root.addWidget(self.danger_frame)
        self._lost_seen, self._lost_hidden, self._danger_count = set(), set(), 0

        self.failsafe_frame = QFrame()
        self.failsafe_frame.setVisible(False)
        theme.style(self.failsafe_frame, "alarm")
        fsl = QHBoxLayout(self.failsafe_frame)
        fsl.setContentsMargins(10, 5, 10, 5)
        fsl.setSpacing(10)
        self.lbl_failsafe_banner = QLabel("")
        self.lbl_failsafe_banner.setWordWrap(True)
        theme.style(self.lbl_failsafe_banner, tone="text")
        self.btn_failsafe_confirm = QPushButton("CONFIRM / CLEAR")
        theme.style(self.btn_failsafe_confirm, "button", "text")
        self.btn_failsafe_confirm.clicked.connect(self._on_confirm_failsafe)
        fsl.addWidget(self.lbl_failsafe_banner, 1)
        fsl.addWidget(self.btn_failsafe_confirm)
        root.addWidget(self.failsafe_frame)

        # ── 5 Pages sharing ONE hub (CONNECT first) ──
        self.tabs = QTabWidget()
        self.connect_page = ConnectPage(self.hub, rtk_manager=self.rtk_manager)
        self.plan_page = PlanPage(
            out_dir=os.path.expanduser(args.out),
            port1=args.drone1, port2=args.drone2,
            hub=self.hub,
        )
        self.check_page = CheckPage(port1=args.drone1, port2=args.drone2, hub=self.hub)
        self.fly_page = FlyPage(
            self.hub, self.launcher,
            video_ports={1: args.video1, 2: args.video2},
        )
        self.report_page = ReportPage(self.logger, event_cb=self._post_event)
        self.service_page = ServicePage(self.hub, video_readers=self.fly_page.video_readers)
        self.single_flight_page = SingleFlightPage(self.hub)

        # Wire PLAN -> Setup Timer + CHECK + FLY (zero file paths to type!)
        self.plan_page.area_loaded.connect(self._on_area_loaded)
        self.plan_page.plans_updated.connect(self._on_plans_updated)

        # Wire START -> Lock PLAN & uploads until both drones land; G1 reload confirm
        self.fly_page.mission_started.connect(self._on_mission_started)
        self.fly_page.launch_finished.connect(self._on_launch_finished)
        self.check_page.kits_reloaded_confirmed.connect(self._on_kits_reloaded)

        self.single_flight_page.goto_page.connect(self._goto_page)
        for x, (hold, land, home) in self.cmd_buttons.items():
            hold.clicked.connect(lambda _c=False, d=x: self.single_flight_page._on_hold_clicked(d))
            land.clicked.connect(lambda _c=False, d=x: self.single_flight_page._on_land_clicked(d))
            home.clicked.connect(lambda _c=False, d=x: self.single_flight_page._on_rtl_clicked(d))
        self.tabs.addTab(self.connect_page, "CONNECT")
        self.tabs.addTab(self.plan_page, "PLAN")
        self.tabs.addTab(self.check_page, "CHECK")
        self.tabs.addTab(self.fly_page, "FLY")
        self.tabs.addTab(self.report_page, "REPORT")
        self.tabs.addTab(self.service_page, "SERVICE")
        self.tabs.addTab(self.single_flight_page, "SINGLE FLIGHT")
        root.addWidget(self.tabs, stretch=1)

        self.setCentralWidget(central)

    def _build_command_bar(self) -> QFrame:
        """ABORT, HOLD, LAND and RETURN HOME stay visible on every page and never scroll away."""
        bar = QFrame()
        theme.style(bar, "card")
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(8, 5, 8, 5)
        lay.setSpacing(6)
        self.btn_abort = QPushButton("ABORT ALL / RETURN HOME")
        theme.style(self.btn_abort, "button", "alarm")
        self.btn_abort.clicked.connect(self._on_abort_clicked)
        lay.addWidget(self.btn_abort)
        self.cmd_buttons = {}
        for x in (1, 2):
            lay.addSpacing(10)
            row = []
            for text, t_tone in ((f"HOLD D{x}", "hold"), (f"LAND D{x}", "check"), (f"RETURN HOME D{x}", "check")):
                b = QPushButton(text)
                theme.style(b, "button", t_tone)
                lay.addWidget(b)
                row.append(b)
            self.cmd_buttons[x] = row
        lay.addStretch(1)
        self.lbl_abort_state = QLabel("ABORT: READY")      # own line, so that it is never cut off
        self.lbl_abort_state.setWordWrap(True)
        self.lbl_abort_state.setVisible(False)
        return bar

    def _refresh_command_state(self, s1: dict, s2: dict):
        """What became of the last ABORT, LAND or RETURN HOME: also visible when another page is open."""
        parts, bad = [], False
        if s1["abort_triggered"] or s2["abort_triggered"]:
            parts.append(f"ABORT: D1 {s1['abort_status']} | D2 {s2['abort_status']}")
        for x in (1, 2):
            t, b, _active = self.hub.mode_command_text(x)
            if t:
                parts.append(t.replace("DRONE ", "D"))
                bad = bad or b
        text = "  ".join(parts) or "ABORT: READY"
        if self.lbl_abort_state.text() != text:
            self.lbl_abort_state.setText(text)
        self.lbl_abort_state.setVisible(bool(parts))
        theme.style(self.lbl_abort_state, "badge", "alarm" if bad else "check")

    def _goto_page(self, name: str, did: int):
        """A button in the SINGLE FLIGHT checklist opens the page where that line can be fixed."""
        if name == "THE OTHER DRONE":
            return self.single_flight_page.select_drone(2 if did == 1 else 1)
        if name.startswith("SERVICE"):
            self.service_page.select_drone(did)
            self.service_page.subtabs.setCurrentIndex(0 if "1." in name else 1)
            return self.tabs.setCurrentWidget(self.service_page)
        self.tabs.setCurrentWidget({"CONNECT": self.connect_page, "FLY": self.fly_page}.get(name, self.check_page))

    def _post_event(self, source: str, message: str):
        ts = time.strftime("%H:%M:%S")
        with self._event_lock:
            self._event_queue.append((ts, source, message))

    def _on_first_takeoff(self, wall_t: float, drone_id: int):
        # G2: Keep earliest wall-clock takeoff timestamp across both drones
        if self.first_takeoff_wall is None or wall_t < self.first_takeoff_wall:
            was_none = self.first_takeoff_wall is None
            self.first_takeoff_wall = wall_t
            self.first_takeoff_monotonic = wall_t
            if self.mission_started_wall is not None and self.mission_stopped_wall is None:
                self._save_timer()
            if was_none:
                self._post_event("TIMER", f"Mission timer started on D{drone_id} take-off")

    def _on_area_loaded(self, path: str):
        self.setup_started_monotonic = time.monotonic()
        self._post_event("SETUP", f"5-minute setup timer started ({os.path.basename(path)})")

    def _on_plans_updated(self, plans: dict, infos: dict, settings):
        self.planned_area = {d: i.get("area_ha") for d, i in (infos or {}).items()}
        self.check_page.set_plan_targets(settings.alt1, settings.alt2, settings.speed)
        self.fly_page.set_plans(plans)
        self.hub.set_expected_plans(plans)
        self.launcher.d1_search_alt_m = float(settings.alt1)
        if self.plan_page.home1 and self.plan_page.home2:
            self.launcher.pads = {1: self.plan_page.home1, 2: self.plan_page.home2}
            self.hub.pads = {1: self.plan_page.home1, 2: self.plan_page.home2}
        if self.plan_page.wait_points:
            self.hub.pad_wait_points = dict(self.plan_page.wait_points)
        if self.hub.kit_share is not None:
            self.hub.kit_share.nfz = [list(z) for z in self.plan_page.nfz_list]
            self.hub.kit_share.alts = {1: float(settings.alt1), 2: float(settings.alt2)}

    def _save_timer(self):
        fl.save_mission_timer_state({
            "mission_started_wall": self.mission_started_wall,
            "first_takeoff_wall": self.first_takeoff_wall,
            "mission_stopped_wall": self.mission_stopped_wall,
            "events": self.hub.record.rows(),
        })

    def _on_mission_started(self):
        # G6: Clear all lists/timers/report state from any previous flight
        self.hub.reset_for_new_flight()
        self.hub.record.start_fleet()
        self.first_takeoff_wall = None
        self.first_takeoff_monotonic = None
        self.mission_started_wall = time.time()
        self.mission_stopped_wall = None
        self._mission_sound_13_fired = False
        self._mission_sound_27_fired = False
        self.lbl_setup_timer.setVisible(False)
        self._save_timer()
        self.report_page.reset_for_new_flight()
        self._mission_locked = True
        self._needs_kit_reload = False
        self.check_page.set_needs_kit_reload(False)
        self.fly_page.set_needs_kit_reload(False)
        self.plan_page.set_locked(True)
        self._post_event("LOCK", "PLAN and uploads LOCKED until both drones land (lists cleared)")

    def _on_kits_reloaded(self):
        self._needs_kit_reload = False
        self.fly_page.set_needs_kit_reload(False)
        self._post_event("CHECK", "Kits reloaded confirmed — START MISSION unlocked")

    def _on_launch_finished(self, ok: bool, summary: str):
        # If launch failed/aborted BEFORE either drone ever took off, unlock so operator can retry
        s1 = self.hub.drones[1].snapshot()
        s2 = self.hub.drones[2].snapshot()
        if (not ok) and (not s1["had_flight"]) and (not s2["had_flight"]) and (not s1["armed"]) and (not s2["armed"]):
            self._mission_locked = False
            self.plan_page.set_locked(False)
            self._post_event("LOCK", "PLAN unlocked (launch ended before take-off)")

    def _build_abort_confirm_text(self) -> str:
        lines = self.hub.describe_abort_plan()
        return (
            "Cancel any launch in progress and command connected drones to return now?\n\n"
            + "\n".join(lines)
        )

    def _on_confirm_danger(self):
        self._lost_hidden |= self._lost_seen
        for did in (1, 2):
            self.hub.confirm_dangers(did)
        self._refresh_danger()

    def _refresh_danger(self):
        """The large red bar: data lost in the air, uncontrolled spinning, sudden high current."""
        lines, lost_now, count = [], set(), 0
        for did in (1, 2):
            lost = self.hub.data_lost(did)
            if lost:
                lost_now.add(did)
                if did not in self._lost_hidden:
                    v = f"{lost['v']:.1f} V" if lost.get("v") else "voltage unknown"
                    lines.append(f"DATA LOST IN FLIGHT: DRONE {did}, {lost['age_s']:.0f} s ago. Last position "
                                 f"{lost['lat']:.6f}, {lost['lon']:.6f}, height {lost['alt_m']:.1f} m, {v}")
            texts = self.hub.dangers(did)
            count += len(texts)
            lines += [f"DRONE {did}: {t}. PILOT: be ready to take over" for t in dict.fromkeys(t for t in texts[-2:])]
        if lost_now - self._lost_seen or count > self._danger_count:
            sfl.play_alarm_sound_async()
        self._lost_seen, self._danger_count = lost_now, count
        self._lost_hidden &= lost_now
        self.lbl_danger.setText("\n".join(lines))
        self.danger_frame.setVisible(bool(lines))

    def _on_confirm_failsafe(self):
        if self._active_failsafe is not None:
            self._ack_failsafe_keys.add(self._active_failsafe["key"])
            self._active_failsafe = None
        self.failsafe_frame.setVisible(False)

    def _on_abort_clicked(self):
        ans = QMessageBox.critical(
            self,
            "Confirm ABORT ALL / RETURN HOME",
            self._build_abort_confirm_text(),
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if ans == QMessageBox.Yes:
            self.hub.trigger_abort_rtl()

    def _refresh_all(self):
        with self._event_lock:
            pending = list(self._event_queue)
            self._event_queue.clear()
        for ts, src, msg in pending:
            self.fly_page.append_event(src, msg, ts)

        # 5-minute setup countdown
        if self.setup_started_monotonic is not None:
            rem = SETUP_TIMER_S - (time.monotonic() - self.setup_started_monotonic)
            if rem > 60:
                mm, ss = int(rem) // 60, int(rem) % 60
                self.lbl_setup_timer.setText(f"SETUP: {mm:02d}:{ss:02d}")
                theme.style(self.lbl_setup_timer, "badge", "ready")
            elif rem > 0:
                mm, ss = int(rem) // 60, int(rem) % 60
                self.lbl_setup_timer.setText(f"SETUP: {mm:02d}:{ss:02d}  (< 1m)")
                theme.style(self.lbl_setup_timer, "badge", "check")
            else:
                over = abs(int(rem))
                mm, ss = over // 60, over % 60
                self.lbl_setup_timer.setText(f"SETUP: OVER +{mm:02d}:{ss:02d}")
                theme.style(self.lbl_setup_timer, "badge", "blocked")

        # Shared telemetry snapshots -> ALL pages stay updated even while hidden
        s1 = self.hub.drones[1].snapshot()
        s2 = self.hub.drones[2].snapshot()
        surv_rows = self.hub.survivors.snapshot()
        kit_events = self.hub.survivors.kits_snapshot()

        self._refresh_mode_badge()
        self._refresh_command_state(s1, s2)

        id_err, _ = self.hub.has_identity_error()
        usb_conn = self.hub.has_usb_connection()
        self.fly_page.set_check_ready(self.check_page.is_ready() and (not id_err) and (not usb_conn))
        self.fly_page.set_needs_kit_reload(self._needs_kit_reload)
        self.service_page.set_mission_locked(self._mission_locked)
        self.check_page.set_rtk_locked(self._mission_locked or bool(s1.get("armed")) or bool(s2.get("armed")))

        rs = self.rtk_manager.snapshot()
        rst = rs["status"]
        if rst == "READY":
            self.lbl_rtk_hdr.setText(f"RTK: READY ({rs['bytes_per_sec']:.0f} B/s)")
            theme.style(self.lbl_rtk_hdr, "badge", "ready")
        elif rst == "CORRECTIONS LOST":
            self.lbl_rtk_hdr.setText("RTK: CORRECTIONS LOST")
            theme.style(self.lbl_rtk_hdr, "badge", "blocked")
        elif rst == "SURVEYING":
            acc_t = f" {rs['base_acc_m']:.1f}m" if rs["base_acc_m"] is not None else ""
            self.lbl_rtk_hdr.setText(f"RTK: SURVEY{acc_t}")
            theme.style(self.lbl_rtk_hdr, "badge", "check")
        elif rst == "NO DATA YET":
            self.lbl_rtk_hdr.setText("RTK: NO DATA YET")
            theme.style(self.lbl_rtk_hdr, "badge", "check")
        else:
            self.lbl_rtk_hdr.setText("RTK: NO BASE")
            theme.style(self.lbl_rtk_hdr, "badge", "muted")
        self._refresh_danger()
        # Part B: Global FAILSAFE BANNER check (real mode, stays until confirmed)
        prox = getattr(self.hub, "proximity_alert", None)
        fs_by_drone = {}
        for x, sx in ((1, s1), (2, s2)):
            ssx = self.hub.service_snapshot(x)
            ev_fs = fl.classify_failsafe_banner(
                did=x,
                real_mode=sx.get("mode") or "--",
                armed=bool(sx.get("armed")),
                statustexts_mono=ssx.get("statustexts_mono") or [],
                proximity_alert=prox,
            )
            af0 = self._active_failsafe
            if af0 is not None and af0["drone_id"] == x:
                # Keep "NOW" true: what the drone does now, not what it did when the text arrived
                m_now = sx.get("mode") or "--"
                if not sx.get("link_ok"):
                    af0["doing"] = f"NO LINK (last mode {m_now})" + (" - PILOT TAKE OVER" if sx.get("armed") else "")
                elif not sx.get("armed"):
                    af0["doing"] = "Drone is DISARMED"
                elif m_now in sfl.FAILSAFE_MODES:
                    af0["doing"] = f"Drone in {m_now}"
                elif ev_fs is not None and ev_fs["key"] == af0["key"]:
                    af0["doing"] = ev_fs["doing"]
                else:
                    af0["doing"] = f"{self.hub.ctrl[x].label()} (mode={m_now})"
            if ev_fs is not None:
                fs_by_drone[x] = ev_fs
                if ev_fs["key"] not in self._ack_failsafe_keys:
                    if self._active_failsafe is None or self._active_failsafe["key"] != ev_fs["key"]:
                        self._active_failsafe = ev_fs
                        sfl.play_alarm_sound_async()
            own_fs = ev_fs if prox is None else fl.classify_failsafe_banner(      # PROX must not hide the drone's own failsafe
                did=x, real_mode=sx.get("mode") or "--", armed=bool(sx.get("armed")),
                statustexts_mono=ssx.get("statustexts_mono") or [], proximity_alert=None)
            for ev in (ev_fs, own_fs):
                if ev is not None:
                    self.hub.record.failsafe(ev)
        if prox is None:
            self.hub.record.failsafe({"key": "PROX"}, on=False)
        if self._active_failsafe is not None:
            af = self._active_failsafe
            who = "D1 & D2" if af["drone_id"] == 0 else f"DRONE {af['drone_id']}"
            self.lbl_failsafe_banner.setText(
                f"FAILSAFE [{af['time_str']}] — {who}: {af['what']}  |  NOW: {af['doing']}"
            )
            self.failsafe_frame.setVisible(True)
        else:
            self.failsafe_frame.setVisible(False)

        self.fly_page.refresh_ui(s1, s2, surv_rows, kit_events, self.first_takeoff_wall, failsafe_by_drone=fs_by_drone)
        self.report_page.refresh_ui(
            s1, s2, surv_rows, kit_events, self.first_takeoff_wall,
            mission_started_wall=self.mission_started_wall,
            mission_stopped_wall=self.mission_stopped_wall,
            extra={"areas": self.planned_area, "search_pct": self.fly_page.search_pct(s1, s2),
                   "events": self.hub.record.rows(),
                   "flights": self.hub.flight_log.recent(),
                   "motor_tests": {d: mt.latest(d) for d in (1, 2)}},
        )
        n_ev = len(self.hub.record.rows())
        if n_ev != self._saved_events and self.mission_started_wall is not None and self.mission_stopped_wall is None:
            self._saved_events = n_ev
            self._save_timer()                  # a restarted GCS must not show 0 again

        # Req 10: Restore saved mission timer ONLY if a drone is still armed & same flight
        any_armed = bool(s1.get("armed")) or bool(s2.get("armed"))
        if (not self._timer_restored) and self.mission_started_wall is None and any_armed:
            self._timer_restored = True
            saved = fl.load_mission_timer_state_if_active(any_armed)
            if saved:
                self.mission_started_wall = saved.get("mission_started_wall")
                self.first_takeoff_wall = saved.get("first_takeoff_wall")
                self.hub.record.start_fleet(saved.get("events") or [])
                self.lbl_setup_timer.setVisible(False)

        # Update Header Mission Timer (E1-E5, Change 8)
        if self.mission_started_wall is not None:
            end_t = self.mission_stopped_wall if self.mission_stopped_wall is not None else time.time()
            el = max(0.0, end_t - self.mission_started_wall)
            mm, ss = divmod(int(el), 60)
            to_txt = ""
            if self.first_takeoff_wall is not None:
                el_to = max(0.0, end_t - self.first_takeoff_wall)
                tm, ts = divmod(int(el_to), 60)
                to_txt = f" | T/O {tm:02d}:{ts:02d}"
            self.lbl_mission_timer.setText(f"MISSION: {mm:02d}:{ss:02d}{to_txt}")
            if el >= fl.TIMER_RED_S:
                t_tone = "blocked"
                if not self._mission_sound_27_fired:
                    self._mission_sound_27_fired = True
                    sfl.play_alarm_sound_async()
            elif el >= fl.TIMER_YELLOW_S:
                t_tone = "check"
                if not self._mission_sound_13_fired:
                    self._mission_sound_13_fired = True
                    sfl.play_alarm_sound_async()
            else:
                t_tone = "ready"
            theme.style(self.lbl_mission_timer, "badge", t_tone)
            if el < fl.BONUS_LIMIT_S:
                rem_b = max(0, int(fl.BONUS_LIMIT_S - el))
                bm, bs = divmod(rem_b, 60)
                sub = f"15m Bonus: {bm:02d}:{bs:02d} left"
            else:
                rem_l = max(0, int(fl.MISSION_LIMIT_S - el))
                lm, ls = divmod(rem_l, 60)
                sub = f"30m Limit: {lm:02d}:{ls:02d} left"
            # Expected finish estimate from max planned remaining search %
            pct_max = max(float(s1.get("search_pct") or 0), float(s2.get("search_pct") or 0))
            if self.mission_stopped_wall is None and 5.0 < pct_max < 99.0 and el > 5.0:
                est_rem_s = el * (100.0 - pct_max) / pct_max
                em, es = divmod(int(est_rem_s), 60)
                sub += f" | Est +{em:02d}:{es:02d}"
            self.lbl_mission_sub.setText(sub)

        self._refresh_rec_signs(s1, s2)

        # Unlock PLAN once all flown drones have landed; G1 keeps START locked until kits reloaded
        if self._mission_locked and (not self.launcher.running):
            d1_done = (not s1["armed"]) and (
                (not s1["had_flight"]) or s1["mission_status"] in ("LANDED", "ABORTED, LANDED") or s1["finished_at"] is not None
            )
            d2_done = (not s2["armed"]) and (
                (not s2["had_flight"]) or s2["mission_status"] in ("LANDED", "ABORTED, LANDED") or s2["finished_at"] is not None
            )
            any_flew = s1["had_flight"] or s2["had_flight"]
            if any_flew and d1_done and d2_done:
                if self.mission_stopped_wall is None:
                    self.mission_stopped_wall = time.time()
                    self._save_timer()
                self._mission_locked = False
                self._needs_kit_reload = True
                self.plan_page.set_locked(False)
                self.check_page.set_needs_kit_reload(True)
                self.fly_page.set_needs_kit_reload(True)
                self._post_event("LOCK", "Both drones landed — PLAN unlocked; START locked until KITS RELOADED")
        if self.hub.record.fleet and not (self._mission_locked or any_armed or self.launcher.running):
            self.hub.record.end_fleet()

    def _sign(self, lbl: QLabel, text: str, tone: str):
        theme.style(lbl, "badge", tone)
        if lbl.text() != text:
            lbl.setText(text)

    def _refresh_mode_badge(self):
        """REAL unless every drone we have heard has itself proved that it is a simulator."""
        real, sim, unproven = [], [], []
        for x in (1, 2):
            if self.hub.drones[x].last_heartbeat is None:
                continue
            if self.hub.is_proven_sim(x):
                sim.append(f"D{x}")
            elif is_local_127_endpoint(self.hub.ports.get(x) or ""):
                unproven.append(f"D{x}")
            else:
                real.append(f"D{x}")
        if real or unproven:
            t_tone, text = "real", []
            if real:
                text.append(f"REAL DRONE {' + '.join(real)}")
            if unproven:
                text.append(f"TREAT AS REAL DRONE {' + '.join(unproven)} (no simulator proof)")
            if sim:
                text.append(f"simulator {' + '.join(sim)}")
            text = "  |  ".join(text)
        elif sim:
            t_tone, text = "sim", f"SIMULATOR  {' + '.join(sim)}  -  NOT REAL"
        else:
            t_tone, text = "muted", "NO DRONE CONNECTED"
        self._sign(self.mode_badge, text, t_tone)
        theme.style(self._central, tone=t_tone)       # the same colour around the whole window

    def _refresh_rec_signs(self, s1: dict, s2: dict):
        red, green, grey = "alarm", "ready", "muted"

        def clock(sec):
            return "%02d:%02d" % divmod(int(sec), 60)

        rec = self.logger.recording_status()
        if rec["write_error"]:
            self._sign(self.lbl_data_rec, f"DATA NOT SAVED: {rec['write_error'][:40]}", red)
        elif rec["active"]:
            self._sign(self.lbl_data_rec, f"\u25cf DATA REC {clock(rec['elapsed_s'])} {fl.size_text(rec['bytes_written'])}", green)
        elif s1.get("link_ok") or s2.get("link_ok"):
            self._sign(self.lbl_data_rec, "DATA NOT SAVED", red)
        else:
            self._sign(self.lbl_data_rec, "DATA: NO DRONE", grey)

        for x, r in self.fly_page.recorders.items():
            st = r.status()
            if not st["enabled"]:
                sign = (f"VIDEO {x} OFF", grey)
            elif st["saving"]:
                sign = (f"\u25cf VIDEO REC {x} {clock(st['elapsed_s'])} {fl.size_text(st['bytes'])}"
                        + ("" if st["picture"] else " (NO PICTURE)"), green if st["picture"] else red)
            elif st["wanted"]:
                sign = (f"VIDEO {x} NOT SAVED: {st['why']}", red)
            elif not st["picture"]:
                sign = (f"VIDEO {x} NO PICTURE", red)
            else:
                sign = (f"VIDEO {x} not recording", grey)
            self._sign(self.lbl_video_rec[x], *sign)

        free_b, free_txt = fl.free_disk_space_text(rec["dir"])
        self._sign(self.lbl_free, f"FREE {free_txt}", red if free_b < 2 * 1024 ** 3 else grey)

    def armed_drones(self) -> list:
        """Drones that were ARMED in the last heartbeat we got, also if the link is lost now."""
        return [x for x in (1, 2) if self.hub.drones[x].armed]

    def closeEvent(self, event):
        flying = self.armed_drones()
        if flying and not self.force_close:
            ans = QMessageBox.critical(
                self, "DRONE IS ARMED",
                f"DRONE {' and '.join(map(str, flying))} is ARMED. Closing the GCS stops LAND / RETURN HOME commands "
                "and may start the drone's ground station failsafe.\n\nClose anyway?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if ans != QMessageBox.Yes:
                event.ignore()
                return
        self.ui_timer.stop()
        self.connect_page.timer.stop()
        self.plan_page.live_timer.stop()
        self.service_page.shutdown()
        self.single_flight_page.timer.stop()
        self.rtk_manager.disconnect()
        self.launcher.cancel()
        self.check_page.shutdown()
        self.fly_page.stop_video()
        self.hub.stop()
        self.logger.close()
        event.accept()


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="NIDAR Ground Station — Plan, Check, Fly, Report")
    ap.add_argument("--simulator", action="store_true",
                    help="Enable START MISSION (ONLY allowed when both ports are 127.0.0.1)")
    ap.add_argument("--share-kits", action="store_true",
                    help="a drone with left-over kits serves people of the other drone (simulators only)")
    ap.add_argument("--drone1", default="udpin:127.0.0.1:14600")
    ap.add_argument("--drone2", default="udpin:127.0.0.1:14610")
    ap.add_argument("--video1", type=int, default=5600, help="UDP H.264 video port for D1 (0 to disable)")
    ap.add_argument("--video2", type=int, default=5601, help="UDP H.264 video port for D2 (0 to disable)")
    ap.add_argument("--out", default="~/sim_test", help="directory to save generated plans")
    ap.add_argument("--log-dir", default="logs", help="directory for session logs and reports")
    ap.add_argument("--fullscreen", action="store_true")
    return ap.parse_args(argv)


def acquire_single_instance_lock(lock_path: str = None):
    """G9: Prevent running two copies of the GCS at once."""
    if lock_path is None:
        lock_path = os.environ.get("NIDAR_GCS_LOCK_PATH", DEFAULT_LOCK_PATH)
    fh = open(lock_path, "a+")
    try:
        fcntl.flock(fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        fh.close()
        return None
    fh.seek(0)
    fh.truncate()
    fh.write(f"{os.getpid()}\n")
    fh.flush()
    return fh


def main():
    args = parse_args()
    lock_fh = acquire_single_instance_lock()
    if lock_fh is None:
        print("ERROR: NIDAR GCS is already running (close the existing window first).",
              file=sys.stderr, flush=True)
        sys.exit(2)
    app = QApplication(sys.argv)
    theme.apply(app)
    win = GcsMainWindow(args)

    # Fix 7: Clean shutdown on Ctrl+C (SIGINT) / SIGTERM inside Qt event loop
    last_sig = [0.0]

    def _handle_sig(_signum, _frame):
        flying = win.armed_drones()
        if flying and time.monotonic() - last_sig[0] > 5.0:
            last_sig[0] = time.monotonic()
            print(f"DRONE {flying} IS ARMED: GCS stays open. Press Ctrl+C again within 5 s to close anyway.",
                  file=sys.stderr, flush=True)
            return
        win.force_close = True
        try:
            win.close()
        except Exception:
            pass
        app.quit()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)
    sig_timer = QTimer()
    sig_timer.timeout.connect(lambda: None)
    sig_timer.start(150)

    if args.fullscreen:
        win.showFullScreen()
    else:
        win.show()
    rc = 0
    try:
        rc = app.exec_()
    finally:
        sig_timer.stop()
        try:
            fcntl.flock(lock_fh.fileno(), fcntl.LOCK_UN)
            lock_fh.close()
        except Exception:
            pass
    os._exit(rc)


if __name__ == "__main__":
    main()
