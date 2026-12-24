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

import control_centre as cc
from gcs.check_page import CheckPage
from gcs.connect_page import ConnectPage
from gcs.drone_hub import SharedDroneHub, is_local_127_endpoint
from gcs.fly_page import FlyPage
from gcs.launcher import LAUNCH_DELAY_D2_S, MissionLauncher
from gcs import logic
from gcs.plan_page import PlanPage
from gcs.report_page import ReportPage
from gcs.rtk import RtkBaseManager
from gcs.service_page import ServicePage
from gcs.single_flight_page import SingleFlightPage

SETUP_TIMER_S = 5 * 60


class GcsMainWindow(QMainWindow):
    def __init__(self, args, d2_delay_s: float = LAUNCH_DELAY_D2_S, auto_start_hub: bool = True):
        super().__init__()
        self.args = args
        self.setWindowTitle("NIDAR Ground Station // Connect · Plan · Check · Fly · Report · Service")
        self.resize(1366, 768)
        self.setMinimumSize(1024, 680)
        self.setStyleSheet("""
            QMainWindow { background-color: #0b101b; }
            QLabel { color: #e2e8f0; font-family: 'DejaVu Sans', 'Ubuntu', sans-serif; }
            QTabWidget::pane { border: 1px solid #1f2937; background-color: #0b101b; }
            QTabBar::tab {
                background-color: #111827; color: #94a3b8;
                padding: 8px 28px; font-weight: bold; font-size: 12px;
                border: 1px solid #1f2937; border-bottom: none; margin-right: 3px;
            }
            QTabBar::tab:selected { background-color: #0284c7; color: #ffffff; }
        """)

        self._event_lock = threading.Lock()
        self._event_queue = []
        self.first_takeoff_monotonic = None  # kept alias for wall-clock mission start
        self.first_takeoff_wall = None
        self.setup_started_monotonic = None
        self._mission_locked = False
        self._needs_kit_reload = False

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
        self.launcher = MissionLauncher(
            self.hub, simulator_flag=bool(args.simulator), d2_delay_s=d2_delay_s
        )
        self.hub.set_cancel_launch_callback(self.launcher.cancel)
        self.rtk_manager = RtkBaseManager(self.hub)

        self._build_ui(args, ports)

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
        hdr.setStyleSheet(
            "QFrame#GlobalHeader { background-color: #111827; border: 1px solid #1f2937; border-radius: 6px; }"
        )
        hl = QHBoxLayout(hdr)
        hl.setContentsMargins(12, 6, 12, 6)
        hl.setSpacing(12)

        title = QLabel("NIDAR RESCUESWARM GCS")
        title.setStyleSheet("color: #f8fafc; font-weight: bold; font-size: 14px; letter-spacing: 0.5px;")
        hl.addWidget(title)

        sim_ok = bool(args.simulator) and is_local_127_endpoint(ports[1]) and is_local_127_endpoint(ports[2])
        mode_txt = "SIMULATOR (127.0.0.1)" if sim_ok else "PILOT LAUNCH ONLY"
        mode_col = "#f59e0b" if sim_ok else "#94a3b8"
        mode_badge = QLabel(mode_txt)
        mode_badge.setStyleSheet(
            f"background-color: #090d16; color: {mode_col}; border: 1px solid {mode_col}; "
            "border-radius: 4px; padding: 3px 9px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 10px; font-weight: bold;"
        )
        hl.addWidget(mode_badge)

        # 5-minute Setup Timer (starts when area file is loaded)
        self.lbl_setup_timer = QLabel("SETUP: 05:00  (load area to start)")
        self.lbl_setup_timer.setStyleSheet(
            "background-color: #090d16; color: #94a3b8; border: 1px solid #334155; "
            "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 12px; font-weight: bold;"
        )
        hl.addWidget(self.lbl_setup_timer)

        self.lbl_rtk_hdr = QLabel("RTK: NO BASE")
        self.lbl_rtk_hdr.setStyleSheet(
            "background-color: #090d16; color: #94a3b8; border: 1px solid #334155; "
            "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 11px; font-weight: bold;"
        )
        hl.addWidget(self.lbl_rtk_hdr)

        hl.addStretch(1)

        self.lbl_abort_state = QLabel("ABORT: READY")
        self.lbl_abort_state.setStyleSheet(
            "color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;"
        )
        hl.addWidget(self.lbl_abort_state)

        self.btn_abort = QPushButton("ABORT ALL / RETURN HOME")
        self.btn_abort.setMinimumHeight(34)
        self.btn_abort.setStyleSheet(
            "QPushButton { background-color: #b91c1c; color: #ffffff; border: 2px solid #ef4444; "
            "border-radius: 6px; padding: 5px 16px; font-weight: bold; font-size: 12px; }"
            "QPushButton:hover { background-color: #dc2626; }"
        )
        self.btn_abort.clicked.connect(self._on_abort_clicked)
        hl.addWidget(self.btn_abort)
        root.addWidget(hdr)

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

        self.tabs.addTab(self.connect_page, "CONNECT")
        self.tabs.addTab(self.plan_page, "PLAN")
        self.tabs.addTab(self.check_page, "CHECK")
        self.tabs.addTab(self.fly_page, "FLY")
        self.tabs.addTab(self.report_page, "REPORT")
        self.tabs.addTab(self.service_page, "SERVICE")
        self.tabs.addTab(self.single_flight_page, "SINGLE FLIGHT")
        root.addWidget(self.tabs, stretch=1)

        self.setCentralWidget(central)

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
            if was_none:
                self._post_event("TIMER", f"Mission timer started on D{drone_id} take-off")

    def _on_area_loaded(self, path: str):
        self.setup_started_monotonic = time.monotonic()
        self._post_event("SETUP", f"5-minute setup timer started ({os.path.basename(path)})")

    def _on_plans_updated(self, plans: dict, _infos: dict, settings):
        self.check_page.set_plan_targets(settings.alt1, settings.alt2, settings.speed)
        self.fly_page.set_plans(plans)
        self.hub.set_expected_plans(plans)
        self.launcher.d1_search_alt_m = float(settings.alt1)
        if self.plan_page.home1 and self.plan_page.home2:
            self.launcher.pads = {1: self.plan_page.home1, 2: self.plan_page.home2}
            self.hub.pads = {1: self.plan_page.home1, 2: self.plan_page.home2}
        if self.plan_page.wait_points:
            self.hub.pad_wait_points = dict(self.plan_page.wait_points)

    def _on_mission_started(self):
        # G6: Clear all lists/timers/report state from any previous flight
        self.hub.reset_for_new_flight()
        self.first_takeoff_wall = None
        self.first_takeoff_monotonic = None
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
                self.lbl_setup_timer.setStyleSheet(
                    "background-color: #090d16; color: #34d399; border: 1px solid #10b981; "
                    "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; "
                    "font-size: 12px; font-weight: bold;"
                )
            elif rem > 0:
                mm, ss = int(rem) // 60, int(rem) % 60
                self.lbl_setup_timer.setText(f"SETUP: {mm:02d}:{ss:02d}  (< 1m)")
                self.lbl_setup_timer.setStyleSheet(
                    "background-color: #451a03; color: #fbbf24; border: 1px solid #f59e0b; "
                    "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; "
                    "font-size: 12px; font-weight: bold;"
                )
            else:
                over = abs(int(rem))
                mm, ss = over // 60, over % 60
                self.lbl_setup_timer.setText(f"SETUP: OVER +{mm:02d}:{ss:02d}")
                self.lbl_setup_timer.setStyleSheet(
                    "background-color: #450a0a; color: #fca5a5; border: 1px solid #ef4444; "
                    "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; "
                    "font-size: 12px; font-weight: bold;"
                )

        # Shared telemetry snapshots -> ALL pages stay updated even while hidden
        s1 = self.hub.drones[1].snapshot()
        s2 = self.hub.drones[2].snapshot()
        surv_rows = self.hub.survivors.snapshot()
        kit_events = self.hub.survivors.kits_snapshot()

        if s1["abort_triggered"] or s2["abort_triggered"]:
            self.lbl_abort_state.setText(
                f"ABORT: D1 {s1['abort_status']} | D2 {s2['abort_status']}"
            )
            self.lbl_abort_state.setStyleSheet(
                "color: #fca5a5; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;"
            )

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
            self.lbl_rtk_hdr.setStyleSheet("background-color: #064e3b; color: #6ee7b7; border: 1px solid #10b981; border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")
        elif rst == "CORRECTIONS LOST":
            self.lbl_rtk_hdr.setText("RTK: CORRECTIONS LOST")
            self.lbl_rtk_hdr.setStyleSheet("background-color: #450a0a; color: #fca5a5; border: 1px solid #ef4444; border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")
        elif rst == "SURVEYING":
            acc_t = f" {rs['base_acc_m']:.1f}m" if rs["base_acc_m"] is not None else ""
            self.lbl_rtk_hdr.setText(f"RTK: SURVEY{acc_t}")
            self.lbl_rtk_hdr.setStyleSheet("background-color: #451a03; color: #fbbf24; border: 1px solid #f59e0b; border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")
        else:
            self.lbl_rtk_hdr.setText("RTK: NO BASE")
            self.lbl_rtk_hdr.setStyleSheet("background-color: #090d16; color: #94a3b8; border: 1px solid #334155; border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px; font-weight: bold;")
        self.fly_page.refresh_ui(s1, s2, surv_rows, kit_events, self.first_takeoff_wall)
        self.report_page.refresh_ui(s1, s2, surv_rows, kit_events, self.first_takeoff_wall)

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
                self._mission_locked = False
                self._needs_kit_reload = True
                self.plan_page.set_locked(False)
                self.check_page.set_needs_kit_reload(True)
                self.fly_page.set_needs_kit_reload(True)
                self._post_event("LOCK", "Both drones landed — PLAN unlocked; START locked until KITS RELOADED")

    def closeEvent(self, event):
        self.ui_timer.stop()
        self.connect_page.timer.stop()
        self.plan_page.live_timer.stop()
        self.service_page.timer.stop()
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
    win = GcsMainWindow(args)

    # Fix 7: Clean shutdown on Ctrl+C (SIGINT) / SIGTERM inside Qt event loop
    def _handle_sig(_signum, _frame):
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
