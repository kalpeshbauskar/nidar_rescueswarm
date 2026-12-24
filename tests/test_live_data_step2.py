#!/usr/bin/env python3
"""STEP 2 tests: LiveTelemetryPanel, FAILSAFE BANNER (real mode & NO REACTION),
all Pre-Arm messages, FLY & SINGLE FLIGHT layouts at 1366x768 and 1920x1080
with video enabled, and screenshots."""
import os
import sys
import tempfile
import time

os.environ["MAVLINK20"] = "1"
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from PyQt5.QtWidgets import QApplication

from gcs import flight_logic as fl
from gcs import main as gcs_main

ART_DIR = "/home/aastha/.gemini/antigravity/brain/8523b543-b3d9-4bae-8495-f6a9753f2d76"


def test_all_failsafes_and_prearm_messages():
    now = 1000.0
    for txt, exp_what in (
        ("Battery Failsafe", "LOW BATTERY FAILSAFE"),
        ("Radio Failsafe", "LOST RADIO FAILSAFE"),
        ("GCS Failsafe", "LOST GCS FAILSAFE"),
        ("Fence Breach", "FENCE BREACH FAILSAFE"),
        ("EKF Failsafe", "EKF / GPS TROUBLE FAILSAFE"),
    ):
        # Reacted -> RTL
        r_ok = fl.classify_failsafe_banner(
            did=1, real_mode="RTL", armed=True,
            statustexts_mono=[(now - 1.0, txt)], proximity_alert=None, now_mono=now,
        )
        assert r_ok and r_ok["what"] == exp_what and "Drone in RTL" in r_ok["doing"], r_ok

        # Did NOT react (still in GUIDED while armed) -> NO REACTION - PILOT TAKE OVER
        r_no = fl.classify_failsafe_banner(
            did=1, real_mode="GUIDED", armed=True,
            statustexts_mono=[(now - 1.0, txt)], proximity_alert=None, now_mono=now,
        )
        assert r_no and "NO REACTION - PILOT TAKE OVER" in r_no["doing"], r_no

    # Drones too close
    r_px = fl.classify_failsafe_banner(
        did=1, real_mode="AUTO", armed=True, statustexts_mono=[], proximity_alert=(8.5, 1.2), now_mono=now,
    )
    assert r_px and "DRONES TOO CLOSE" in r_px["what"], r_px

    # Every Pre-Arm message category translates cleanly
    for raw in (
        "PreArm: Compass not calibrated",
        "PreArm: GPS HDOP 2.8 > 1.4",
        "PreArm: Accelerometers not healthy",
        "PreArm: Barometer not healthy",
        "PreArm: Battery 1 low voltage",
        "PreArm: Fence breach",
        "PreArm: RC not calibrated",
        "PreArm: Safety switch engaged",
        "PreArm: Logging failed",
        "PreArm: EKF3 waiting for GPS",
    ):
        plain, todo = fl.translate_prearm_message(raw)
        assert plain and todo and plain != raw, (raw, plain, todo)
    print("PASS test_all_failsafes_and_prearm_messages", flush=True)


def test_layouts_with_video_and_screenshots(app):
    td = tempfile.mkdtemp(prefix="step2_")
    for w_px, h_px in ((1366, 768), (1920, 1080)):
        args = gcs_main.parse_args([
            "--simulator", "--video1", "5600", "--video2", "5601", "--log-dir", td,
        ])
        win = gcs_main.GcsMainWindow(args, auto_start_hub=False)
        win.resize(w_px, h_px)
        win.show()

        # Switch to FLY and verify map is largest item & ABORT fits inside window width
        win.tabs.setCurrentWidget(win.fly_page)
        win._refresh_all()
        QApplication.processEvents()
        assert win.btn_abort.isVisible() and win.btn_abort.geometry().right() <= w_px
        map_area = win.fly_page.map_widget.width() * win.fly_page.map_widget.height()
        tabs_area = win.fly_page._bottom_tabs.width() * win.fly_page._bottom_tabs.height()
        assert map_area > tabs_area, (map_area, tabs_area)

        if w_px == 1366:
            win.grab().save(os.path.join(ART_DIR, "step2_fly_1366x768.png"))

            # Inject a failsafe STATUSTEXT and confirm banner stays visible until confirmed
            with win.hub._service_lock[1]:
                win.hub.service_data[1]["statustexts_mono"].append((time.monotonic() - 1.5, "Battery Failsafe"))
            with win.hub.drones[1].lock:
                win.hub.drones[1].armed = True
                win.hub.drones[1].mode = "GUIDED"
                win.hub.drones[1].last_heartbeat = time.monotonic()
            win._refresh_all()
            QApplication.processEvents()
            assert win.failsafe_frame.isVisible()
            assert "NO REACTION - PILOT TAKE OVER" in win.lbl_failsafe_banner.text()
            win.grab().save(os.path.join(ART_DIR, "step2_failsafe_banner.png"))

            win.btn_failsafe_confirm.click()
            QApplication.processEvents()
            assert not win.failsafe_frame.isVisible()

            # Single Flight tab with LiveTelemetryPanel
            win.tabs.setCurrentWidget(win.single_flight_page)
            win.single_flight_page.refresh_ui()
            QApplication.processEvents()
            win.grab().save(os.path.join(ART_DIR, "step2_single_flight_1366x768.png"))

        win.force_close = True      # this test may close with an armed fake drone
        win.close()
    print("PASS test_layouts_with_video_and_screenshots (1366x768 & 1920x1080)", flush=True)


def main():
    app = QApplication.instance() or QApplication(sys.argv)
    test_all_failsafes_and_prearm_messages()
    test_layouts_with_video_and_screenshots(app)
    print("ALL STEP 2 LIVE-DATA TESTS PASSED", flush=True)


if __name__ == "__main__":
    main()
