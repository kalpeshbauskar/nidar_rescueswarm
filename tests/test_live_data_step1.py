#!/usr/bin/env python3
"""STEP 1 tests: battery cell safety, per-message staleness, vibration 30/60,
motor channels 33-36, HDOP unitless, grouped CHECK page, mission timer persistence,
REC indicator, and screenshots."""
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

import control_centre as cc
from gcs import flight_logic as fl
from gcs import logic
from gcs import main as gcs_main
from gcs.check_page import CheckPage
from gcs.drone_hub import SharedDroneHub

ART_DIR = "/home/aastha/.gemini/antigravity/brain/8523b543-b3d9-4bae-8495-f6a9753f2d76"


def test_battery_and_flight_time():
    # Resting 6S < 24.0 V -> BATTERY NOT FULL even when % == 100!
    ev = fl.evaluate_battery_safety(
        voltage_v=23.4, pct=100, cells=6, armed=False,
        min_voltage_v=None, batt_low_volt_param=21.0, batt_ok_fresh=True,
    )
    assert ev["status"] == fl.STATUS_ACT and ev["not_full_block"] is True
    assert "BATTERY NOT FULL" in ev["label"] and ev["disagree"] is True, ev

    # Full 6S >= 24.0 V -> GOOD
    ev_ok = fl.evaluate_battery_safety(
        voltage_v=25.1, pct=98, cells=6, armed=False,
        min_voltage_v=None, batt_low_volt_param=21.0, batt_ok_fresh=True,
    )
    assert ev_ok["status"] == fl.STATUS_GOOD and not ev_ok["not_full_block"], ev_ok

    # Flight time left: returns '--' until airborne >= 5s & current > 1A, then takes LOWER estimate
    t_none, lbl_none = fl.estimate_flight_time_left_s(
        armed=True, had_flight=True, airborne_s=2.0,
        battery_v=24.0, avg_current_a=20.0, batt_pct=90, batt_capacity_mah=22000,
    )
    assert t_none is None and lbl_none == "--"
    t_est, lbl_est = fl.estimate_flight_time_left_s(
        armed=True, had_flight=True, airborne_s=60.0,
        battery_v=23.8, avg_current_a=25.0, batt_pct=85, batt_capacity_mah=22000,
        mah_used=1500.0, dist_home_m=100.0, cruise_speed_ms=5.0, flight_elapsed_s=60.0,
    )
    assert t_est is not None and "estimate" in lbl_est, (t_est, lbl_est)
    print("PASS test_battery_and_flight_time", flush=True)


def test_staleness_vib_motors_and_grouped_check():
    now = 1000.0
    ts = {"heartbeat": now - 0.5, "position": now - 2.0, "gps_raw": now - 2.0, "home": now - 500.0}
    assert fl.is_msg_fresh(ts, "heartbeat", now, True) is True
    assert fl.is_msg_fresh(ts, "position", now, True) is False     # > 1.5 s
    assert fl.is_msg_fresh(ts, "gps_raw", now, True) is True       # <= 4.0 s
    assert fl.is_msg_fresh(ts, "home", now, True) is True          # valid until link lost
    assert fl.is_msg_fresh(ts, "home", now, False) is False

    # Vibration 30 / 60 & new clipping
    assert fl.evaluate_vibration((10, 12, 14, 0, 0, 0), (0, 0, 0), True)["status"] == fl.STATUS_GOOD
    assert fl.evaluate_vibration((31, 10, 10, 0, 0, 0), (0, 0, 0), True)["status"] == fl.STATUS_WATCH
    assert fl.evaluate_vibration((10, 10, 61, 0, 0, 0), (0, 0, 0), True)["status"] == fl.STATUS_ACT
    v_clip = fl.evaluate_vibration((10, 10, 10, 1, 0, 0), (0, 0, 0), True)
    assert v_clip["status"] == fl.STATUS_WATCH and v_clip["new_clip"] is True

    # Motor channels from SERVOn_FUNCTION 33..36 (e.g. channels 5..8!)
    params = {"SERVO5_FUNCTION": 33, "SERVO6_FUNCTION": 34, "SERVO7_FUNCTION": 35, "SERVO8_FUNCTION": 36}
    assert fl.find_motor_channels(params) == [5, 6, 7, 8]
    mb_turn = fl.evaluate_motor_balance([1000, 1000, 1000, 1000, 1500, 1700, 1500, 1700], [5, 6, 7, 8], 200.0, 1.5, True)
    assert mb_turn["status"] == fl.STATUS_GOOD   # not sustained >= 4 s
    mb_warn = fl.evaluate_motor_balance([1000, 1000, 1000, 1000, 1500, 1700, 1500, 1700], [5, 6, 7, 8], 200.0, 5.0, True)
    assert mb_warn["status"] == fl.STATUS_WATCH

    # Grouped CHECK: FS_GCS_ENABLE=0 -> red on a real drone; HDOP unitless; SYS_STATUS pre-arm
    ss = {
        "telemetry": {"link_ok": True, "armed": False, "gps_fix": "3D FIX", "gps_fix_num": 3, "satellites": 12,
                      "battery_v": 25.1, "battery_pct": 99, "mode": "GUIDED"},
        "params": {"GPS_HDOP_GOOD": 140.0, "FS_EKF_THRESH": 0.8, "FS_THR_ENABLE": 1.0,
                   "BATT_FS_LOW_ACT": 2.0, "FS_GCS_ENABLE": 0.0, "BATT_LOW_VOLT": 21.0},
        "msg_ts": {k: now for k in ("heartbeat", "gps_raw", "ekf", "home", "sys_status", "vibration", "battery", "rc")},
        "hdop": 1.15, "ekf_vel_var": 0.1, "ekf_pos_var": 0.1, "ekf_compass_var": 0.1,
        "home_lat": -35.3625, "home_lon": 149.1652,
        "sensors_present": 0x1080002F, "sensors_enabled": 0x1080002F, "sensors_health": 0x1080002F,
        "vibration": (5, 5, 5, 0, 0, 0), "baseline_clips": (0, 0, 0),
        "rc_channels": [1500, 1500, 1000, 1500], "prearm_messages": [], "cell_voltages": [],
    }
    _ok, groups = fl.evaluate_grouped_checks(
        1, service_snap=ss, legacy_checks=[], cells=6, is_simulator=False,
        rec_status={"active": True, "write_error": None}, now_mono=now,
    )
    flat = {k: (st, det) for _g, rows in groups for k, _lbl, st, det in rows}
    assert flat["saf_gcsfs"][0] == fl.STATUS_ACT and "GCS failsafe is OFF" in flat["saf_gcsfs"][1]
    assert " m" not in flat["pos_hdop"][1]   # HDOP has no unit!
    assert flat["pa_sys"][0] == fl.STATUS_GOOD
    print("PASS test_staleness_vib_motors_and_grouped_check", flush=True)


def test_mission_timer_rec_and_screenshots(app):
    td = tempfile.mkdtemp(prefix="step1_")
    p_timer = os.path.join(td, "mt.json")
    fl.save_mission_timer_state({"mission_started_wall": time.time() - 60.0, "flight_sig": "f1"}, path=p_timer)
    # Disarmed -> MUST NOT restore old flight!
    assert fl.load_mission_timer_state_if_active(False, "f1", path=p_timer) is None
    # Armed + same flight -> restores!
    assert fl.load_mission_timer_state_if_active(True, "f1", path=p_timer) is not None
    # Armed + different flight -> MUST NOT restore!
    assert fl.load_mission_timer_state_if_active(True, "f2", path=p_timer) is None

    # REC status & write failure
    lg = cc.SessionLogger(td, {})
    lg.log_message("INFO", "started")
    st_ok = lg.recording_status()
    assert st_ok["active"] is True and st_ok["write_error"] is None
    lg._f_msg.close()  # force write error
    lg.log_message("INFO", "will fail")
    st_err = lg.recording_status()
    assert st_err["write_error"] is not None
    lg.close()

    # Screenshot CheckPage + MainWindow Header at 1366x768
    args = gcs_main.parse_args(["--simulator", "--video1", "0", "--video2", "0", "--log-dir", td])
    win = gcs_main.GcsMainWindow(args, auto_start_hub=False)
    win.resize(1366, 768)
    win.show()
    win._on_mission_started()
    win._refresh_all()
    QApplication.processEvents()
    # ABORT button must be fully visible inside 1366 px header and setup timer hidden after START!
    assert win.btn_abort.isVisible() and win.btn_abort.geometry().right() <= 1366, win.btn_abort.geometry()
    assert not win.lbl_setup_timer.isVisible()
    win.grab().save(os.path.join(ART_DIR, "step1_header_1366x768.png"))

    win.tabs.setCurrentWidget(win.check_page)
    win.check_page.refresh_ui()
    QApplication.processEvents()
    win.grab().save(os.path.join(ART_DIR, "step1_check_grouped.png"))
    win.close()
    print("PASS test_mission_timer_rec_and_screenshots", flush=True)


def main():
    app = QApplication.instance() or QApplication(sys.argv)
    test_battery_and_flight_time()
    test_staleness_vib_motors_and_grouped_check()
    test_mission_timer_rec_and_screenshots(app)
    print("ALL STEP 1 LIVE-DATA TESTS PASSED", flush=True)


if __name__ == "__main__":
    main()
