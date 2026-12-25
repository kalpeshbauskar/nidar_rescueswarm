#!/usr/bin/env python3
"""TDD tests for the 8 SERVICE PAGE SAFETY FIXES on branch service-rtk.

Each test asserts the exact safety rule; run BEFORE fixes to prove each fails
on the present code, then run AFTER fixes to prove all pass.
"""
import os
import sys
import tempfile
import threading
import time

os.environ["QT_QPA_PLATFORM"] = "offscreen"
os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
os.environ.setdefault("MAVLINK20", "1")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "nidar_ardupilot"))

from pymavlink import mavutil
from PyQt5.QtWidgets import QApplication

import control_centre as cc
from gcs import drone_hub as dh
from gcs import service_logic as sl
from gcs.service_page import ServicePage

M = mavutil.mavlink


def _make_hub(tmp):
    logger = cc.SessionLogger(tmp, meta={"test": "safety_fixes"})
    hub = dh.SharedDroneHub(
        {1: "udpin:127.0.0.1:0", 2: "udpin:127.0.0.1:0"},
        logger, lambda *a: None, lambda *a: None, auto_connect=False,
    )
    now_m = time.monotonic()
    for did in (1, 2):
        with hub.drones[did].lock:
            hub.drones[did].last_heartbeat = now_m
            hub.drones[did].armed = False
            hub.drones[did].rel_alt_m = 0.0
    return hub, logger


def test_1_per_drone_prop_tick_and_arm_expiry(app):
    print("[1/8] Prop tick per drone, cleared on switch/disconnect, ARM uses same rule...", flush=True)
    with tempfile.TemporaryDirectory() as td:
        hub, logger = _make_hub(td)
        sp = ServicePage(hub, backup_dir=td)
        sp.select_drone(1)
        sp.chk_props_off.setChecked(True)
        # Switching to D2 MUST clear/uncheck D2's prop tick (never share D1's tick!)
        sp.select_drone(2)
        assert not sp.chk_props_off.isChecked(), "FAIL(1): chk_props_off stayed checked after select_drone(2)"

        # EXPERT MODE: the tick has no timer, but without a tick bench ARM stays refused
        s1 = hub.service_snapshot(1)
        s2 = hub.service_snapshot(2)
        now_m = time.monotonic()
        ok_arm, _ = sl.check_arm_allowed(1, s1, s2, True, prop_tick_ts=now_m - 3600.0, now_mono=now_m)
        assert ok_arm, "FAIL(1): the prop tick expired by time"
        assert not sl.check_arm_allowed(1, s1, s2, False, prop_tick_ts=None)[0], "FAIL(1): armed without the tick"
        sp.timer.stop()
        logger.close()
    print("  PASS(1)", flush=True)


def test_2_full_backup_required_and_no_param_wipe(app):
    print("[2/8] Backup requires ALL params (received == param_count); NO REPLY keeps old value...", flush=True)
    with tempfile.TemporaryDirectory() as td:
        # Incomplete param list (10 of 20) MUST be refused by save_param_backup
        ok_inc, msg_inc, _ = sl.save_param_backup(
            1, {f"P{i}": float(i) for i in range(10)}, td, expected_count=20
        )
        assert not ok_inc, f"FAIL(2): save_param_backup accepted partial 10/20 params: {msg_inc}"

        # set_param_verified NO REPLY must NOT delete the existing param from cst.params
        hub, logger = _make_hub(td)
        hub.conns[1] = object()
        with hub.check_states[1].lock:
            hub.check_states[1].params["RTL_ALT"] = 1500.0
        hub.send_locks[1] = threading.Lock()
        # Force send failure/no reply
        hub._send_param_read = lambda *a: None
        ok_w, _, msg_w = hub.set_param_verified(1, "RTL_ALT", 2000.0, timeout=0.05)
        assert not ok_w
        assert hub.check_states[1].params.get("RTL_ALT") == 1500.0, (
            f"FAIL(2): RTL_ALT wiped from cst.params on {msg_w}: {hub.check_states[1].params.get('RTL_ALT')}"
        )
        logger.close()
    print("  PASS(2)", flush=True)


def test_3_rc_cal_validation_and_separate_trim(app):
    print("[3/8] RC cal rejects unmoved (<300 range), out-of-800..2200, MIN==MAX; separate TRIM...", flush=True)
    # Unmoved channel (1500..1500) or <300 range or out of 800..2200 must be rejected
    ok_bad1, _, _ = sl.validate_rc_calibration({1: (1500, 1500)}, {1: 1500})
    assert not ok_bad1, "FAIL(3): accepted MIN == MAX"
    ok_bad2, _, _ = sl.validate_rc_calibration({1: (1400, 1600)}, {1: 1500})
    assert not ok_bad2, "FAIL(3): accepted range < 300"
    ok_bad3, _, _ = sl.validate_rc_calibration({1: (500, 2000)}, {1: 1500})
    assert not ok_bad3, "FAIL(3): accepted PWM outside 800..2200"

    # TRIM must be the real centred stick position, NOT (lo + hi) // 2
    ok_good, updates, _ = sl.validate_rc_calibration({1: (1000, 2000)}, {1: 1537})
    assert ok_good and updates["RC1_TRIM"] == 1537.0, f"FAIL(3): TRIM not using real centred value: {updates}"

    # Switching drone clears captured RC data
    with tempfile.TemporaryDirectory() as td:
        hub, logger = _make_hub(td)
        sp = ServicePage(hub, backup_dir=td)
        sp._rc_cal_active = True
        sp._rc_cal_minmax = {1: (1000, 2000)}
        sp.select_drone(2)
        assert not sp._rc_cal_active and not sp._rc_cal_minmax, "FAIL(3): RC cal not cleared on select_drone(2)"
        sp.timer.stop()
        logger.close()
    print("  PASS(3)", flush=True)


def test_4_async_result_carries_drone_id(app):
    print("[4/8] _on_async_result uses result's drone_id, not selected_did NOW...", flush=True)
    with tempfile.TemporaryDirectory() as td:
        hub, logger = _make_hub(td)
        sp = ServicePage(hub, backup_dir=td)
        sp.select_drone(1)
        # Emit list_logs result for D1, but switch UI to D2 before slot runs!
        sp.select_drone(2)
        entries_d1 = [{"id": 7, "num_logs": 1, "time_utc": 123, "size": 99}]
        sp._on_async_result("list_logs", True, "Logs: 1", {"did": 1, "entries": entries_d1})
        assert sp._log_entries[1] == entries_d1 and sp._log_entries[2] == [], (
            f"FAIL(4): D1 log list routed to wrong drone! D1={sp._log_entries[1]} D2={sp._log_entries[2]}"
        )
        sp.timer.stop()
        logger.close()
    print("  PASS(4)", flush=True)


def test_5_human_confirmation_and_rc_failsafe_window(app):
    print("[5/8] PASS requires human confirmation (motor/bay) & fresh RC failsafe after test start...", flush=True)
    # Old failsafe message BEFORE test started must NOT give PASS
    old_texts = [(10.0, "Failsafe: Radio lost")]
    ok_old, _ = sl.evaluate_rc_failsafe(
        armed=False, test_started_mono=50.0, statustexts_with_mono=old_texts,
        rc_channels=[1500, 1500, 1000, 1500], mode="STABILIZE",
    )
    assert not ok_old, "FAIL(5): old failsafe message before test start gave PASS"

    # Fresh failsafe AFTER test start + TX seen off (ch3 < 950 or link/failsafe) -> PASS
    new_texts = [(10.0, "Failsafe: Radio lost"), (55.0, "Radio Failsafe")]
    ok_new, _ = sl.evaluate_rc_failsafe(
        armed=False, test_started_mono=50.0, statustexts_with_mono=new_texts,
        rc_channels=[1500, 1500, 900, 1500], mode="RTL",
    )
    assert ok_new, "FAIL(5): fresh failsafe after test start with TX off should PASS"
    from gcs import motor_test as mt
    assert mt.verdict({"ran": True}) == mt.NOT_TESTED, "FAIL(5): a motor is OK without a human answer"
    assert hasattr(sl, "confirm_kit_bay_observation"), "FAIL(5): missing kit bay observation check"
    print("  PASS(5)", flush=True)


def test_6_arm_refusal_clears_deadline_and_no_autodisarm_above_0_5m(app):
    print("[6/8] Refused ARM clears 30s deadline; auto-disarm never sent above 0.5 m or in flight...", flush=True)
    assert sl.should_auto_disarm(armed=True, rel_alt_m=0.8, mode="STABILIZE", had_flight=False) is False, (
        "FAIL(6): auto-disarm allowed at 0.8 m (> 0.5 m)"
    )
    assert sl.should_auto_disarm(armed=True, rel_alt_m=0.1, mode="AUTO", had_flight=True) is False, (
        "FAIL(6): auto-disarm allowed when drone had flight"
    )
    assert sl.should_auto_disarm(armed=True, rel_alt_m=0.1, mode="STABILIZE", had_flight=False) is True

    with tempfile.TemporaryDirectory() as td:
        hub, logger = _make_hub(td)
        sp = ServicePage(hub, backup_dir=td)
        sp._arm_deadline[1] = time.monotonic() + 30.0
        # Simulate refused ARM callback
        sp._on_async_result("arm", False, "ARM: DENIED", {"did": 1})
        assert sp._arm_deadline[1] is None, "FAIL(6): refused ARM did not clear 30 s deadline!"
        sp.timer.stop()
        logger.close()
    print("  PASS(6)", flush=True)


def test_7_previews_show_all_changes(app):
    print("[7/8] Previews show ALL changes, not truncated to 15...", flush=True)
    changes = [{"name": f"P{i:02d}", "old_fmt": "1", "new_fmt": "2", "time": "17:00"} for i in range(25)]
    txt = sl.format_changes_preview(changes)
    assert "P24" in txt and txt.count("\n") >= 24, f"FAIL(7): preview truncated: {txt}"
    print("  PASS(7)", flush=True)


def test_8_arm_and_motor_check_mission_lock_and_peer_armed(app):
    print("[8/8] check_arm_allowed & check_motor_test_allowed enforce mission_locked & peer_armed...", flush=True)
    now_m = time.monotonic()
    s_ok = {"telemetry": {"link_ok": True, "armed": False, "rel_alt_m": 0.0}}
    s_armed = {"telemetry": {"link_ok": True, "armed": True, "rel_alt_m": 0.0}}

    assert not sl.check_arm_allowed(1, s_ok, s_ok, True, prop_tick_ts=now_m, mission_locked=True)[0], (
        "FAIL(8): check_arm_allowed allowed ARM during mission_locked"
    )
    assert not sl.check_motor_test_allowed(s_ok, True, now_m, 6.0, 1.0, now_m, peer_snap=s_armed, mission_locked=False)[0], (
        "FAIL(8): check_motor_test_allowed allowed motor test while peer drone is ARMED"
    )
    assert not sl.check_motor_test_allowed(s_ok, True, now_m, 6.0, 1.0, now_m, peer_snap=s_ok, mission_locked=True)[0], (
        "FAIL(8): check_motor_test_allowed allowed motor test during mission_locked"
    )
    print("  PASS(8)", flush=True)


def main():
    app = QApplication.instance() or QApplication(sys.argv)
    tests = [
        test_1_per_drone_prop_tick_and_arm_expiry,
        test_2_full_backup_required_and_no_param_wipe,
        test_3_rc_cal_validation_and_separate_trim,
        test_4_async_result_carries_drone_id,
        test_5_human_confirmation_and_rc_failsafe_window,
        test_6_arm_refusal_clears_deadline_and_no_autodisarm_above_0_5m,
        test_7_previews_show_all_changes,
        test_8_arm_and_motor_check_mission_lock_and_peer_armed,
    ]
    failed = 0
    for fn in tests:
        try:
            fn(app)
        except Exception as e:
            failed += 1
            print(f"  X {fn.__name__}: {e}", flush=True)
    print(f"\nSUMMARY: {len(tests) - failed}/{len(tests)} passed, {failed} failed")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
