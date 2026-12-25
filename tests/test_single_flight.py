#!/usr/bin/env python3
"""Tests for SINGLE DRONE FLIGHT page, USB vs HM30 detection, locks, fallbacks,
PILOT HAS CONTROL vs FAILSAFE, sound alarm, 30s auto-disarm isolation, and screenshots."""
import os
import sys
import tempfile
import threading
import time
import types

os.environ["MAVLINK20"] = "1"
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "tests"))

from PyQt5.QtWidgets import QApplication

from fake_copter import FakeCopter
import control_centre as cc
from gcs import logic
from gcs import service_logic as sl
from gcs import single_flight_logic as sfl
from nidar_ardupilot import nidar_core as nc
from gcs.connect_page import ConnectPage, DroneConnectCard
from gcs.drone_hub import SharedDroneHub
from gcs.service_page import ServicePage
from gcs.single_flight_page import SingleFlightPage

ART_DIR = "/home/aastha/.gemini/antigravity/brain/8523b543-b3d9-4bae-8495-f6a9753f2d76"


def _base_lock_kwargs(now_mono=1000.0):
    today = sfl.now_timestamp_str()[:10]
    ts = f"{today} 10:00:00"
    cs = sfl.DroneConfirmationState(
        sticks_ts=ts,
        loiter_ts=ts,
        conn_epoch=1,
    )
    params = {"FENCE_ENABLE": 1.0, "FS_THR_ENABLE": 1.0, "BATT_FS_LOW_ACT": 2.0, "RTL_ALT": 1500.0,
              "ARMING_CHECK": 1.0, "FS_GCS_ENABLE": 1.0, "SYSID_MYGCS": 254.0}
    return dict(
        did=1,
        is_simulator=False,
        link_ok=True,
        identity_error="",
        medium="radio",
        hm30_confirmed=True,
        usb_looks_like_fc=False,
        continuous_link_s=65.0,
        rc_channels=[1500, 1500, 1000, 1500, 1500],
        rc_failsafe_active=False,
        conf_state=cs,
        gps_fix="3D FIX",
        satellites=12,
        prearm_messages=[],
        battery_pct=92.0,
        params=dict(params),
        backup_ts_str=ts,
        backup_full=True,
        backup_params=dict(params),
        other_link_ok=False,
        other_armed=False,
        battery_v=25.0,
        prearm_ok=True,
        today_str=today,
        now_mono=now_mono,
    )


def test_usb_vs_hm30_detection():
    # HM30 ground unit on /dev/ttyUSB0 (CP210x / FTDI)
    d_hm = logic.detect_usb_device_kind("/dev/ttyUSB0", "CP2102 USB to UART Bridge", "USB VID:PID=10C4:EA60")
    assert not d_hm["looks_like_fc"] and d_hm["kind"] != "flight_controller_usb", d_hm
    assert logic.classify_connection("/dev/ttyUSB0", "CP2102 USB to UART Bridge", "USB VID:PID=10C4:EA60", hm30_confirmed=True) == "radio"
    assert logic.is_usb_connection("/dev/ttyUSB0", "CP2102 USB to UART Bridge", "USB VID:PID=10C4:EA60", hm30_confirmed=False) is True
    assert logic.is_usb_connection("/dev/ttyUSB0", "CP2102 USB to UART Bridge", "USB VID:PID=10C4:EA60", hm30_confirmed=True) is False

    # Pixhawk / CubeOrange FC on /dev/ttyACM0
    d_fc = logic.detect_usb_device_kind("/dev/ttyACM0", "CubeOrange mavlink", "USB VID:PID=2DAE:1016")
    assert d_fc["looks_like_fc"] is True and d_fc["kind"] == "flight_controller_usb", d_fc
    assert logic.classify_connection("/dev/ttyACM0", "CubeOrange mavlink", "USB VID:PID=2DAE:1016", hm30_confirmed=True) == "USB"
    assert logic.is_usb_connection("/dev/ttyACM0", "CubeOrange mavlink", "USB VID:PID=2DAE:1016", hm30_confirmed=True) is True

    # DroneConnectCard refuses HM30 checkbox when looks_like_fc is True
    card = DroneConnectCard(1, "#38bdf8", "/dev/ttyACM0")
    card.chk_hm30.setChecked(True)
    card.update_status({
        "port": "/dev/ttyACM0", "connected_requested": True, "link_ok": True,
        "medium": "USB", "usb_looks_like_fc": True, "usb_detect_reason": "VID 0x2DAE (CubePilot)",
        "hm30_confirmed": False,
    })
    assert not card.chk_hm30.isEnabled()
    assert not card.chk_hm30.isChecked()
    assert "REFUSED" in card.lbl_usb_info.text()
    card.close()
    print("PASS test_usb_vs_hm30_detection", flush=True)


def test_every_lock_condition():
    kw = _base_lock_kwargs()
    ok, missing = sfl.evaluate_single_flight_lock(**kw)
    assert ok and missing == [], (ok, missing)

    # Each blocker alone stops it and is no warning; each warning alone never blocks
    blockers = [
        ({"link_ok": False}, "link not active"),
        ({"identity_error": "Duplicate SYSID 1"}, "Identity error"),
        ({"usb_looks_like_fc": True}, "USB"),
        ({"serial_unknown": True, "medium": "USB", "hm30_confirmed": False}, "USB"),
        ({"rc_channels": [0, 0, 0, 0]}, "Live RC"),
        ({"rc_channels": []}, "Live RC"),
        ({"rc_failsafe_active": True}, "Radio failsafe"),
        ({"gps_fix": "2D FIX"}, "GPS fix"),
        ({"gps_fix": ""}, "GPS fix"),
        ({"prearm_ok": False, "prearm_messages": ["PreArm: Compass not calibrated"]}, "Pre-arm"),
        ({"prearm_ok": False}, "Pre-arm"),
        ({"prearm_ok": None}, "Pre-arm"),
        ({"stale": ["GPS"]}, "OLD or missing"),
        ({"airborne": "AIR"}, "IN THE AIR"),
        ({"airborne": "UNKNOWN"}, "on the ground"),
        ({"other_link_ok": False, "other_armed": True}, "Drone 2 must be"),
        ({"other_link_ok": True, "other_armed": True}, "Drone 2 must be disconnected or disarmed"),
    ]
    for name, bads in (("ARMING_CHECK", (0.0, 11774.0, None)), ("FS_GCS_ENABLE", (0.0, None)), ("SYSID_MYGCS", (255.0, None)),
                       ("FENCE_ENABLE", (0.0, None)), ("FS_THR_ENABLE", (0.0, None)), ("BATT_FS_LOW_ACT", (0.0, None))):
        for bad in bads:
            p = {k: v for k, v in dict(kw["params"], **{name: bad}).items() if v is not None}
            blockers.append(({"params": p, "backup_params": dict(p)}, name))
    old = sfl.DroneConfirmationState(sticks_ts="2020-01-01 10:00:00", loiter_ts=kw["conf_state"].loiter_ts)
    old2 = sfl.DroneConfirmationState(sticks_ts=kw["conf_state"].sticks_ts)
    warnings = [
        ({"medium": "USB", "hm30_confirmed": False}, "HM30 radio"),
        ({"continuous_link_s": 59.0}, "59s / 60s"),
        ({"satellites": 9}, "Satellites 9 < 10"),
        ({"satellites": None}, "Satellites 0"),
        ({"hdop": 2.0}, "HDOP 2.00"),
        ({"hdop": None}, "HDOP"),
        ({"battery_v": None}, "BATTERY voltage"),
        ({"battery_v": 22.0}, "NOT FULL"),
        ({"battery_cells": 4}, "CELL COUNT"),
        ({"battery_pct": 80.0}, "Battery 80%"),
        ({"battery_pct": None}, "Battery --"),
        ({"backup_params_unread": 3}, "3 left"),
        ({"backup_full": False}, "backup"),
        ({"backup_ts_str": "2020-01-01 10:00:00"}, "backup"),
        ({"params": dict(kw["params"], RTL_ALT=2500.0)}, "RTL_ALT"),
        ({"conf_state": old}, "stick"),
        ({"conf_state": old2}, "Loiter"),
    ]
    for patch, needle in blockers:
        b, w = sfl.evaluate_single_flight(**dict(kw, **patch))
        assert len(b) == 1 and needle in b[0] and w == [], (patch, b, w)
        assert sfl.evaluate_single_flight_lock(**dict(kw, **patch)) == (False, b)
    allw = {}
    for patch, needle in warnings:
        b, w = sfl.evaluate_single_flight(**dict(kw, **patch))
        assert b == [] and len(w) == 1 and needle in w[0], (patch, b, w)
        allw.update(patch)
    allw["conf_state"] = sfl.DroneConfirmationState()
    b, w = sfl.evaluate_single_flight(**dict(kw, **allw))
    assert b == [] and len(w) >= 8, (b, w)
    for patch, needle in blockers:                   # a blocker still blocks when every warning is active too
        b, _w = sfl.evaluate_single_flight(**dict(kw, **dict(allw, **patch)))
        assert any(needle in x for x in b), (patch, b)

    # HM30 or the Jetson bridge over the network: never a blocker, no warning after the tick
    net = dict(kw, medium="network", hm30_network=True)
    assert sfl.evaluate_single_flight(**net) == ([], [])
    for patch in ({"hm30_network": False}, {"hm30_confirmed": False}):
        b, w = sfl.evaluate_single_flight(**dict(net, **patch))
        assert b == [] and len(w) == 1 and "HM30 radio" in w[0], (patch, b, w)
    for p in ("udpout:192.168.144.12:19856", "udpout:192.168.144.50:14555", "tcp:192.168.144.12:5760"):
        assert logic.is_hm30_network_port(p), p
    for p in ("", "udpin:192.168.144.158:14550", "udp:192.168.144.12:19856", "udpin:0.0.0.0:14550", "udpout:192.168.1.12:19856",
              "udpout:127.0.0.1:14600", "udpout:192.168.144.12.evil.com:1", "udpout:192.168.144.255:14550",
              "udpout:192.168.144.12", "udpout:192.168.144.12:0", "udpout:192.168.144.12:x", "/dev/ttyUSB0"):
        assert not logic.is_hm30_network_port(p), p

    print(f"PASS test_every_lock_condition ({len(blockers)} blockers, {len(warnings)} warnings)", flush=True)


def test_hm30_network_tick_through_the_real_pages():
    """Tick on CONNECT opens only the HM30 line, and the tick never moves to another port."""
    td = tempfile.mkdtemp(prefix="sf_net_")
    hub = SharedDroneHub({1: "", 2: ""}, logger=cc.SessionLogger(td, {}), event_cb=lambda *_: None,
                         on_first_takeoff=lambda *_: None)            # not started: nothing is sent
    page, con = SingleFlightPage(hub), ConnectPage(hub, ports_config_path=os.path.join(td, "ports.json"))
    try:
        def hm30_line():
            return any("HM30 radio" in m for m in page._checks_for(1)[1])
        hub.connect_drone(1, "udpout:192.168.144.12:19856")
        con.cards[1].set_port_and_baud("udpout:192.168.144.12:19856", 115200)
        assert hm30_line()
        con.cards[1].chk_hm30.setChecked(True)
        assert hub.conn_info[1]["medium"] == "network" and not hm30_line()
        assert not page._is_lock_open_for(1)[0], "the other locks must stay"
        con.cards[1].chk_hm30.setChecked(False)
        assert hm30_line()
        con.cards[1].chk_hm30.setChecked(True)
        hub.connect_drone(1, "udpout:192.168.144.50:14555")
        assert hm30_line(), "the tick moved to another address"
        hub.connect_drone(1, "udpout:10.0.0.5:14555")
        hub.set_port_usb_meta(1, hm30_confirmed=True)
        assert hm30_line(), "an address outside the HM30 network was accepted"
    finally:
        page.timer.stop(); con.timer.stop(); hub.stop()
    print("PASS test_hm30_network_tick_through_the_real_pages", flush=True)


def test_confirmation_resets_and_control_classification():
    now_m = 500.0
    ts = sfl.now_timestamp_str()
    st = sfl.DroneConfirmationState(sticks_ts=ts, loiter_ts=ts, conn_epoch=1)

    # Reconnect clears all
    why = sfl.check_and_expire_confirmations(st, conn_epoch=2, armed=False, had_flight=False)
    assert why == "reconnected" and st.sticks_ts is None and st.loiter_ts is None

    # Param change clears all
    st = sfl.DroneConfirmationState(sticks_ts=ts, loiter_ts=ts, conn_epoch=2)
    why = sfl.check_and_expire_confirmations(st, conn_epoch=2, armed=False, had_flight=False, param_changed=True)
    assert why == "parameter changed" and st.sticks_ts is None


    # PILOT HAS CONTROL vs FAILSAFE, from the modes the drone reports
    def flying():
        t = sfl.ControlTracker()
        t.heartbeat("LOITER", False, now_m)
        t.command("GUIDED")
        t.heartbeat("LOITER", False, now_m + 1)      # old mode, still on its way
        assert not t.lost_to_other() and not t.is_ours("GUIDED", now_m + 1)
        t.heartbeat("GUIDED", True, now_m + 2)
        assert t.label() == "GCS" and t.is_ours("GUIDED", now_m + 2) and not t.is_ours("GUIDED", now_m + 5)
        return t
    t = flying()
    t.heartbeat("LOITER", True, now_m + 3)
    assert t.label() == "PILOT HAS CONTROL"
    t.heartbeat("GUIDED", True, now_m + 4)
    assert t.lost_to_other(), "control came back without a button"
    t = flying()
    t.note_failsafe(now_m + 3)
    t.heartbeat("RTL", True, now_m + 3)
    t.heartbeat("RTL", True, now_m + 90)
    assert t.label() == "FAILSAFE (RTL)"
    for text_first in (True, False):                  # both orders were seen in SITL after a 9 s link loss
        t = flying()
        if text_first:
            t.note_failsafe_cleared(now_m + 11.0)
        t.heartbeat("RTL", True, now_m + 11.3)
        if not text_first:
            t.note_failsafe_cleared(now_m + 11.6)
        assert t.label() == "FAILSAFE (RTL)", (text_first, t.label())
    t = flying()                                      # no link loss: a pilot's RTL is not called a failsafe
    t.note_failsafe_cleared(now_m + 2.5)
    t.heartbeat("RTL", True, now_m + 3)
    assert t.label().startswith("PILOT HAS CONTROL"), t.label()
    t = flying()
    t.command("RTL")
    t.command_failed()                                # refused: GUIDED is still ours
    assert t.expected == "GUIDED" and not t.lost_to_other()

    # Takeoff fallback: landed_state=IN_AIR (2) overrides low rel_alt
    assert sfl.decide_takeoff_failure_action(2, 0.1, False) == "LAND"
    assert sfl.decide_takeoff_failure_action(1, 0.2, False) == "DISARM"
    assert sfl.decide_takeoff_failure_action(None, 0.8, True) == "LAND"
    print("PASS test_confirmation_resets_and_control_classification", flush=True)


def test_sound_and_auto_disarm_isolation():
    ok_fail, msg_fail = sfl.test_sound_device(
        cmd_runner=lambda _c: types.SimpleNamespace(returncode=1, stderr=b"no audio device")
    )
    assert not ok_fail and ("failed" in msg_fail.lower() or "no working" in msg_fail.lower()), msg_fail

    ok_pass, msg_pass = sfl.test_sound_device(
        cmd_runner=lambda _c: types.SimpleNamespace(returncode=0, stderr=b"")
    )
    if sfl._find_audio_cmd(sfl.ensure_alarm_wav()):
        assert ok_pass and "Sound OK" in msg_pass
    else:
        assert not ok_pass

    # 30s auto-disarm must NEVER act on single_flight, fly, or pilot arm
    assert sl.should_auto_disarm(True, 0.0, "GUIDED", False, arm_origin="service") is True
    assert sl.should_auto_disarm(True, 0.0, "GUIDED", False, arm_origin="single_flight") is False
    assert sl.should_auto_disarm(True, 0.0, "GUIDED", False, arm_origin="pilot") is False
    assert sl.should_auto_disarm(True, 0.0, "GUIDED", False, arm_origin="fly") is False
    print("PASS test_sound_and_auto_disarm_isolation", flush=True)


def test_warning_rate_limit_and_log_rotation():
    td = tempfile.mkdtemp(prefix="sf_rot_")
    logger = cc.SessionLogger(td, {})
    hub = SharedDroneHub(
        {1: "", 2: ""}, logger=logger,
        event_cb=lambda _s, _m: None, on_first_takeoff=lambda _t, _d: None,
        auto_connect=False,
    )
    try:
        # First occurrence logs immediately; subsequent within 60s suppressed; >=60s logs with repeats
        assert hub._rate_limit_warn("CLOCK_WARN", 60.0, now_mono=100.0) == (True, 0)
        for t in (101.0, 110.0, 159.9):
            assert hub._rate_limit_warn("CLOCK_WARN", 60.0, now_mono=t) == (False, 0)
        assert hub._rate_limit_warn("CLOCK_WARN", 60.0, now_mono=160.0) == (True, 4)
        assert hub._rate_limit_warn("CLOCK_WARN", 60.0, now_mono=161.0) == (False, 0)

        # Log rotation (20 MB x 3 default, test rotation with 250 B threshold)
        assert cc.SessionLogger.MAX_LOG_BYTES == 20 * 1024 * 1024
        assert cc.SessionLogger.MAX_BACKUPS == 3
        logger.MAX_LOG_BYTES = 250
        for i in range(25):
            logger.log_message("TEST", f"entry-{i}-" + ("x" * 30))
        files = sorted(os.listdir(logger.dir))
        assert "messages.jsonl" in files and "messages.jsonl.1" in files, files
        assert "messages.jsonl.4" not in files, files
        print("PASS test_warning_rate_limit_and_log_rotation", flush=True)
    finally:
        hub.stop()
        logger.close()


def test_fake_drone_flows_and_screenshots():
    td = tempfile.mkdtemp(prefix="sf_test_")
    logger = cc.SessionLogger(td, {})
    d_refuse = FakeCopter(14770, simulator=True, volts=12.6, hb_hz=5.0)
    hub = SharedDroneHub(
        {1: "udpin:127.0.0.1:14770", 2: "udpin:127.0.0.1:14771"},
        logger=logger,
        event_cb=lambda _s, _m: None,
        on_first_takeoff=lambda _t, _d: None,
    )
    hub.start()
    page = SingleFlightPage(hub)
    svc = ServicePage(hub)
    try:
        # Wait for link_ok
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0 and not hub.get_conn_snapshot(1).get("link_ok"):
            QApplication.processEvents()
            time.sleep(0.05)
        assert hub.get_conn_snapshot(1).get("link_ok"), "Fake drone 1 failed to connect"

        def wait(pred, t):
            end = time.monotonic() + t
            while time.monotonic() < end and not pred():
                QApplication.processEvents()
                time.sleep(0.02)
            return pred()
        assert wait(lambda: page._is_lock_open_for(1)[0], 6.0), page._is_lock_open_for(1)

        # ARM refused: the drone is disarmed on the ground, so nothing more may be sent
        d_refuse.refuse = {400}
        page._run_takeoff_seq(1, 5.0)
        assert not d_refuse.armed and 9.0 not in [c[2 + 1] for c in d_refuse.cmds if c[1] == 176], d_refuse.cmds
        # Armed, take-off refused, DISARM refused -> LAND
        d_refuse.refuse = {22}
        d_refuse.on_cmd = lambda c, m: d_refuse.refuse.add(400) if c == 22 else None
        page._run_takeoff_seq(1, 5.0)
        assert d_refuse.mode == 9, f"Expected LAND when TAKEOFF & DISARM refused, got {d_refuse.cmds}"
        d_refuse.on_cmd, d_refuse.refuse = None, set()

        # Service 30s auto-disarm isolation check when single_flight armed
        n_before = len(d_refuse.flight_cmds())
        svc._arm_deadline[1] = time.monotonic() - 1.0
        hub.arm_origin[1] = "single_flight"
        svc.refresh_ui()
        time.sleep(0.1)
        assert svc._arm_deadline[1] is None
        assert len(d_refuse.flight_cmds()) == n_before, "ServicePage sent auto-disarm!"

        # Capture screenshots: locked (real drone) and unlocked (simulator)
        page.resize(1366, 768)
        hub.conn_info[1]["medium"] = "USB"
        hub.conn_info[1]["port"] = "/dev/ttyACM0"
        hub.conn_info[1]["usb_looks_like_fc"] = True
        page.refresh_ui()
        QApplication.processEvents()
        page.grab().save(os.path.join(ART_DIR, "single_flight_locked.png"))

        hub.conn_info[1]["medium"] = "simulator"
        hub.conn_info[1]["port"] = "udpin:127.0.0.1:14770"
        hub.conn_info[1]["usb_looks_like_fc"] = False
        page.refresh_ui()
        QApplication.processEvents()
        page.grab().save(os.path.join(ART_DIR, "single_flight_unlocked.png"))
        print("PASS test_fake_drone_flows_and_screenshots", flush=True)
    finally:
        page.timer.stop()
        svc.timer.stop()
        hub.stop()
        d_refuse.stop()

    # Test pilot mode takeover during takeoff
    d_pilot = FakeCopter(14772, simulator=True, volts=12.6)
    d_pilot.on_cmd = lambda c, m: threading.Timer(0.3, d_pilot.pilot, ("LOITER",)).start() if c == 22 else None
    hub2 = SharedDroneHub(
        {1: "udpin:127.0.0.1:14772", 2: "udpin:127.0.0.1:14773"},
        logger=logger,
        event_cb=lambda _s, _m: None,
        on_first_takeoff=lambda _t, _d: None,
    )
    hub2.start()
    page2 = SingleFlightPage(hub2)
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0 and not hub2.get_conn_snapshot(1).get("link_ok"):
            QApplication.processEvents()
            time.sleep(0.05)
        end = time.monotonic() + 6.0
        while time.monotonic() < end and not page2._is_lock_open_for(1)[0]:
            QApplication.processEvents()
            time.sleep(0.02)
        page2._run_takeoff_seq(1, 5.0)
        QApplication.processEvents()
        # After NAV_TAKEOFF triggers mode=5 (LOITER), GCS must NOT send LAND (9) or DISARM (400, 0)
        assert not d_pilot.flight_cmds(after=d_pilot.pilot_took_at), f"GCS overrode pilot! {d_pilot.cmds}"
        assert page2._control_state_for(1) == "PILOT HAS CONTROL"
        print("PASS test_pilot_takeover_during_takeoff", flush=True)
    finally:
        page2.timer.stop()
        hub2.stop()
        d_pilot.stop()


def test_route_checksum_1000_routes_and_11cm():
    import random
    rng = random.Random(42)
    false_alarms = 0
    missed_11cm = 0
    for _ in range(1000):
        n = rng.randint(5, 60)
        alt_m = round(rng.uniform(20.0, 45.0), 1)
        wps = [
            (-35.3625 + rng.uniform(-0.005, 0.005), 149.1652 + rng.uniform(-0.005, 0.005))
            for _ in range(n)
        ]
        app_csum = nc.plan_checksum(wps, alt_m)
        # Simulate Pixhawk MISSION_ITEM_INT int32 (1e7) storage & readback
        rb_wps = [(round(la * 1e7) / 1e7, round(lo * 1e7) / 1e7) for la, lo in wps]
        rb_csum = nc.plan_checksum(rb_wps, alt_m)
        if rb_csum != app_csum:
            false_alarms += 1
        # Shift one random waypoint by 11 cm north
        idx = rng.randrange(n)
        shifted = list(rb_wps)
        la, lo = shifted[idx]
        shifted[idx] = (la + 0.11 / 111320.0, lo)
        if nc.plan_checksum(shifted, alt_m) == app_csum:
            missed_11cm += 1
    assert false_alarms == 0, f"Checksum false alarms: {false_alarms}/1000"
    assert missed_11cm == 0, f"11 cm shifts missed: {missed_11cm}/1000"
    print("PASS test_route_checksum_1000_routes_and_11cm (0/1000 false alarms, 1000/1000 11cm noticed)", flush=True)


def test_small_mission_and_part_a_limits():
    # Part A2: takeoff height & planner warnings
    assert sfl.check_takeoff_height_warning(5.0) == ""
    assert "outside normal range" in sfl.check_takeoff_height_warning(15.0)
    assert "outside normal range" in sl.check_param_range_warning("RTL_ALT", 500.0)
    assert sl.check_param_range_warning("RTL_ALT", 1500.0) == ""
    ps_bad = logic.PlanSettings(alt1=150.0, alt2=32.0, speed=18.0, overlap=20.0, hfov=53.0)
    assert len(logic.check_plan_settings_warnings(ps_bad)) == 2

    # Part B: Small mission validation
    home = (-35.3625433, 149.1652370)
    fence = [
        (-35.3629, 149.1648), (-35.3629, 149.1657),
        (-35.3621, 149.1657), (-35.3621, 149.1648),
    ]
    params_ok = {"FENCE_ENABLE": 1.0, "FENCE_TYPE": 5.0, "FENCE_ALT_MAX": 30.0, "FS_GCS_ENABLE": 1.0, "FS_OPTIONS": 18.0, "RTL_ALT": 1500.0}
    wp_in = [(-35.36245, 149.16525), (-35.36240, 149.16535)]
    blocks, warns = sfl.validate_small_mission(home[0], home[1], wp_in, 6.0, 3.0, params_ok, fence_poly=fence)
    assert blocks == [] and warns == [], (blocks, warns)
    # > 30 m inside fence -> soft warning only
    b_far, w_far = sfl.validate_small_mission(home[0], home[1], [(-35.3623, 149.1654)], 6.0, 3.0, params_ok, fence_poly=fence)
    assert b_far == [] and len(w_far) == 1, (b_far, w_far)

    # Only warnings: height near or above FENCE_ALT_MAX, outside fence, 7 waypoints. 0 waypoints is no mission.
    b0, b_alt = sfl.validate_small_mission(home[0], home[1], wp_in, 29.0, 3.0, params_ok, fence_poly=fence)
    assert any("FENCE_ALT_MAX" in b for b in b_alt), b_alt
    assert b0 == []
    b0, b_over = sfl.validate_small_mission(home[0], home[1], wp_in, 31.0, 3.0, params_ok, fence_poly=fence)
    assert b0 == [] and any("the drone will hit its own fence and trigger its fence action" in w for w in b_over), b_over
    b0, b_out = sfl.validate_small_mission(home[0], home[1], [(-35.3600, 149.1652)], 6.0, 3.0, params_ok, fence_poly=fence)
    assert any("polygon fence" in b for b in b_out), b_out
    assert b0 == []
    b_0, _ = sfl.validate_small_mission(home[0], home[1], [], 6.0, 3.0, params_ok, fence_poly=fence)
    assert b_0
    b0, b_7 = sfl.validate_small_mission(home[0], home[1], wp_in * 4, 6.0, 3.0, params_ok, fence_poly=fence)
    assert b0 == [] and any("7 waypoints" in b or "8 waypoints" in b for b in b_7), b_7

    # Link loss behavior text
    t_cont = sfl.describe_gcs_link_loss_behavior({"FS_GCS_ENABLE": 1, "FS_OPTIONS": 18, "RTL_ALT": 1500})
    assert "AUTO continues" in t_cont and "15.0 m" in t_cont, t_cont
    t_rtl = sfl.describe_gcs_link_loss_behavior({"FS_GCS_ENABLE": 1, "FS_OPTIONS": 16, "RTL_ALT": 2000})
    assert "AUTO triggers RTL" in t_rtl and "20.0 m" in t_rtl, t_rtl
    print("PASS test_small_mission_and_part_a_limits", flush=True)


def main():
    app = QApplication.instance() or QApplication(sys.argv)
    test_usb_vs_hm30_detection()
    test_every_lock_condition()
    test_hm30_network_tick_through_the_real_pages()
    test_confirmation_resets_and_control_classification()
    test_sound_and_auto_disarm_isolation()
    test_warning_rate_limit_and_log_rotation()
    test_route_checksum_1000_routes_and_11cm()
    test_small_mission_and_part_a_limits()
    test_fake_drone_flows_and_screenshots()
    print("ALL SINGLE FLIGHT UNIT & FAKE DRONE TESTS PASSED", flush=True)


if __name__ == "__main__":
    main()
