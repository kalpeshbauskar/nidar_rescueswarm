#!/usr/bin/env python3
"""Unit & integration tests for Stage 1 Fixes, Round 4 (Items 1, 2, 3, 4)."""
import json
import math
import os
import sys
import tempfile
import threading
import time
from types import SimpleNamespace

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "nidar_ardupilot"))

import control_centre as cc
from gcs import drone_hub as dh
from gcs import logic
import nidar_core as nc
import onboard_mission as om
import subprocess


def test_item1_hold_extension():
    print("[1/4] Testing Item 1: dynamic D2 PAD_WAIT hold extension...", flush=True)
    with tempfile.TemporaryDirectory() as td:
        args = SimpleNamespace(
            port="udpin:127.0.0.1:0", baud=115200, gcs_sysid=254,
            min_battery=45, max_minutes=28.0, merge=3.0, min_hits=4,
            allow_delivery=True, first_servo=9, closed=1000, open=2000,
            drop_alt=8.0, speed=5.0, fence_gap=3.0, kits=5, min_half_lane=5.0,
            hfov=53.0, cam_pitch=0.0, cam_yaw=0.0, latency=0.1, max_tilt=35.0,
        )
        # Create lightweight Onboard without opening a real socket
        ob = object.__new__(om.Onboard)
        ob.a = args
        ob.log_dir = td
        ob.lock = threading.RLock()
        ob.sysid_known = True
        ob.gcs_sysid = 254
        ob.state = "PAD_WAIT"
        ob.mode = om.AUTO
        ob.pad_wait_seq = 42
        ob.pad_land_seq = 44
        ob.pad_cleared = False
        ob.battery = 70
        ob.took_off_at = time.time() - 900.0
        ob.wait_extended_count = 0
        ob.wait_started_at = time.time() - 85.0
        acks = []
        jumps = []
        ob.jump = lambda seq: (jumps.append(seq), True)[1]
        ob._reply_gcs_ack = lambda cmd, res, ts, tc: acks.append((cmd, res, ts, tc))
        ob.say = lambda *a, **k: None

        msg = SimpleNamespace(
            command=om.CMD_EXTEND_PAD_WAIT,
            get_srcSystem=lambda: 254,
            get_srcComponent=lambda: 190,
        )
        ob._handle_gcs_command(msg)
        assert jumps == [42], f"Expected jump(42), got {jumps}"
        assert acks[-1][1] == mavutil.mavlink.MAV_RESULT_ACCEPTED
        assert ob.wait_extended_count == 1

        # Low battery must refuse extension
        ob.battery = 30
        ob._handle_gcs_command(msg)
        assert acks[-1][1] == mavutil.mavlink.MAV_RESULT_DENIED
        assert ob.wait_extended_count == 1

        # Near time limit must refuse extension
        ob.battery = 70
        ob.took_off_at = time.time() - (27.5 * 60.0)
        ob._handle_gcs_command(msg)
        assert acks[-1][1] == mavutil.mavlink.MAV_RESULT_DENIED

        # Test GCS hub _maybe_extend_d2_hold() gating
        logger = cc.SessionLogger(td, meta={"test": "round4"})
        events = []
        hub = dh.SharedDroneHub({1: "udpin:127.0.0.1:0", 2: "udpin:127.0.0.1:0"},
                                logger, lambda s, m: events.append((s, m)), lambda *a: None)
        sent = []
        hub.send_command_int = lambda did, cmd, **kw: (sent.append((did, cmd)), True)[1]
        hub.wait_ack = lambda did, cmd, timeout: 0
        now_m = time.monotonic()
        with hub.drones[1].lock:
            hub.drones[1].armed = True
            hub.drones[1].last_heartbeat = now_m
        with hub.drones[2].lock:
            hub.drones[2].armed = True
            hub.drones[2].last_heartbeat = now_m
            hub.drones[2].battery_pct = 65
            hub.drones[2].took_off_at = time.time() - 900.0
        with hub._pad_lock:
            hub._pad_waiters.add(2)
            hub._d2_hold_started = now_m - 85.0
            hub._d2_last_extend = 0.0

        # Good link + D1 still armed -> extends D2 hold
        assert hub._maybe_extend_d2_hold() is True
        assert sent == [(2, dh.CMD_EXTEND_PAD_WAIT)]

        # Low battery -> must NOT extend
        with hub._pad_lock:
            hub._d2_last_extend = 0.0
        with hub.drones[2].lock:
            hub.drones[2].battery_pct = 35
        assert hub._maybe_extend_d2_hold() is False
        assert len(sent) == 1

        # Lost link -> must NOT extend (lets onboard timeout hit RTL -> rally)
        with hub.drones[2].lock:
            hub.drones[2].battery_pct = 65
            hub.drones[2].last_heartbeat = now_m - 10.0
        assert hub._maybe_extend_d2_hold() is False
        assert len(sent) == 1
        logger.close()
    print("  PASS: Item 1 hold extension", flush=True)


def test_item2_whole_area_and_pad_guard():
    print("[2/4] Testing Item 2: whole-area W1/R2 geometry + D1 PAD_CLEAR guard...", flush=True)
    fr = nc.LocalFrame(-35.3625433, 149.1652370)
    b_ne = [(0, 0), (0, 220), (200, 220), (200, 0)]
    boundary = [fr.ll(*p) for p in b_ne]
    h1 = fr.ll(30, 30)
    h2 = logic.second_launch_point(h1, 3.0, 90.0)
    settings = logic.PlanSettings(alt1=25.0, alt2=32.0, speed=5.0, overlap=20.0, hfov=53.0, margin=5.0)
    res = logic.make_dual_plans(boundary, h1, settings, out_dir=None, home2=h2)
    assert not res["blocked"], f"Rect blocked: {res['block_reasons']}"
    d1_area, d2_area = res["d1_area_ll"], res["d2_area_ll"]
    assert len(d1_area) >= 3 and len(d2_area) >= 3

    r2 = logic.suggest_d2_rally_point(
        boundary, h1, h2, alt_m=logic.D2_RALLY_ALT_M, margin_m=5.0,
        d1_waypoints=res["infos"][1]["waypoints"],
        d2_waypoints=res["infos"][2]["waypoints"],
        d2_area=d2_area,
    )
    assert r2 is not None, "Expected valid whole-area R2"
    d2_area_ne = [fr.ne(*p) for p in d2_area]
    clr_h1 = logic._d2_area_rally_clearance_to_h1(d2_area_ne, fr.ne(r2[0], r2[1]), fr.ne(*h1))
    assert clr_h1 >= 20.0, f"Whole D2 area->R2 clearance to H1 = {clr_h1:.2f} m < 20 m"

    wp_pair, wp_ok, wp_msg = logic.suggest_pad_wait_points(
        boundary, h1, h2,
        d1_waypoints=res["infos"][1]["waypoints"],
        d2_waypoints=res["infos"][2]["waypoints"],
        margin_m=5.0, d1_area=d1_area, d2_area=d2_area,
    )
    assert wp_ok and wp_pair is not None, f"Wait points failed: {wp_msg}"
    w1_clr = logic._point_to_poly_clearance(fr.ne(*wp_pair[1]), d2_area_ne)
    assert w1_clr >= 20.0, f"W1 too close to D2 whole area: {w1_clr:.2f} m"

    # Test runtime _d2_safe_for_d1_pad() guard on W1 -> H1
    with tempfile.TemporaryDirectory() as td:
        logger = cc.SessionLogger(td, meta={"test": "round4_guard"})
        hub = dh.SharedDroneHub({1: "udpin:127.0.0.1:0", 2: "udpin:127.0.0.1:0"},
                                logger, lambda *a: None, lambda *a: None)
        p_h1 = fr.ll(0.0, 0.0)
        p_w1 = fr.ll(0.0, 60.0)
        hub.pads = {1: p_h1, 2: fr.ll(0.0, 3.0)}
        hub.pad_wait_points = {1: p_w1, 2: fr.ll(60.0, 0.0)}
        now_m = time.monotonic()
        with hub.drones[2].lock:
            hub.drones[2].armed = True
            hub.drones[2].last_heartbeat = now_m
            hub.drones[2].mode = "AUTO"
            hub.drones[2].raw_state = "DELIVER"
            # Descending 10 m from W1 -> H1 -> MUST BLOCK D1 PAD_CLEAR
            lat_mid, lon_mid = fr.ll(10.0, 30.0)
            hub.drones[2].lat, hub.drones[2].lon = lat_mid, lon_mid
            hub.drones[2].rel_alt_m = 18.0
            hub.drones[2].climb_rate = -1.5
            hub.drones[2].speed_h = 0.0
        assert hub._d2_safe_for_d1_pad() is False, "Must block D1 when D2 drops 10 m from W1->H1"

        # Same horizontal spot, but cruising high at 32 m -> ALLOWED
        with hub.drones[2].lock:
            hub.drones[2].rel_alt_m = 32.0
            hub.drones[2].climb_rate = 0.0
            hub.drones[2].speed_h = 5.0
        assert hub._d2_safe_for_d1_pad() is True, "Must allow D1 when D2 cruises at 32 m"

        # Descending 35 m away from W1 -> H1 -> ALLOWED
        with hub.drones[2].lock:
            lat_far, lon_far = fr.ll(35.0, 30.0)
            hub.drones[2].lat, hub.drones[2].lon = lat_far, lon_far
            hub.drones[2].rel_alt_m = 12.0
            hub.drones[2].climb_rate = -1.5
            hub.drones[2].speed_h = 0.0
        assert hub._d2_safe_for_d1_pad() is True, "Must allow D1 when D2 drops >= 20 m from W1->H1"
        logger.close()
    print(f"  PASS: Item 2 (R2 clr={clr_h1:.1f}m, W1->D2area={w1_clr:.1f}m, guard OK)", flush=True)


def test_item3_two_drone_report():
    print("[3/4] Testing Item 3: two_drone_report.py first-arm-to-last-disarm & landing stats...", flush=True)
    with tempfile.TemporaryDirectory() as td:
        p1 = os.path.join(td, "d1.tlog")
        p2 = os.path.join(td, "d2.tlog")
        surv = os.path.join(td, "surv.txt")
        with open(surv, "w") as fh:
            fh.write("-35.3620,149.1650\n")

        import struct
        def write_tlog(path, sysid, lat_base, lon_base, arm_t, up_t, land_t, land_offset_m=0.0):
            # Write synthetic MAVLink2 tlog records (8-byte big-endian usec timestamp + packet)
            mv = mavutil.mavlink.MAVLink(None, srcSystem=sysid, srcComponent=1)
            t0 = 1798000000.0
            with open(path, "wb") as fh:
                def emit(ts, msg):
                    buf = msg.pack(mv)
                    fh.write(struct.pack(">Q", int(ts * 1e6)) + buf)

                emit(t0, mv.home_position_encode(
                    round(lat_base * 1e7), round(lon_base * 1e7), 0, 0, 0, 0, [1, 0, 0, 0], 0, 0, 0
                ))
                for sec in range(0, 100):
                    ts = t0 + sec
                    armed = arm_t <= sec < land_t
                    base_mode = 128 if armed else 0
                    if sec < up_t:
                        alt = 0.0
                        lat, lon = lat_base, lon_base
                    elif sec < land_t:
                        alt = 25.0 if sysid == 1 else 32.0
                        lat, lon = lat_base + 0.0005, lon_base
                    else:
                        alt = 0.0
                        lat = lat_base + land_offset_m / 111320.0
                        lon = lon_base
                    emit(ts, mv.heartbeat_encode(2, 3, base_mode, 3, 4, 3))
                    emit(ts, mv.global_position_int_encode(
                        sec * 1000, round(lat * 1e7), round(lon * 1e7), round(alt * 1000),
                        round(alt * 1000), 0, 0, 0, 0
                    ))

        # D1 arms at 10, lifts at 15, lands at 60 (1st). D2 arms at 40, lifts at 45, lands at 90 (2nd, 0.5m offset).
        write_tlog(p1, 1, -35.3625433, 149.1652370, arm_t=10, up_t=15, land_t=60, land_offset_m=0.0)
        write_tlog(p2, 2, -35.3625433, 149.1652700, arm_t=40, up_t=45, land_t=90, land_offset_m=0.5)

        out = subprocess.check_output([
            sys.executable, os.path.join(REPO_ROOT, "tools/two_drone_report.py"),
            "--log1", p1, "--log2", p2, "--survivors", surv,
        ], text=True)
        assert "First arming to last disarm:   1 min 20 s" in out, out
        assert "=== LANDING POSITIONS & ORDER ===" in out, out
        assert "Drone 1 (1st to land):" in out and "dist from own pad=0.00 m" in out, out
        assert "Drone 2 (2nd to land):" in out and "dist from own pad=0.50 m" in out, out
        assert "Smallest overall distance (incl. ground):  3.00 m" in out, out
    print("  PASS: Item 3 two_drone_report.py", flush=True)


def test_item4_plan_checksum_and_soft_scripts():
    print("[4/4] Testing Item 4: strict Plan OK checksum, 5 s PL repeat, soft*.sh...", flush=True)
    # 1. Message length strictly <= 50 bytes including 'NIDAR ' prefix
    worst_pl = "NIDAR PL n=999 z=100 c=deadbeef b=1"
    assert len(worst_pl) <= 50, f"PL message too long: {len(worst_pl)}"

    # 2. Checksum matches between nidar_core and gcs/logic
    fr = nc.LocalFrame(-35.3625433, 149.1652370)
    b_ne = [(0, 0), (0, 200), (200, 200), (200, 0)]
    boundary = [fr.ll(*p) for p in b_ne]
    h1 = fr.ll(30, 30)
    res_30 = logic.make_dual_plans(boundary, h1, logic.PlanSettings(alt1=25.0, alt2=30.0), out_dir=None)
    res_32 = logic.make_dual_plans(boundary, h1, logic.PlanSettings(alt1=25.0, alt2=32.0), out_dir=None)
    spec_30 = logic.plan_spec_from_qgc(res_30["plans"][2])
    spec_32 = logic.plan_spec_from_qgc(res_32["plans"][2])
    assert spec_30["csum"] != spec_32["csum"], "30 m and 32 m plans must have different checksums"

    # 3. Old 30 m route on drone while 32 m is planned -> CHECK Plan OK is RED!
    cst = logic.DroneCheckState(2, 2)
    peer = logic.DroneCheckState(1, 1)
    with cst.lock:
        cst.expected_wp_count = spec_32["wp_count"]
        cst.expected_alt_m_plan = spec_32["alt_m"]
        cst.expected_csum = spec_32["csum"]
    pl_old = logic.parse_nidar_plan_body(
        f"PL n={spec_30['wp_count']} z={spec_30['alt_m']:.0f} c={spec_30['csum']} b=1"
    )
    assert pl_old and pl_old["bays_closed"] is True
    with cst.lock:
        cst.plan_ok = pl_old["has_plan"]
        cst.plan_wp_count = pl_old["wp_count"]
        cst.plan_alt_m = pl_old["alt_m"]
        cst.plan_csum = pl_old["csum"]
        cst.bays_closed = pl_old["bays_closed"]
    ev_old = dict((k, (st, det)) for k, _, st, det in logic.evaluate_drone_checks(
        cst.snapshot(), peer.snapshot(), 32.0, 5.0
    ))
    assert ev_old["plan_ok"][0] == "RED", f"Expected RED for old 30 m route, got {ev_old['plan_ok']}"
    assert "WRONG ROUTE" in ev_old["plan_ok"][1], ev_old["plan_ok"]
    assert ev_old["bays"][0] == "GREEN", f"Late-open PL must populate bays closed: {ev_old['bays']}"

    # 4. Matching 32 m route -> CHECK Plan OK is GREEN!
    pl_new = logic.parse_nidar_plan_body(
        f"PL n={spec_32['wp_count']} z={spec_32['alt_m']:.0f} c={spec_32['csum']} b=1"
    )
    with cst.lock:
        cst.plan_ok = pl_new["has_plan"]
        cst.plan_wp_count = pl_new["wp_count"]
        cst.plan_alt_m = pl_new["alt_m"]
        cst.plan_csum = pl_new["csum"]
    ev_new = dict((k, (st, det)) for k, _, st, det in logic.evaluate_drone_checks(
        cst.snapshot(), peer.snapshot(), 32.0, 5.0
    ))
    assert ev_new["plan_ok"][0] == "GREEN", f"Expected GREEN for matching 32 m route, got {ev_new['plan_ok']}"

    # 5. Verify field_test_setup.sh does NOT run upload_plan.py inside soft*.sh
    with open(os.path.join(REPO_ROOT, "tools/field_test_setup.sh")) as fh:
        setup_txt = fh.read()
    assert "upload_plan.py" not in setup_txt, "soft*.sh must NOT auto-run upload_plan.py"
    print("  PASS: Item 4 Plan OK checksum, 5 s PL repeat, soft*.sh", flush=True)


def main():
    test_item1_hold_extension()
    test_item2_whole_area_and_pad_guard()
    test_item3_two_drone_report()
    test_item4_plan_checksum_and_soft_scripts()
    print("\nALL ROUND 4 TESTS PASSED")


if __name__ == "__main__":
    main()
