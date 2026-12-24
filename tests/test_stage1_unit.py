#!/usr/bin/env python3
"""Stage 1 unit tests: stable IDs, flight numbers, G3/G5/G7/G8/G10, rally & ABORT paths."""
import math
import os
import subprocess
import sys
import tempfile
import time
import types

os.environ.setdefault("MAVLINK20", "1")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "nidar_ardupilot"))

from pymavlink import mavutil
import control_centre as cc
from gcs import logic
import nidar_core as nc
import onboard_mission as om

M = mavutil.mavlink
LAT0, LON0 = -35.363262, 149.165237


def test_g6_stable_survivor_ids():
    tr = nc.SurvivorTracker(radius=3.0, min_hits=2)
    # Confirm S1 at (0,0) with 2 hits
    tr.add(0, 0, 0.9, 10, 1.0); tr.add(0.1, 0.1, 0.9, 10, 2.0)
    # Confirm S2 at (20,0) with 2 hits
    tr.add(20, 0, 0.9, 10, 3.0); tr.add(20.1, 0, 0.9, 10, 4.0)
    # Confirm S3 at (40,0), then give it 8 MORE hits so it dominates hit count
    for k in range(10):
        tr.add(40, 0, 0.95, 5, 5.0 + k)
    rows = tr.confirmed()
    assert [r["id"] for r in rows] == [1, 2, 3], f"Expected [1,2,3], got {rows}"
    assert abs(rows[0]["n"] - 0) < 1 and abs(rows[1]["n"] - 20) < 1 and abs(rows[2]["n"] - 40) < 1
    print("PASS G6/5 stable survivor IDs (no re-numbering when hits dominate)")


def test_g6_msg_lengths_and_flight_filter():
    st = f"NIDAR ST RETURNING f99 t=1800 s=10 k=5 fps=30.0"
    sr = f"NIDAR SR 12 f99 -35.363184 149.164132 DELIVERED"
    assert len(st) <= 50, f"ST too long: {len(st)}"
    assert len(sr) <= 50, f"SR too long: {len(sr)}"
    parsed = cc.parse_nidar_status_body(st[6:])
    assert parsed and parsed["flight_num"] == 99 and parsed["state"] == "RETURNING"

    d = cc.DroneTelemetry(1, 1)
    reg = cc.SurvivorRegistry(3.0)
    tmp = tempfile.mkdtemp(prefix="nidar_u_")
    lg = cc.SessionLogger(tmp, {})
    evs = []
    # Flight 2 survivor arrives first
    cc.handle_nidar_statustext(d, reg, lg, lambda s, m: evs.append((s, m)), lambda t, i: None,
                               "NIDAR SR 1 f2 -35.361000 149.165000 FOUND")
    # Late stale flight 1 message MUST be ignored
    cc.handle_nidar_statustext(d, reg, lg, lambda s, m: evs.append((s, m)), lambda t, i: None,
                               "NIDAR SR 2 f1 -35.362000 149.166000 FOUND")
    cc.handle_nidar_statustext(d, reg, lg, lambda s, m: evs.append((s, m)), lambda t, i: None,
                               "NIDAR ST SEARCH f1 t=10 s=5 k=0 fps=5.0")
    rows = reg.snapshot()
    assert len(rows) == 1 and rows[0]["flight_num"] == 2 and d.flight_num == 2
    lg.close()
    print(f"PASS G6 msg lengths (ST={len(st)}, SR={len(sr)} <= 50) & stale flight rejected")


def test_g7_same_drone_merge_3m():
    reg = cc.SurvivorRegistry(3.0)
    reg.upsert(1, -35.363000, 149.165000, "FOUND", remote_id=1)
    # 1.7 m north on SAME drone -> MUST merge into 1 row
    reg.upsert(1, -35.363000 + 1.7 / 111320.0, 149.165000, "FOUND", remote_id=2)
    assert len(reg.snapshot()) == 1, f"Expected 1 merged row, got {reg.snapshot()}"
    # 1.7 m north on DIFFERENT drone -> 2 rows flagged as DUP?
    reg.upsert(2, -35.363000 + 1.7 / 111320.0, 149.165000, "FOUND", remote_id=1)
    rows = reg.snapshot()
    assert len(rows) == 2 and rows[0]["dup_with"] and rows[1]["dup_with"]
    print("PASS G7 same-drone <3 m merged (1 row); cross-drone <3 m flagged DUP?")


def test_g3_g5_landed_and_progress():
    d = cc.DroneTelemetry(1, 1)
    d.had_flight = True
    d.armed = False
    d.raw_state = "LANDED"
    reg = cc.SurvivorRegistry(3.0)
    tmp = tempfile.mkdtemp(prefix="nidar_g3_")
    lg = cc.SessionLogger(tmp, {})
    cc.handle_nidar_statustext(d, reg, lg, lambda s, m: None, lambda t, i: None,
                               "NIDAR ST READY f1 t=50 s=0 k=0 fps=5.0")
    assert d.raw_state == "LANDED", f"ST READY overwrote LANDED: {d.raw_state}"
    d.abort_triggered = True
    d.abort_status = "ACCEPTED"
    assert d.snapshot()["mission_status"] == "ABORTED, LANDED"
    lg.close()

    sp = cc.SearchPlan.__new__(cc.SearchPlan)
    sp.wp_seqs = [3, 5, 7, 9, 11, 13]
    pct = sp.progress_pct(current_seq=1, mission_status="ABORTED, LANDED", max_seq=7)
    assert abs(pct - 40.0) < 0.1, f"Expected 40%, got {pct}"
    print(f"PASS G3 (LANDED preserved) & G5 (status='ABORTED, LANDED', search={pct:.0f}%)")


def test_g8_onboard_silent_until_sysid_known():
    sent = []

    class FakeMav:
        def __init__(self):
            self.srcSystem = 1
        def heartbeat_send(self, *a): sent.append(("HB", self.srcSystem))
        def statustext_send(self, *a): sent.append(("ST", self.srcSystem))
        def command_ack_send(self, *a): sent.append(("ACK", self.srcSystem))

    class FakeConn:
        def __init__(self):
            self.mav = FakeMav()
            self.target_system = 0
            self.target_component = 0
        def recv_match(self, **kw): return None

    ob = om.Onboard.__new__(om.Onboard)
    ob.a = om.options().parse_args([])
    ob.log_dir = tempfile.mkdtemp(prefix="nidar_g8_")
    ob.m = FakeConn()
    ob.lock = __import__("threading").RLock()
    ob.sysid_known = False
    ob.gcs_sysid = 254
    ob.last_hb = 0
    ob.mode = None
    ob.armed = False
    ob.told_wrong = False
    ob.say("should not transmit")
    ob.pump(0.05)
    assert sent == [], f"Onboard transmitted before sysid known: {sent}"
    hb = M.MAVLink_heartbeat_message(2, 3, 0, 0, 4, 3)
    hb._header.srcSystem = 2
    hb._header.srcComponent = 1
    ob.handle(hb)
    assert ob.sysid_known is True and ob.m.mav.srcSystem == 2
    ob.say("now ok")
    assert sent and all(s[1] == 2 for s in sent), f"Expected srcSystem=2: {sent}"
    print("PASS G8 onboard silent until autopilot HEARTBEAT sets srcSystem=2")


def test_g10_two_drone_report_no_mix():
    tmp = tempfile.mkdtemp(prefix="nidar_g10_")
    tlog1 = os.path.join(tmp, "d1.tlog")
    tlog2 = os.path.join(tmp, "d2.tlog")
    surv = os.path.join(tmp, "s.txt")
    open(surv, "w").write(f"{LAT0:.6f},{LON0:.6f}\n")

    def write_two_flights(path, sysid, dur1, dur2, drop_in_f1=True, drop_in_f2=False):
        with open(path, "wb") as f:
            mav = M.MAVLink(f, srcSystem=sysid, srcComponent=1)
            base_t = 1700000000.0
            for f_idx, (t0, dur, do_drop) in enumerate([(base_t, dur1, drop_in_f1),
                                                         (base_t + 500, dur2, drop_in_f2)]):
                def emit(ts, msg):
                    pkt = msg.pack(mav)
                    f.write(int(ts * 1e6).to_bytes(8, "big") + pkt)
                emit(t0, M.MAVLink_heartbeat_message(2, 3, 128, 3, 4, 3))
                for dt_s in range(0, dur + 1, 2):
                    alt_mm = 15000 if (2 <= dt_s < dur) else 0
                    emit(t0 + dt_s, M.MAVLink_global_position_int_message(
                        dt_s * 1000, int(LAT0 * 1e7), int(LON0 * 1e7), 584000, alt_mm, 0, 0, 0, 0
                    ))
                    if do_drop and dt_s == 6:
                        emit(t0 + 5, M.MAVLink_servo_output_raw_message(5000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1000))
                        emit(t0 + 8, M.MAVLink_servo_output_raw_message(8000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2000))
                emit(t0 + dur + 1, M.MAVLink_heartbeat_message(2, 3, 0, 3, 4, 3))

    write_two_flights(tlog1, 1, dur1=120, dur2=45, drop_in_f1=True, drop_in_f2=False)
    write_two_flights(tlog2, 2, dur1=130, dur2=55, drop_in_f1=True, drop_in_f2=False)
    out_latest = subprocess.check_output(
        [sys.executable, os.path.join(REPO_ROOT, "tools/two_drone_report.py"),
         "--log1", tlog1, "--log2", tlog2, "--survivors", surv], text=True
    )
    assert "flight 2/2" in out_latest and "NO KIT DROPS" in out_latest, out_latest
    out_f1 = subprocess.check_output(
        [sys.executable, os.path.join(REPO_ROOT, "tools/two_drone_report.py"),
         "--log1", tlog1, "--log2", tlog2, "--survivors", surv, "--flight", "1"], text=True
    )
    assert "flight 1/2" in out_f1 and "Kits dropped:       2" in out_f1, out_f1
    print("PASS G10 two_drone_report defaults to latest flight (2/2) & --flight 1 never mixes")


def test_rally_and_abort_paths():
    fr = nc.LocalFrame(LAT0, LON0)
    boundary = [fr.ll(-60, -60), fr.ll(-60, 140), fr.ll(140, 140), fr.ll(140, -60)]
    h1 = (LAT0, LON0)
    h2 = logic.second_launch_point(h1, 3.0, 90.0)
    sug = logic.suggest_d2_rally_point(boundary, h1, h2, alt_m=30.0)
    assert sug is not None
    ok, msg, d_pad, d_fnc = logic.validate_d2_rally_point((sug[0], sug[1]), boundary, h1, h2)
    assert ok and d_pad >= 20.0 and d_fnc >= 5.0, msg
    # Reject too close to pads
    bad_ll = fr.ll(5, 5)
    ok_bad, _, _, _ = logic.validate_d2_rally_point(bad_ll, boundary, h1, h2)
    assert not ok_bad

    # Sweep many ABORT start scenarios (incl. low drop point & taking off!)
    scenarios = [
        ("D1 low drop 8m, D2 cruising 30m", (fr.ll(60, 20), 8.0), (fr.ll(60, 80), 30.0)),
        ("D1 taking off 4m, D2 near pad 30m", (h1, 4.0), (fr.ll(20, 10), 30.0)),
        ("D1 cruising 25m, D2 low drop 8m", (fr.ll(80, 10), 25.0), (fr.ll(20, 80), 8.0)),
        ("Both near pad, simultaneous", (fr.ll(15, 0), 25.0), (fr.ll(15, 5), 30.0)),
        ("D2 arrives first, D1 approaches", (fr.ll(90, 0), 25.0), (fr.ll(10, 20), 30.0)),
        ("D1 arrives first, D2 approaches", (fr.ll(10, 0), 25.0), (fr.ll(90, 40), 30.0)),
        ("D1 & D2 crossing opposite sides", (fr.ll(40, -30), 25.0), (fr.ll(40, 100), 30.0)),
    ]
    min_3d = float("inf")
    for name, s1, s2 in scenarios:
        res = logic.simulate_abort_separation(
            (s1[0][0], s1[0][1], s1[1]), (s2[0][0], s2[0][1], s2[1]),
            h1, (sug[0], sug[1]), alt1=25.0, alt2=30.0, loit1_s=5.0, loit2_s=60.0,
        )
        assert not res["violated"], f"E4d violated in {name}: {res}"
        min_3d = min(min_3d, res["min_3d_m"])
    print(f"PASS Rally validation & H6 ABORT paths ({len(scenarios)} cases, min 3D={min_3d:.2f} m, 0 E4d violations)")


def main():
    test_g6_stable_survivor_ids()
    test_g6_msg_lengths_and_flight_filter()
    test_g7_same_drone_merge_3m()
    test_g3_g5_landed_and_progress()
    test_g8_onboard_silent_until_sysid_known()
    test_g10_two_drone_report_no_mix()
    test_rally_and_abort_paths()
    print("ALL STAGE 1 UNIT TESTS PASSED")


if __name__ == "__main__":
    main()
