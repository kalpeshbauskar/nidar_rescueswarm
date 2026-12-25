#!/usr/bin/env python3
"""One person = one survivor, two people = two survivors. No drone, no window needed."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, "nidar_ardupilot")]
import control_centre as cc  # noqa: E402
import nidar_core as nc  # noqa: E402

LAT, LON = -35.363, 149.165


def north(m):
    return LAT + m / 111320.0


def test_one_person_seen_from_two_lanes():
    tr = nc.SurvivorTracker(5, 4)
    for i in range(6):
        tr.add_frame([(0, 0, .6, 100)], i)
    for i in range(6):
        tr.add_frame([(4, 0, .6, 100)], 50 + i)      # next lane, geotag 4 m off
    assert len(tr.confirmed()) == 1


def test_two_people_in_one_picture_stay_two():
    tr = nc.SurvivorTracker(5, 4)
    for i in range(6):
        tr.add_frame([(0, 0, .6, 100), (2, 0, .6, 100)], i)
    rows = tr.confirmed()
    assert [r["id"] for r in rows] == [1, 2]
    assert sorted(round(r["n"]) for r in rows) == [0, 2]


def test_one_person_boxed_twice_is_one():
    tr = nc.SurvivorTracker(5, 4)
    for i in range(6):
        tr.add_frame([(0, 0, .6, 100), (.5, 0, .5, 100)], i)
    assert len(tr.confirmed()) == 1


def test_gcs_keeps_two_close_people_and_their_kits():
    reg = cc.SurvivorRegistry()
    for _ in range(3):
        reg.upsert(1, north(0), LON, remote_id=1, session_code="ab", flight_num=1)
        reg.upsert(1, north(3), LON, remote_id=2, session_code="ab", flight_num=1)
    reg.mark_kit_delivered(1, 1, 2)
    rows = {r["label"]: r for r in reg.snapshot()}
    assert len(rows) == 2 and rows["D1-S2"]["status"] == "DELIVERED"
    assert rows["D1-S1"]["status"] == "FOUND"


def test_border_person_counts_once():
    reg = cc.SurvivorRegistry()
    reg.upsert(1, north(0), LON, remote_id=1, session_code="ab", flight_num=1)
    reg.upsert(2, north(2), LON, remote_id=1, session_code="cd", flight_num=1)
    reg.upsert(2, north(40), LON, remote_id=2, session_code="cd", flight_num=1)
    rows = reg.snapshot()
    assert len(rows) == 3 and cc.count_people(rows) == 2
    assert cc.people_text(rows) == "2 (3 reports)"


def test_uid_never_repeats():
    reg = cc.SurvivorRegistry()
    reg.upsert(1, north(0), LON, remote_id=1, session_code="ab", flight_num=1)
    reg.upsert(2, north(40), LON, remote_id=1, session_code="cd", flight_num=1)
    reg.upsert(1, north(80), LON, remote_id=1, session_code="ab", flight_num=2)   # clears D1 rows
    uids = [r["uid"] for r in reg.snapshot()]
    assert len(uids) == len(set(uids)), uids


def test_mission_code_uses_whole_pictures():
    """The real on_detections(): two people 3 m apart, 30 m below a level camera."""
    import collections
    import threading
    import types
    import onboard_mission as om
    fr = nc.LocalFrame(LAT, LON)
    said = []
    m = types.SimpleNamespace(
        frame_times=[], state="SEARCH", lock=threading.Lock(), told_tilt=0,
        a=types.SimpleNamespace(latency=0, max_tilt=35, hfov=53, cam_pitch=0, cam_yaw=0, min_hits=4),
        att=collections.deque((i / 10, 0.0, 0.0, 0.0) for i in range(100)),
        gps=collections.deque((i / 10, LAT, LON, 30.0) for i in range(100)),
        plan=dict(frame=fr, alt=30, fence=[(-90, -90), (-90, 90), (90, 90), (90, -90)]),
        tracker=nc.SurvivorTracker(5, 4), mine=lambda p: True, say=said.append, save=lambda: None)
    m.at = om.Onboard.at
    px = 3 / (2 * 30 * 0.49858 / 1920)                 # 3 m in pixels at 30 m
    for i in range(6):
        om.Onboard.on_detections(m, 1 + i / 5, 1920, 1080, [(960, 540, .5), (960 + px, 540, .5)])
    rows = m.tracker.confirmed()
    assert len(rows) == 2, rows
    assert abs(abs(rows[0]["e"] - rows[1]["e"]) - 3) < .2, rows
    assert sum(s.startswith("SURVIVOR") for s in said) == 2


def test_most_certain_people_get_the_kits():
    """The real choose(): 7 found, 5 kits. The 2 weak ones were found FIRST and seen most."""
    import types
    import onboard_mission as om
    tr = nc.SurvivorTracker(5, 4)
    fr = nc.LocalFrame(LAT, LON)
    for j in range(7):
        weak = j < 2
        for i in range(12 if weak else 5):
            tr.add_frame([(20.0 * j, 0, .37 if weak else .6 + j / 100, 100)], 100 * j + i)
    tr.add_frame([(0, 0, .95, 100)], 999)                  # one lucky picture of a weak one
    rows = [dict(r, mine=True) for r in tr.confirmed()]
    said = []
    m = types.SimpleNamespace(
        plan=dict(frame=fr, alt=25, fence=[(-90, -90), (-90, 90), (200, 90), (200, -90)]),
        gps=[(0, LAT, LON, 25)], home=(LAT, LON), took_off_at=om.time.time(), say=said.append,
        a=types.SimpleNamespace(fence_gap=3, kits=5, drop_alt=8, speed=5, max_minutes=28),
        save=lambda: rows)
    got = sorted(r["id"] for r in om.Onboard.choose(m))
    assert got == [3, 4, 5, 6, 7], (got, said)
    assert all(len("NIDAR " + s) <= 50 for s in said), said


def _gcs(lines):
    """Feed radio texts through the GCS's own message handler, like in a flight."""
    import tempfile
    reg, lg = cc.SurvivorRegistry(), cc.SessionLogger(tempfile.mkdtemp(), {})
    drones = {d: cc.DroneTelemetry(d) for d in (1, 2)}
    for d, text in lines:
        cc.handle_nidar_statustext(drones[d], reg, lg, lambda *a: None, lambda *a: None, text)
    lg.close()
    return reg.snapshot()


def test_both_messages_of_one_survivor_make_one_row():
    """The Jetson first says SURVIVOR (no number), then repeats SR (with number)."""
    lines = []
    for i in range(1, 7):
        for d, lon in ((1, LON), (2, LON + .002)):
            lat = north(40 * i)
            lines.append((d, "NIDAR SURVIVOR %.6f %.6f" % (lat, lon)))
            for k in range(3):                             # position settles by 1.5 m
                lines.append((d, "NIDAR SR %d rab-1 %.6f %.6f FOUND" % (i, lat + k * .75 / 111320, lon)))
    rows = _gcs(lines)
    assert len(rows) == 12, len(rows)
    assert all(r["remote_id"] is not None for r in rows)


def test_two_close_people_with_both_messages_stay_two():
    a, b = north(0), north(3)
    first = [(1, "NIDAR SURVIVOR %.6f %.6f" % (x, LON)) for x in (a, b)]
    sr = [(1, "NIDAR SR %d rab-1 %.6f %.6f FOUND" % (i, x, LON)) for i, x in ((1, a), (2, b))]
    for order in (first + sr, [first[0], sr[0], first[1], sr[1]], sr + first, first + sr[::-1]):
        rows = {r["label"]: r for r in _gcs(order * 2)}
        assert sorted(rows) == ["D1-S1", "D1-S2"], sorted(rows)
        assert abs(rows["D1-S1"]["lat"] - a) < 2e-6 and abs(rows["D1-S2"]["lat"] - b) < 2e-6


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f()
            print("ok ", n)
