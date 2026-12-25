#!/usr/bin/env python3
"""Which GPS does the drone use? Rules of ArduCopter 4.4.4 AP_GPS::update_primary. Fake drones only."""
import os
import sys
import tempfile

os.environ["HOME"] = tempfile.mkdtemp(prefix="gps_")
os.environ.setdefault("RF_PORT", "18700")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_review_findings import Rig, pump
from gcs import flight_logic as fl
from gcs.gps_choice import GpsChoice


def run(steps, **params):
    """steps: (seconds, (fix, sats, hdop) of GPS1, the same of GPS2 or None). Returns the choice after each step."""
    g, out, t = GpsChoice(), [], 0.0
    p = {"GPS_AUTO_SWITCH": 1.0, "GPS_PRIMARY": 0.0, "GPS_TYPE": 1.0, "GPS_TYPE2": 1.0, **params}
    for secs, a, b in steps:
        for _ in range(int(secs)):
            t += 1.0
            g.update(1, *a, now=t, params=p)
            if b is not None:
                g.update(2, *b, now=t, params=p)
        c = g.choice(t, p)
        out.append((c["used"], c["fix"], c["sats"], c["hdop"], c["sure"]))
    return out


def test_rules():
    good, poor = (3, 20, 0.6), (3, 8, 2.0)
    # 0 = always GPS_PRIMARY, also when it is the worse one
    assert run([(1, poor, good)], GPS_AUTO_SWITCH=0.0) == [("GPS1", 3, 8, 2.0, True)]
    assert run([(1, poor, good)], GPS_AUTO_SWITCH=0.0, GPS_PRIMARY=1.0) == [("GPS2", 3, 20, 0.6, True)]
    assert run([(1, good, None)], GPS_AUTO_SWITCH=0.0, GPS_PRIMARY=1.0, GPS_TYPE2=0.0)[0][0] == "GPS1"      # not fitted
    # 4 = GPS_PRIMARY while it has a 3D fix, else the best
    r = run([(1, good, poor), (1, good, (1, 3, 9.9))], GPS_AUTO_SWITCH=4.0, GPS_PRIMARY=1.0)
    assert [x[0] for x in r] == ["GPS2", "GPS1"] and r[0][4]
    # 1 = best: a higher fix at once; more satellites only after 5 s (2 more) or 20 s (1 more)
    assert run([(1, poor, (6, 9, 0.7))])[0] == ("GPS2", 6, 9, 0.7, True)
    r = run([(25, (3, 12, .8), (3, 12, .8)), (1, (3, 12, .8), (3, 13, .8)), (1, (3, 14, .8), (3, 13, .8)), (22, (3, 14, .8), (3, 13, .8))])
    assert [x[0] for x in r] == ["GPS1", "GPS2", "GPS2", "GPS1"], r
    assert r[0][4] is False, "equal fix: only an estimate"
    # 2 = blend: ArduCopter reports the best fix, satellites and HDOP of the two
    assert run([(1, (3, 12, .9), (6, 10, .7))], GPS_AUTO_SWITCH=2.0)[0][:4] == ("GPS1+GPS2", 6, 12, .7)
    assert run([(1, (3, 12, .9), (1, 0, 99.0))], GPS_AUTO_SWITCH=2.0)[0][0] == "GPS1"
    # RTK moving base pair: always the base
    assert run([(1, (3, 12, .9), (6, 20, .5))], GPS_TYPE=17.0, GPS_TYPE2=18.0)[0][:2] == ("GPS1", 3)
    # one GPS only
    assert run([(1, good, None)])[0] == ("GPS1", 3, 20, 0.6, True)


def test_gps2_stops():
    g, p = GpsChoice(), {"GPS_AUTO_SWITCH": 1.0, "GPS_TYPE2": 1.0}
    g.update(2, 6, 20, 0.5, now=1.0, params=p)
    g.update(1, 3, 12, 0.9, now=1.0, params=p)
    assert g.choice(1.0, p)["used"] == "GPS2"
    g.update(1, 3, 12, 0.9, now=9.0, params=p)
    c = g.choice(9.0, p)
    assert (c["used"], c["sats"]) == ("GPS1", 12), "old GPS2 numbers used"


def test_on_the_pages():
    r = Rig(params={"GPS_AUTO_SWITCH": 0.0, "GPS_PRIMARY": 1.0, "GPS_TYPE": 1.0, "GPS_TYPE2": 1.0}, ready=False)
    try:
        r.d.sats, r.d.eph = 5, 300                      # GPS1 is bad, but the drone uses GPS2
        r.d.sats2 = 17
        snap = lambda: r.hub.service_snapshot(1)
        assert pump(8, lambda: snap()["telemetry"]["satellites"] == 17 and snap()["hdop"] == 0.8), snap()["telemetry"]["satellites"]
        text = r.page.live_panel.nvals["gps"].text
        assert pump(3, lambda: "GPS1 5 | GPS2 17" in text() and "USES GPS2" in text()), text()
        _b, warns = r.page._basic_checks(1)
        assert not [w for w in warns if w.startswith(("Satellites", "HDOP"))], warns
        full = fl.gps_full_text(snap())
        assert "GPS1: 3D FIX, 5 sats, HDOP 3.00" in full and "GPS2: 3D FIX, 17 sats, HDOP 0.80" in full and "uses GPS2" in full, full
        _ok, groups = fl.evaluate_grouped_checks(1, service_snap=snap(), legacy_checks=[], cells=6, is_simulator=False, rec_status={})
        rows = {k: (st, det) for _g, rr in groups for k, _t, st, det in rr}
        assert rows["pos_sats"][0] == fl.STATUS_GOOD and "uses GPS2" in rows["pos_fix"][1], rows["pos_fix"]
        r.d.sats2 = 6                                   # and the other way round: the used one is bad
        r.d.sats = 20
        assert pump(6, lambda: any(w.startswith("Satellites 6") for w in r.page._basic_checks(1)[1]))
    finally:
        r.close()


if __name__ == "__main__":
    for f in (test_rules, test_gps2_stops, test_on_the_pages):
        f()
        print("PASS", f.__name__, flush=True)
    os._exit(0)
