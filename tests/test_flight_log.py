#!/usr/bin/env python3
"""Every flight from arm to disarm is recorded, manual ones too, and shown in REPORT. Fake drones only."""
import json
import os
import sys
import tempfile

os.environ["HOME"] = tempfile.mkdtemp(prefix="flights_")
os.environ.setdefault("RF_PORT", "18900")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_review_findings as rf
from test_review_findings import Rig, pump
from gcs import flight_log as flog
from gcs import report_page as rp
from gcs import theme

theme.apply(rf.APP)


def test_manual_flight():
    r = Rig()
    try:
        log, d = r.hub.flight_log, r.d
        assert log.recent() == []
        d.armed = True                                                   # the pilot arms with the sticks
        assert pump(4, lambda: len(log.recent()) == 1)
        assert log.recent()[0]["ended"] == "" and log.recent()[0]["armed_by"] == "pilot"
        d.landed, d.alt, d.volts = False, 12.5, 23.1
        pump(2.5)
        d.volts, d.alt = 24.0, 6.0
        d.pilot("ALT_HOLD")
        d._send(d.conn.mav.statustext_encode(3, b"EKF variance"))
        d._send(d.conn.mav.statustext_encode(6, b"just some info"))
        d._send(d.conn.mav.statustext_encode(3, b"EKF variance"))        # repeated: one line
        pump(2.5)
        d.alt, d.landed, d.armed = 0.0, True, False
        assert pump(4, lambda: log.recent()[0]["ended"] == "DISARMED")
        f = log.recent()[0]
        assert f["took_off"] and f["max_alt_m"] == 12.5 and f["min_v"] == 23.1 and f["max_a"] == 0.5, f
        assert [m["mode"] for m in f["modes"]] == ["LOITER", "ALT_HOLD"] and 4 <= f["seconds"] <= 9, f
        assert [w["text"] for w in f["warnings"]] == ["EKF variance"] and not f["simulator"]
        # saved as a file, read by the next GCS
        names = os.listdir(flog.DEFAULT_DIR)
        assert len(names) == 1 and flog.FlightLog().recent()[0]["max_alt_m"] == 12.5
        # REPORT
        _rep, text = rp.build_report_data(r.hub.drones[1].snapshot(), r.hub.drones[2].snapshot(), [], [], None,
                                          {"flights": log.recent()})
        for w in ("12.5 m", "23.1 V", "LOITER > ALT_HOLD", "EKF variance", "DISARMED"):
            assert w in text, (w, text)
        page = rp.ReportPage(r.logger)
        page.refresh_ui(r.hub.drones[1].snapshot(), r.hub.drones[2].snapshot(), [], [], None, extra={"flights": log.recent()})
        assert page.flight_table.rowCount() == 1 and "12.5 m" in page.flight_table.item(0, 3).text()
        # a bench arm is a record too, but not a flight in the air
        d.armed = True
        pump(1.5)
        d.armed = False
        assert pump(4, lambda: len(log.recent()) == 2 and log.recent()[0]["ended"])
        assert not log.recent()[0]["took_off"]
        # a motor test makes the drone report ARMED: no record
        r.hub.arm_origin[1] = "motor_test"
        d.armed = True
        pump(1.5)
        d.armed = False
        pump(1.5)
        assert len(log.recent()) == 2
    finally:
        r.close()


def test_link_gap_and_restart():
    r = Rig()
    try:
        d, log = r.d, r.hub.flight_log
        d.armed, d.landed, d.alt = True, False, 5.0
        assert pump(5, lambda: log.recent() and log.recent()[0]["took_off"])
        assert pump(5, lambda: r.hub.air_state(1) == "AIR")              # the drone's own "in the air" comes a little later
        pump(0.6)
        n = len(log.recent())
        d.link_up = False
        pump(3.5)
        d.link_up = True
        assert pump(5, lambda: r.hub.drones[1].is_link_ok())
        assert len(log.recent()) == n, "a radio gap must not make a second flight"
        assert "DATA LOST IN FLIGHT" in str(log.recent()[0]["warnings"])
    finally:
        r.close()                                                        # the GCS closes in the air
    assert flog.FlightLog().recent()[0]["ended"].startswith("GCS CLOSED")
    name = sorted(os.listdir(flog.DEFAULT_DIR))[-1]                      # the GCS was killed: nothing closed the record
    path = os.path.join(flog.DEFAULT_DIR, name)
    with open(path, encoding="utf-8") as f:
        rec = json.load(f)
    rec["ended"] = ""
    with open(path, "w", encoding="utf-8") as f:
        json.dump(rec, f)
    assert "NOT CLOSED" in flog.FlightLog().recent()[0]["ended"]


if __name__ == "__main__":
    for f in (test_manual_flight, test_link_gap_and_restart):
        f()
        print("PASS", f.__name__, flush=True)
    os._exit(0)
