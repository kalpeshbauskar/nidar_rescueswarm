#!/usr/bin/env python3
"""BEFORE FLIGHT ticks on the CHECK page: warnings only, separate for each drone, reset after landing. Fake drones only."""
import os
import sys
import tempfile

os.environ["HOME"] = tempfile.mkdtemp(prefix="before_")
os.environ.setdefault("RF_PORT", "18800")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_review_findings as rf
from test_review_findings import Rig, pump
from gcs import theme
from gcs.before_flight import ITEMS
from gcs.check_page import CheckPage

theme.apply(rf.APP)


def lines(r, did=1):
    return [w for w in r.page._checks_for(did)[1] if w.startswith("BEFORE FLIGHT")]


def test_ticks():
    r = Rig()
    check = None
    try:
        check = CheckPage(hub=r.hub)
        check.resize(1300, 700)
        check.show()
        ticks = check.cards[1].before
        assert len(ticks) == len(ITEMS) == 5
        for word in ("strapped", "connector", "Pull and shake", "ropellers", "Arms locked", "Area clear"):
            assert any(word in t.text() for t in ticks.values()), word
        for d in (1, 2):
            r.hub.before_flight[d].clear()
        pump(0.6)
        assert not any(t.isChecked() for t in ticks.values())
        assert len(lines(r)) == 1 and "Area clear" in lines(r)[0]
        assert r.page._checks_for(1)[0] == [], "a tick must never block"
        for t in ticks.values():
            t.click()
        pump(0.6)
        assert lines(r) == [] and len(r.hub.before_flight[1]) == 5 and not r.hub.before_flight[2]
        next(iter(ticks.values())).click()
        pump(0.6)
        assert len(lines(r)) == 1 and "Area clear" not in lines(r)[0], lines(r)
        next(iter(ticks.values())).click()
        # arming alone (bench) keeps them, a flight resets them after landing, not before
        r.d.armed = True
        pump(1.2)
        r.d.armed = False
        pump(1.2)
        assert lines(r) == []
        r.d.armed, r.d.landed, r.d.alt = True, False, 5.0
        assert pump(5, lambda: r.hub.drones[1].snapshot()["had_flight"])
        assert len(r.hub.before_flight[1]) == 5
        r.d.alt, r.d.landed, r.d.armed = 0.0, True, False
        assert pump(5, lambda: len(lines(r)) == 1 and not any(t.isChecked() for t in ticks.values())), lines(r)
        # the next flight starts new: ticks made now survive a bench arm
        r.tick_before_flight()
        r.d.armed = True
        pump(1.2)
        r.d.armed = False
        pump(1.2)
        assert lines(r) == []
    finally:
        if check:
            check.shutdown()
            check.close()
        r.close()


def test_simulator_has_none():
    r = Rig(real=False)
    try:
        r.hub.before_flight[1].clear()
        assert pump(8, lambda: r.hub.is_proven_sim(1)) and lines(r) == []
    finally:
        r.close()


if __name__ == "__main__":
    for f in (test_ticks, test_simulator_has_none):
        f()
        print("PASS", f.__name__, flush=True)
    os._exit(0)
