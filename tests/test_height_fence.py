#!/usr/bin/env python3
"""Heights up to 500 m, the warning above 120 m, and EDIT FENCE. Fake drones only."""
import os
import sys
import tempfile
import time

os.environ["HOME"] = tempfile.mkdtemp(prefix="fence_")
os.environ.setdefault("RF_PORT", "18600")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_review_findings import Rig, pump
from gcs import single_flight_logic as sfl


def close(r):
    for n in ("close", "stop"):
        if hasattr(r, n):
            return getattr(r, n)()


def test_heights():
    assert sfl.high_flight_warning(120.0) == "" and "120" in sfl.high_flight_warning(120.5)
    r = Rig()
    try:
        p = r.page
        for box in (p.sp_alt, p.sp_sm_alt):
            box.setValue(900)
            assert box.value() == 500.0
        for h, n in ((120.0, 0), (121.0, 1)):
            p.sp_alt.setValue(h)
            assert sum("above 120 m" in w for w in p._action_warnings(1, "TAKE OFF")) == n, h
            p.sp_sm_alt.setValue(h)
            assert sum("above 120 m" in w for w in p._action_warnings(1, "START MISSION")) == n, h
        p.sp_alt.setValue(300.0)
        blocks, warns = p._checks_for(1, "TAKE OFF")
        assert not blocks and any("above 120 m" in w for w in warns)          # a warning, never a blocker
    finally:
        close(r)


def test_edit_fence():
    r = Rig()
    try:
        p = r.page
        assert p.btn_fence.isEnabled() and p.btn_sm_fence.isEnabled()
        p.btn_fence.click()
        d = p.fence_dialog
        assert d.isVisible() and not d.isModal(), "LAND and ABORT must stay usable"
        assert (d.boxes["FENCE_ALT_MAX"].value(), d.boxes["FENCE_RADIUS"].value(), d.boxes["RTL_ALT"].value()) == (50.0, 150.0, 15.0)
        d.boxes["FENCE_ALT_MAX"].setValue(80.0)
        d.boxes["RTL_ALT"].setValue(22.0)
        d.btn_write.click()
        assert pump(6, lambda: "CONFIRMED" in d.lbl_result.text()), d.lbl_result.text()
        assert r.d.param_sets == [("FENCE_ALT_MAX", 80.0), ("RTL_ALT", 2200.0)]          # only what changed, RTL_ALT in cm
        assert r.hub.service_snapshot(1)["params"]["RTL_ALT"] == 2200.0
        # the return height above the fence: a warning before writing
        d.boxes["RTL_ALT"].setValue(90.0)
        assert "RTL_ALT" in d.lbl_warn.text()
        # the drone keeps another value: not confirmed
        r.d.param_locked.add("FENCE_RADIUS")
        d.boxes["RTL_ALT"].setValue(22.0)
        d.boxes["FENCE_RADIUS"].setValue(60.0)
        d.btn_write.click()
        assert pump(8, lambda: "NOT CONFIRMED" in d.lbl_result.text()), d.lbl_result.text()
        # armed: nothing is written, also when it arms between two writes
        r.d.armed = True
        assert pump(4, lambda: not d.btn_write.isEnabled())
        n = len(r.d.param_sets)
        d.btn_write.click()
        ok, txt = d.write_values(1, {"FENCE_ALT_MAX": 90.0})
        assert not ok and "ARMED" in txt and len(r.d.param_sets) == n
        assert pump(3, lambda: not p.btn_fence.isEnabled())
        r.d.armed = False
        assert pump(4, lambda: d.btn_write.isEnabled())
        # RTL_ALT 0 (= keep the present height) does not fit the box: it is never changed without a click in the box
        d.boxes["FENCE_RADIUS"].setValue(150.0)
        n = len(r.d.param_sets)
        r.d.params["RTL_ALT"] = 0.0
        r.hub.refresh_params(1)
        assert pump(4, lambda: "now 0 m" in d.now["RTL_ALT"].text())
        d.btn_write.click()
        pump(1)
        assert len(r.d.param_sets) == n and "Nothing changed" in d.lbl_result.text(), r.d.param_sets
        # it writes to the drone it was opened for
        assert "DRONE 1" in d.windowTitle()
    finally:
        close(r)


if __name__ == "__main__":
    for f in (test_heights, test_edit_fence):
        f()
        print("PASS", f.__name__, flush=True)
    os._exit(0)
