#!/usr/bin/env python3
"""Error explanations: every message names a cause and a fix, and never invents one."""
import os
import sys
import tempfile
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [REPO_ROOT, os.path.join(REPO_ROOT, "tests")]

from PyQt5.QtWidgets import QApplication

import control_centre as cc
from fake_copter import FakeCopter
from gcs import error_help as eh
from gcs import flight_logic as fl
from gcs import single_flight_logic as sfl
from gcs.drone_hub import SharedDroneHub
from gcs.service_page import ServicePage
from gcs.single_flight_page import SingleFlightPage

YAW = "Arm: Yaw (RC4) is not neutral"


def test_drone_texts():
    for raw, word in ((YAW, "stick"), ("Arm: Throttle (RC3) is not neutral", "stick"), ("Arm: Throttle too high", "throttle"),
                      ("PreArm: Hardware safety switch", "safety switch"), ("PreArm: Fence requires position", "GPS"),
                      ("PreArm: Compass not calibrated", "compass"), ("PreArm: Vehicle outside fence", "outside"),
                      ("PreArm: Battery 1 below minimum arming voltage", "battery"), ("PreArm: Need 3D Fix", "GPS"),
                      ("Mode change to GUIDED failed: requires position", "GPS"), ("PreArm: Logging failed", "log")):
        cause, fix = eh.explain_drone_text(raw)
        assert word.lower() in cause.lower() and fix, (raw, cause)
        assert fl.translate_prearm_message(raw) == (cause, fix)
    # Whole words only: "against" is not INS, "force" is not RC
    assert eh.explain_drone_text("PreArm: something against force") is None


def test_command_failures():
    t = eh.explain_failure(400, "FAILED", [YAW], label="ARM", rc=[1500, 1500, 1100, 1650])
    assert YAW in t and "CAUSE" in t and "FIX" in t and "RC4 is 1650 now" in t, t
    t = eh.explain_failure(400, "FAILED", [])
    assert "no reason was received" in t and "CAUSE" not in t, t          # nothing invented
    assert "NOT known" in eh.explain_failure(400, "NO REPLY")
    assert "Nothing was sent" in eh.explain_failure(400, "NO LINK")
    assert "flying" in eh.explain_failure(400, "FAILED", label="DISARM")
    unknown = eh.explain_failure(400, "FAILED", ["Arm: Zorp"])
    assert "Arm: Zorp" in unknown and "CAUSE" not in unknown
    assert not eh.is_reason_text(400, "EKF3 IMU0 is using GPS") and eh.is_reason_text(400, YAW)
    for n in range(1, 16):
        assert str(n) in eh.mission_result_text(n) and "UNKNOWN" not in eh.mission_result_text(n)
    for m in ("NO REPLY", "NO LINK", "SEND ERR: x", "MISMATCH: wrote 1, read back 2"):
        assert eh.explain_param_failure(m), m


def test_link_reasons():
    p = "udpout:192.0.2.1:19856"
    for snap, word in (({"port": p}, "no data has ever arrived"), ({"port": p, "last_rx_age_s": 9.0}, "nothing has arrived for 9 s"),
                       ({"port": "/dev/ttyUSB0", "last_open_error": "[Errno 13] Permission denied"}, "dialout"),
                       ({"port": "/dev/ttyUSB0", "last_open_error": "[Errno 2] could not open port: No such file or directory"}, "FIND DRONES"),
                       ({"port": p, "last_open_error": "[Errno 98] Address already in use"}, "Another program"),
                       ({"port": p, "identity_error": "Unknown sysid 7 (expected 1 or 2)", "last_rx_age_s": 0.1}, "SYSID_THISMAV")):
        assert word in eh.explain_link(snap), (snap, eh.explain_link(snap))


def test_every_lock_line_is_explained():
    """Collect real lock lines from the real gate, so that a new or reworded line without help fails here."""
    base = dict(did=1, is_simulator=False, link_ok=False, identity_error="x", medium="network", hm30_confirmed=False,
                usb_looks_like_fc=False, continuous_link_s=1.0, rc_channels=[], rc_failsafe_active=True,
                conf_state=sfl.DroneConfirmationState(), gps_fix="", satellites=3, prearm_messages=[YAW], battery_pct=10.0,
                params={"SYSID_MYGCS": 255.0}, backup_ts_str="", backup_full=False, backup_params={}, other_link_ok=True,
                other_armed=True, stale=["GPS"], prearm_ok=False, airborne="UNKNOWN")
    items, warns = map(set, sfl.evaluate_single_flight(**base))
    now = sfl.now_timestamp_str()
    for patch in ({"prearm_ok": None, "prearm_messages": []}, {"battery_v": 22.0}, {"battery_v": 25.0, "battery_cells": 4},
                  {"backup_ts_str": now, "backup_full": True, "backup_params": {"A": 1.0}, "params": {"A": 2.0},
                   "backup_params_unread": 2}, {"airborne": "AIR"}, {"usb_looks_like_fc": True}, {"serial_unknown": True},
                  {"hdop": None}, {"hdop": 9.0}):
        b, w = sfl.evaluate_single_flight(**dict(base, **patch))
        items |= set(b)
        warns |= set(w)
    for it in items | warns:
        why, fix = eh.explain_lock_item(it, "network", "udpout:x")
        assert why and fix, it
    for it in items:                     # every blocker has a button to a page that exists
        assert eh.lock_item_page(it) in ("CONNECT", "CHECK", "FLY", "THE OTHER DRONE", "SERVICE > 1. Sensors",
                                         "SERVICE > 2. Parameters"), it
    assert len(items) > 15 and len(warns) > 10, (items, warns)
    assert "tick 'Confirm HM30'" in eh.explain_lock_item("HM30 radio not confirmed", "network", "udpout:192.168.144.12:19856")[1]
    assert str(sfl.GCS_SYSID) in eh.explain_lock_item("SYSID_MYGCS = 255, must be 254", "", "")[1]


def test_pages_show_the_drones_reason():
    app = QApplication.instance() or QApplication(sys.argv)
    td = tempfile.mkdtemp(prefix="errhelp_")
    d = FakeCopter(14990, simulator=True, volts=12.6, hb_hz=5.0)
    hub = SharedDroneHub({1: "udpin:127.0.0.1:14990", 2: ""}, logger=cc.SessionLogger(td, {}),
                         event_cb=lambda *_: None, on_first_takeoff=lambda *_: None)
    hub.start()
    page, svc = SingleFlightPage(hub), ServicePage(hub)

    def wait(pred, t=8.0):
        end = time.monotonic() + t
        while time.monotonic() < end and not pred():
            app.processEvents()
            time.sleep(0.02)
        return pred()
    try:
        assert wait(lambda: page._checks_for(1) == ([], [])), page._checks_for(1)
        d.refuse = {400}
        d.on_cmd = lambda c, m: d.text(YAW, 2) if c == 400 else None
        page._on_arm_clicked()
        assert wait(lambda: YAW in page.lbl_why.text()), page.lbl_why.text()
        assert "CAUSE" in page.lbl_why.text() and not page.lbl_why.isHidden() and not d.armed
        assert wait(lambda: not hub.active_run(1))
        svc._do_cmd(1, "ARM", 400, tag="arm", p1=1)
        assert wait(lambda: YAW in svc.lbl_reply.text() and "FIX" in svc.lbl_reply.text()), svc.lbl_reply.text()
        # A later success must not keep showing the old reason
        d.refuse, d.on_cmd = set(), None
        page._on_arm_clicked()
        assert wait(lambda: d.armed and page.lbl_why.isHidden()), page.lbl_why.text()
        shot = os.environ.get("ERR_SHOT")
        if shot:
            d.armed = False
            page._why[1] = eh.explain_failure(400, "FAILED", [YAW], label="ARM", rc=[1500, 1500, 1100, 1650])
            hub.is_proven_sim = lambda _d: False
            hub.conn_info[1].update(medium="network")
            page.resize(1366, 900); page.show(); wait(lambda: False, 1.0); page.grab().save(shot)
            print(page.lbl_warnings.text())
    finally:
        page.timer.stop(); svc.timer.stop(); hub.stop(); d.stop()


if __name__ == "__main__":
    rc = 0
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            try:
                f(); print("PASS", n, flush=True)
            except Exception as e:
                import traceback
                traceback.print_exc(); print("FAIL", n, e, flush=True); rc = 1
    sys.stdout.flush()
    os._exit(rc)
