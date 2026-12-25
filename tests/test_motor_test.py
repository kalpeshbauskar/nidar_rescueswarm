#!/usr/bin/env python3
"""TEST ALL MOTORS on SERVICE > Arm & Tests. Fake drones only: real page, real hub, no serial port, no real motor.

Usage: test_motor_test.py [name part ...]"""
import json
import os
import subprocess
import sys
import tempfile
import time

GROUPS = ("tables", "logic", "all", "stop", "check", "frame", "single", "answers")
if __name__ == "__main__" and len(sys.argv) == 1:
    ps = [subprocess.Popen([sys.executable, os.path.abspath(__file__), n], env=dict(
        os.environ, HOME=tempfile.mkdtemp(prefix="motor_"), MT_PORT=str(17600 + 40 * i),
        PYTHONUSERBASE=os.environ.get("PYTHONUSERBASE") or os.path.expanduser("~/.local"))) for i, n in enumerate(GROUPS)]
    bad = [n for n, p in zip(GROUPS, ps) if p.wait()]
    print("MOTOR TEST TESTS FAILED: " + ", ".join(bad) if bad else "ALL MOTOR TEST TESTS PASSED", flush=True)
    sys.exit(1 if bad else 0)

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path[:0] = [os.path.dirname(os.path.abspath(__file__)), os.path.dirname(os.path.dirname(os.path.abspath(__file__)))]
from fake_copter import FakeCopter
from PyQt5.QtWidgets import QApplication, QMessageBox

import control_centre as cc
from gcs import motor_test as mt
from gcs import report_page as rp
from gcs import theme
from gcs.drone_hub import SharedDroneHub
from gcs.service_page import ServicePage

APP = QApplication.instance() or QApplication([])
theme.apply(APP)
mt.DEFAULT_DIR = tempfile.mkdtemp(prefix="motor_results_")       # never the operator's own results
_port = [int(os.environ.get("MT_PORT", "17600"))]
BOXES = []
ANSWER = {"value": QMessageBox.Yes, "hook": None}


def _box(parent, title="", text="", *a, **k):
    BOXES.append((title, text))
    if ANSWER["hook"]:
        ANSWER["hook"]()
    return ANSWER["value"]


for _n in ("question", "warning", "information", "critical"):
    setattr(QMessageBox, _n, staticmethod(_box))


def pump(s, until=None):
    end = time.monotonic() + s
    while time.monotonic() < end:
        APP.processEvents()
        if until and until():
            return True
        time.sleep(0.01)
    return bool(until and until())


class Rig:
    def __init__(self, two=False, dur=1.0, pause=1.0, **kw):
        BOXES.clear()
        ANSWER.update(value=QMessageBox.Yes, hook=None)
        self.drones, ports = {}, {1: "", 2: ""}
        for did in ((1, 2) if two else (1,)):
            _port[0] += 1
            ports[did] = f"udpin:127.0.0.1:{_port[0]}"
            self.drones[did] = FakeCopter(_port[0], did, hb_hz=4.0, **kw)
        self.d = self.drones[1]
        self.tmp = tempfile.mkdtemp(prefix="mt_")
        self.logger = cc.SessionLogger(self.tmp, {})
        self.hub = SharedDroneHub(ports, self.logger, lambda *_: None, lambda *_: None)
        self.hub.start()
        self.page = ServicePage(self.hub, backup_dir=self.tmp)
        self.page.resize(1366, 768)
        self.page.show()
        p = self.page
        assert pump(8, lambda: all(self.hub.drones[d].is_link_ok() for d in self.drones)
                    and p.btn_test_all.isEnabled() and "FRAME_TYPE" in self.hub.service_snapshot(1)["params"]), "not ready"
        p.sp_motor_dur.setValue(dur)
        p.sp_motor_pause.setValue(pause)
        p.chk_props_off.setChecked(True)
        pump(0.3)

    def start(self):
        self.page.btn_test_all.click()

    def ran(self):
        return [x[1] for x in self.d.motor_log]

    def running(self):
        return bool(self.page.motor_run and self.page.motor_run.alive())

    def finished(self, s=30):
        assert pump(s, lambda: not self.running()), self.page.lbl_motor_now.text()
        pump(0.3)

    def rec(self, did=1):
        return mt.latest(did)

    def close(self):
        self.page.close()
        self.hub.stop()
        for d in self.drones.values():
            d.stop()


# ---------------------------------------------------------------- tables and logic
def test_tables_match_the_ardupilot_source():
    import ap_motor_source
    if not os.path.isdir(ap_motor_source.SRC):
        print("  SKIPPED: no ArduCopter source on this PC")
        return
    src = ap_motor_source.parse()
    assert len(src) >= 30 and src == mt.FRAMES, set(src) ^ set(mt.FRAMES)
    with open(os.path.join(ap_motor_source.SRC, "AP_MotorsTri.cpp"), encoding="utf-8") as f:
        tri = f.read().split("_output_test_seq")[1]
    for _a, _d, order, num in mt.TRI:
        assert f"rc_write(AP_MOTORS_MOT_{num}" in tri.split(f"case {order}:")[1].split("break")[0]


def test_tables_orders_and_names():
    x = mt.frame_from_params({"FRAME_CLASS": 1.0, "FRAME_TYPE": 1.0})
    assert [(m.order, m.number) for m in x.motors] == [(1, 1), (2, 4), (3, 2), (4, 3)]
    assert [m.name for m in x.motors] == ["FRONT RIGHT (Motor 1)", "BACK RIGHT (Motor 4)",
                                          "BACK LEFT (Motor 2)", "FRONT LEFT (Motor 3)"]
    assert [m.turn for m in x.motors] == ["CCW", "CW", "CCW", "CW"] and "QUAD X" in x.text
    for (cls, typ), rows in mt.FRAMES.items():
        f = mt.frame_from_params({"FRAME_CLASS": cls, "FRAME_TYPE": 77 if typ is None else typ})
        assert f.known and [m.order for m in f.motors] == list(range(1, len(rows) + 1))
        names = [m.name for m in f.motors]
        assert len(set(m.position for m in f.motors)) == len(names), names      # every motor can be told apart
    tri = mt.frame_from_params({"FRAME_CLASS": 7, "FRAME_TYPE": 0})
    assert [(m.order, m.number) for m in tri.motors] == [(1, 1), (2, 4), (4, 2)]        # 3 is the tail servo


def test_logic_unknown_frame():
    for p in ({}, {"FRAME_CLASS": 15.0, "FRAME_TYPE": 0.0}, {"FRAME_CLASS": 1.0, "FRAME_TYPE": 11.0}, {"FRAME_CLASS": 1.0}):
        f = mt.frame_from_params(p)
        assert not f.known and not f.motors, p
        p2 = dict({f"SERVO{i}_FUNCTION": 0.0 for i in range(1, 17)}, **p)
        p2.update({f"SERVO{i}_FUNCTION": 32.0 + i for i in range(1, 7)})
        f = mt.frame_from_params(p2)
        assert not f.known and [m.name for m in f.motors] == [f"Test position {i}" for i in range(1, 7)]


def test_logic_hint_marks_only_a_clear_difference():
    def rows(amps, vibs):
        return [{"order": i, "amps": a, "vibration": v} for i, (a, v) in enumerate(zip(amps, vibs), 1)]
    assert mt.hints(rows([.6, .65, .55, .6], [5, 6, 5, 5])) == {}
    h = mt.hints(rows([.6, .65, 2.0, .6], [5, 6, 5, 30]))
    assert sorted(h) == [3, 4] and "current" in h[3] and "vibration" in h[4]
    assert mt.hints(rows([.6, 5, None, None], [None] * 4)) == {}        # two motors cannot show which one differs


def test_logic_verdict():
    q = dict(right_motor=True, right_direction=True, smooth=True, hot=False)
    assert mt.verdict({**q, "ran": True}) == mt.OK
    for k in q:
        assert mt.verdict({**q, "ran": True, k: not q[k]}) == mt.NOT_OK
        assert mt.verdict({**q, "ran": True, k: None}) == mt.NOT_TESTED
    assert mt.verdict({**q, "ran": False}) == mt.NOT_TESTED


# ---------------------------------------------------------------- the whole sequence
def test_all_motors_one_at_a_time():
    r = Rig(dur=1.2, pause=1.5)
    try:
        p = r.page
        assert p.sp_motor_thr.value() == 15.0
        r.start()
        seen = []

        def look():
            if r.d.motor:
                t = p.lbl_motor_now.text()
                if t not in seen:
                    seen.append(t)
                    lit = p.motor_picture.running
                    assert lit is None or lit == r.d.motor[0] or r.d.motor[0] - lit == 1
            return not r.running()
        assert pump(40, look)
        assert r.ran() == [1, 2, 3, 4]
        for name in ("FRONT RIGHT (Motor 1)", "BACK RIGHT (Motor 4)", "BACK LEFT (Motor 2)", "FRONT LEFT (Motor 3)"):
            assert any(name in t and "RUNNING" in t for t in seen), (name, seen)
        assert [x[2:] for x in r.d.motor_log] == [(15.0, 1.2000000476837158)] * 4
        for a, b in zip(r.d.motor_log, r.d.motor_log[1:]):
            assert b[0] - a[0] >= 1.2 + 1.4, "pause too short"
        assert len(BOXES) == 1, BOXES                                       # one popup at the start
        for w in ("PROPELLERS OFF?", "Drone held down?", "Everyone clear?"):
            assert w in BOXES[0][1]
        assert not [c for c in r.d.cmds if c[1] == 400], "ARM was sent"
        rec = r.rec()
        assert [m["ran"] for m in rec["motors"]] == [True] * 4 and rec["ended"] == "FINISHED"
        assert all(0.4 < m["amps"] < 0.8 and m["vibration"] > 4 for m in rec["motors"]), rec["motors"]
        assert rec["drone"] == 1 and rec["settings"]["throttle_pct"] == 15.0 and rec["settings"]["frame"].startswith("QUAD X")
        assert r.hub.active_run(1) == ""
    finally:
        r.close()


def test_all_defaults():
    hub = SharedDroneHub({1: "", 2: ""}, cc.SessionLogger(tempfile.mkdtemp(), {}), lambda *_: None, lambda *_: None)
    p = ServicePage(hub, backup_dir=tempfile.mkdtemp())
    assert (p.sp_motor_thr.value(), p.sp_motor_dur.value(), p.sp_motor_pause.value()) == (15.0, 2.0, 3.0)
    p.close()
    hub.stop()


# ---------------------------------------------------------------- stopping
def _until_motor(r, order):
    assert pump(20, lambda: r.d.motor and r.d.motor[0] == order), r.ran()


def test_stop_button():
    r = Rig(dur=4.0)
    try:
        r.start()
        _until_motor(r, 2)
        pump(0.3)
        t0 = time.monotonic()
        r.page.btn_motor_stop.click()
        assert pump(1.0, lambda: r.d.motor is None), "motor still turns"
        assert time.monotonic() - t0 < 0.5
        r.finished()
        pump(4)
        assert r.ran() == [1, 2] and "STOPPED" in r.page.lbl_motor_now.text()
        assert "MOTOR STOP" in r.rec()["ended"]
    finally:
        r.close()


def test_stop_in_the_pause():
    r = Rig(dur=0.5, pause=3.0)
    try:
        r.start()
        assert pump(10, lambda: r.ran() == [1] and r.d.motor is None)
        r.page.btn_motor_stop.click()
        r.finished()
        pump(4)
        assert r.ran() == [1]
    finally:
        r.close()


def test_stop_link_lost():
    r = Rig(dur=5.0)
    try:
        r.start()
        _until_motor(r, 1)
        assert pump(2, lambda: "RUNNING" in r.page.lbl_motor_now.text())
        r.d.mute = True                                                  # the drone still hears us
        assert pump(4.5, lambda: r.d.motor is None), "no stop sent"
        r.d.mute = False
        r.finished()
        pump(4)
        assert r.ran() == [1] and "link" in r.rec()["ended"].lower(), (r.ran(), r.rec()["ended"])
    finally:
        r.close()


def test_stop_refused():
    r = Rig()
    try:
        r.start()
        _until_motor(r, 1)
        r.d.refuse.add(209)
        r.finished()
        pump(3)
        assert r.ran() == [1] and "REFUSED" in r.page.lbl_motor_now.text().upper(), r.page.lbl_motor_now.text()
        assert [m["ran"] for m in r.rec()["motors"]] == [True, False, False, False]
        assert len([c for c in r.d.cmds if c[1] == 209 and c[2] == 2]) == 1, "sent again by itself"
    finally:
        r.close()


# ---------------------------------------------------------------- checks before every motor
def test_check_before_start():
    r = Rig(two=True)
    try:
        r.page.chk_props_off.setChecked(False)
        r.start()
        assert "PROPELLERS" in BOXES[-1][1] and not r.ran()
        r.page.chk_props_off.setChecked(True)
        ANSWER["value"] = QMessageBox.No
        r.start()
        pump(1)
        assert not r.ran()
        ANSWER.update(value=QMessageBox.Yes, hook=lambda: r.page.chk_props_off.setChecked(False))    # while the box is open
        r.start()
        pump(1)
        assert not r.ran()
    finally:
        r.close()


def _stops_before_motor_2(change, word):
    r = Rig(two=True, dur=0.6, pause=2.0)
    try:
        r.start()
        assert pump(10, lambda: r.ran() == [1] and r.d.motor is None)
        change(r)
        r.finished()
        pump(3)
        assert r.ran() == [1] and word in r.rec()["ended"], (r.ran(), r.rec()["ended"])
    finally:
        r.close()


def test_check_tick_removed():
    _stops_before_motor_2(lambda r: r.page.chk_props_off.setChecked(False), "PROPELLERS")


def test_check_other_drone_armed():
    _stops_before_motor_2(lambda r: setattr(r.drones[2], "armed", True), "ther drone")


def test_check_drone_armed_by_the_pilot():
    _stops_before_motor_2(lambda r: setattr(r.d, "armed", True), "ARMED")


def test_check_tick_removed_while_running():
    r = Rig(dur=5.0)
    try:
        r.start()
        _until_motor(r, 1)
        r.page.chk_props_off.setChecked(False)
        assert pump(1.0, lambda: r.d.motor is None)
        r.finished()
        assert r.ran() == [1]
    finally:
        r.close()


# ---------------------------------------------------------------- frames
def test_frame_hexa_has_six():
    r = Rig(dur=0.5, params={"FRAME_CLASS": 2.0})
    try:
        r.start()
        assert pump(50, lambda: len(r.ran()) == 6)
        r.finished()
        assert r.ran() == [1, 2, 3, 4, 5, 6]
        assert r.rec()["motors"][0]["name"] == "FRONT RIGHT (Motor 5)"
        assert r.page.cb_motor.count() == 6
    finally:
        r.close()


def test_frame_unknown():
    r = Rig(params={"FRAME_CLASS": 15.0})
    try:
        p = r.page
        assert p.cb_motor.itemText(0) == "Test position 1" and p.cb_motor.count() == 12
        r.start()
        pump(0.5)
        assert not r.ran() and "BACKUP NOW" in BOXES[-1][1]              # number of motors not known
        p.btn_motor_test.click()
        r.finished()
        assert r.ran() == [1] and "Motor" not in r.rec()["motors"][0]["name"]
    finally:
        r.close()


# ---------------------------------------------------------------- one motor
def test_single_uses_the_test_order():
    r = Rig()
    try:
        p = r.page
        assert [p.cb_motor.itemText(i) for i in range(4)] == [
            "FRONT RIGHT (Motor 1)", "BACK RIGHT (Motor 4)", "BACK LEFT (Motor 2)", "FRONT LEFT (Motor 3)"]
        p.cb_motor.setCurrentIndex(3)                                    # Motor 3 is test order 4
        p.btn_motor_test.click()
        _until_motor(r, 4)
        assert pump(1, lambda: "FRONT LEFT (Motor 3)" in p.lbl_motor_now.text())
        r.finished()
        pump(2)
        assert r.ran() == [4] and "FRONT LEFT (Motor 3)" in BOXES[-1][1]
    finally:
        r.close()


# ---------------------------------------------------------------- answers, repeat, reports
def test_answers_repeat_and_reports():
    r = Rig(dur=1.0, pause=1.0)
    try:
        p = r.page
        r.d.motor_amps[3] = 3.0
        r.start()
        r.finished(40)
        row = p.motor_rows
        assert "current" in row[3]["hint"].text() and theme.tone(row[3]["hint"]) == "check"
        assert row[1]["verdict"].text() == mt.NOT_TESTED

        def answer(order, **bad):
            for k, good in (("right_motor", "YES"), ("right_direction", "YES"), ("smooth", "YES"), ("hot", "NO")):
                row[order]["ask"][k].setCurrentText(bad.get(k, good))
        for o in (1, 2, 4):
            answer(o)
        answer(3, right_direction="NO", hot="YES")
        pump(0.3)
        assert [row[o]["verdict"].text() for o in (1, 2, 3, 4)] == [mt.OK, mt.OK, mt.NOT_OK, mt.OK]
        warn = mt.flight_warnings(1)
        assert len(warn) == 1 and "BACK LEFT (Motor 2)" in warn[0] and "direction" in warn[0] and "hot" in warn[0]
        # saved on disk, read by a new page
        files = os.listdir(mt.DEFAULT_DIR)
        with open(os.path.join(mt.DEFAULT_DIR, files[0]), encoding="utf-8") as f:
            assert json.load(f)["motors"][2]["verdict"] == mt.NOT_OK
        # REPORT and CHECK
        _rep, text = rp.build_report_data(r.hub.drones[1].snapshot(), r.hub.drones[2].snapshot(), [], [], None,
                                          {"motor_tests": {1: mt.latest(1), 2: None}})
        assert "BACK LEFT (Motor 2): NOT OK" in text and "FRONT RIGHT (Motor 1): OK" in text and "15%" in text
        st, det = mt.check_row(1)
        assert st == "ACT NOW" and "BACK LEFT (Motor 2)" in det
        assert mt.check_row(2)[0] == "WATCH"
        # a new TEST ALL that is stopped early must not hide the fault
        r.start()
        _until_motor(r, 1)
        p.btn_motor_stop.click()
        r.finished()
        assert mt.flight_warnings(1), "NOT OK was forgotten"
        # REPEAT of that motor: the old answer goes, the warning stays until somebody says OK
        n = len(r.d.motor_log)
        p.motor_rows[3]["repeat"].click()
        _until_motor(r, 3)
        r.finished()
        assert r.ran()[n:] == [3] and mt.flight_warnings(1)
        row = p.motor_rows
        answer(3)
        pump(0.3)
        assert mt.flight_warnings(1) == [] and row[3]["verdict"].text() == mt.OK
    finally:
        r.close()


if __name__ == "__main__":
    want = sys.argv[1:]
    failed = 0
    for n, f in list(globals().items()):
        if n.startswith("test_") and callable(f) and any(w in n[5:].split("_")[0:1] or w in n for w in want):
            try:
                f()
                print("PASS", n, flush=True)
            except Exception:
                import traceback
                traceback.print_exc()
                print("FAIL", n, flush=True)
                failed += 1
    os._exit(1 if failed else 0)
