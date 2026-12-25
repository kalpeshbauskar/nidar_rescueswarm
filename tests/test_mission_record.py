#!/usr/bin/env python3
"""Manual interventions, safety events and the REPORT (NIDAR rules 8.14-8.16). Fake drones on 127.0.0.1 only.

Usage: test_mission_record.py [name part ...]. Without a name every test runs at the same time, each with its own
ports and its own HOME."""
import json
import os
import subprocess
import sys
import tempfile
import time

NAMES = ("counted", "never_delayed", "no_mission", "takeover", "report", "restart", "single_mission")
if __name__ == "__main__" and len(sys.argv) == 1:
    ps = [subprocess.Popen([sys.executable, os.path.abspath(__file__), n], env=dict(
        os.environ, HOME=tempfile.mkdtemp(prefix="record_"), MR_PORT=str(16400 + 10 * i),
        PYTHONUSERBASE=os.environ.get("PYTHONUSERBASE") or os.path.expanduser("~/.local"))) for i, n in enumerate(NAMES)]
    bad = [n for n, p in zip(NAMES, ps) if p.wait()]
    print("MISSION RECORD TESTS FAILED: " + ", ".join(bad) if bad else "ALL MISSION RECORD TESTS PASSED", flush=True)
    sys.exit(1 if bad else 0)

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "tests"), ROOT]
from fake_copter import MODES, FakeCopter

from PyQt5.QtWidgets import QApplication, QMessageBox

import gcs.main as gm
from gcs import single_flight_logic as sfl

app = QApplication.instance() or QApplication(sys.argv[:1])
sfl.play_alarm_sound_async = lambda *a, **k: None
BOXES, ANSWER = [], [QMessageBox.Yes]


def _box(_parent, title, text, *a, **k):
    BOXES.append((title, text))
    return ANSWER[0]


for _n in ("warning", "critical", "question", "information"):
    setattr(QMessageBox, _n, staticmethod(_box))


def pump(seconds, until=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        if until is not None and until():
            return True
        time.sleep(0.01)
    return until is None


class Two:
    """The real main window with two fake simulator drones."""

    def __init__(self, flying=True, home=None):
        base = int(os.environ.get("MR_PORT", "16400"))
        self.d = {i: FakeCopter(base + i, i, simulator=True, hb_hz=5.0) for i in (1, 2)}
        self.open()
        if flying:
            for d in self.d.values():
                d.mode, d.armed, d.landed, d.alt = MODES["AUTO"], True, False, 20.0
            assert pump(6, lambda: all(self.hub.drones[x].armed and self.hub.air_state(x) == "AIR" for x in (1, 2)))
        BOXES.clear()
        ANSWER[0] = QMessageBox.Yes

    def open(self):
        base, tmp = int(os.environ.get("MR_PORT", "16400")), tempfile.mkdtemp()
        self.win = gm.GcsMainWindow(gm.parse_args([
            "--simulator", "--drone1", f"udpin:127.0.0.1:{base + 1}", "--drone2", f"udpin:127.0.0.1:{base + 2}",
            "--video1", "0", "--video2", "0", "--log-dir", tmp, "--out", tmp]))
        self.hub, self.rec, self.page = self.win.hub, self.win.hub.record, self.win.single_flight_page
        assert pump(12, lambda: all(self.hub.drones[x].is_link_ok() and self.hub.is_proven_sim(x) for x in (1, 2)))

    def commands(self, action):
        with open(os.path.join(str(self.win.logger.dir), "commands.jsonl")) as fh:
            return [r for r in map(json.loads, fh) if r["action"] == action]

    def badge(self):
        pump(0.6)
        return self.win.fly_page.lbl_manual.text()

    def close(self, drones=True):
        self.win.force_close = True
        self.win.close()
        pump(0.3)
        if drones:
            for d in self.d.values():
                d.stop()


def test_counted():
    """Each manual action: one warning first, NO sends nothing, YES sends and is logged with time, drone and action."""
    r = Two()
    try:
        assert r.badge() == "MANUAL INTERVENTIONS: 0"
        r.win._on_mission_started()
        for d in r.d.values():
            d.pos_targets.clear()
        # flight-path correction
        ANSWER[0] = QMessageBox.No
        r.win.cmd_buttons[1][0].click()
        pump(1.0)
        assert len(BOXES) == 1 and "MANUAL INTERVENTION" in BOXES[0][1] and "50" in BOXES[0][1], BOXES
        assert r.d[1].mode == MODES["AUTO"] and r.rec.manual_count() == 0, "NO must send nothing"
        ANSWER[0] = QMessageBox.Yes
        BOXES.clear()
        r.win.cmd_buttons[1][0].click()
        assert pump(5, lambda: r.d[1].mode == MODES["GUIDED"]) and len(BOXES) == 1, BOXES
        assert r.badge() == "MANUAL INTERVENTIONS: 1"
        # manual kit release, waypoint change, replanning, setting change, reset: counted where they are sent
        r.hub.send_command_long_ack(2, 183, p1=9, p2=2000, timeout=0.5)
        r.hub.send_command_long_ack(2, 183, p1=9, p2=1000, timeout=0.5)      # closing the bay releases nothing
        r.hub.set_param_verified(2, "WPNAV_SPEED", 400.0)
        r.hub.send_command_long_ack(2, 246, p1=1, timeout=0.5)
        assert pump(8, lambda: r.hub.drones[2].is_link_ok())
        r.d[2].armed, r.d[2].landed, r.d[2].alt = False, True, 0.0
        assert pump(5, lambda: r.hub.drones[2].armed is False)
        items = sfl.build_small_mission_items(r.d[2].lat, r.d[2].lon, [(r.d[2].lat + 1e-4, r.d[2].lon)], 6.0, 3.0)
        r.hub.upload_small_mission(2, items)
        r.rec.manual(1, "SURVIVOR TAGGING", "S1")
        want = ["PATH CORRECTION", "MANUAL KIT RELEASE", "SETTING CHANGE", "SYSTEM RESET", "WAYPOINT CHANGE", "SURVIVOR TAGGING"]
        rows = r.commands("MANUAL_INTERVENTION")
        assert [x["status"] for x in rows] == want, rows
        assert [x["drone_id"] for x in rows] == [1, 2, 2, 2, 2, 1] and all(x["ts_utc"] for x in rows), rows
        assert r.badge() == "MANUAL INTERVENTIONS: 6" and r.win.fly_page.lbl_manual.property("t_tone") == "blocked"
        # the warning also comes before an upload
        BOXES.clear()
        ANSWER[0] = QMessageBox.No
        assert r.page._ask_manual(2, "WAYPOINT CHANGE") is False and len(BOXES) == 1, BOXES
    finally:
        r.close()


def test_never_delayed():
    """LAND and RETURN HOME send at once without a question. ABORT asks only its own old question. None is counted."""
    r = Two()
    try:
        r.win._on_mission_started()
        t = time.monotonic()
        r.win.cmd_buttons[1][1].click()
        r.win.cmd_buttons[2][2].click()
        assert not BOXES, BOXES
        assert pump(2, lambda: r.d[1].mode == MODES["LAND"] and r.d[2].mode == MODES["RTL"])
        assert time.monotonic() - t < 1.5
        r.d[1].mode = r.d[2].mode = MODES["AUTO"]
        pump(1.0)
        r.hub.trigger_abort_rtl()
        assert pump(2, lambda: r.d[1].mode == MODES["RTL"] and r.d[2].mode == MODES["RTL"])
        assert r.badge() == "MANUAL INTERVENTIONS: 0"
        assert [x["what"].split(" ")[0] for x in r.rec.rows("ABORT")] == ["LAND", "RETURN", "ABORT"], r.rec.rows()
        r.win._on_abort_clicked()
        assert len(BOXES) == 1 and "MANUAL INTERVENTION" not in BOXES[0][1], BOXES
    finally:
        r.close()


def test_no_mission():
    """Outside a mission nothing is asked and nothing is counted. A drone in AUTO is a mission, whoever started it."""
    r = Two(flying=False)
    try:
        r.d[1].mode, r.d[1].armed, r.d[1].landed, r.d[1].alt = MODES["GUIDED"], True, False, 10.0
        assert pump(5, lambda: r.hub.air_state(1) == "AIR" and r.hub.drones[1].armed)
        r.win.cmd_buttons[1][0].click()
        pump(1.0)
        assert not BOXES and r.badge() == "MANUAL INTERVENTIONS: 0", BOXES
        r.d[1].mode = MODES["AUTO"]
        assert pump(3, lambda: r.rec.active(1))
        r.d[1].pilot("LOITER")
        assert pump(3, lambda: r.rec.manual_count() == 1), r.rec.rows()
        r.d[1].armed, r.d[1].landed, r.d[1].alt = False, True, 0.0
        assert pump(3, lambda: not r.rec.active())
        assert r.rec.manual_count() == 1, "the result stays on screen after the landing"
    finally:
        r.close()


def test_takeover():
    """Only a pilot's mode counts, once per takeover. The onboard computer, a failsafe and a recall do not count."""
    r = Two()
    try:
        r.win._on_mission_started()
        r.d[1].mode = MODES["GUIDED"]                 # the onboard computer
        pump(1.5)
        assert r.rec.manual_count() == 0, r.rec.rows()
        r.d[1].mode = MODES["AUTO"]
        pump(0.8)
        r.d[1].pilot("LOITER")
        assert pump(3, lambda: r.rec.manual_count() == 1), r.rec.rows()
        r.d[1].pilot("STABILIZE")
        pump(1.2)
        assert r.rec.manual_count() == 1, "still the same takeover"
        assert r.commands("MANUAL_INTERVENTION")[0]["status"] == "PILOT TAKEOVER"
        # failsafe text arrives AFTER the mode change
        r.d[2].mode = MODES["ALT_HOLD"]
        pump(1.5)
        r.d[2].text("EKF Failsafe: changed to AltHold Mode")
        pump(6.5)
        assert r.rec.manual_count() == 1, r.rec.rows()
        r.d[1].mode = MODES["AUTO"]
        pump(1.0)
        r.d[1].pilot("RTL")                           # emergency recall by the pilot
        assert pump(9, lambda: any("RTL" in x["what"] and x["drone"] == 1 for x in r.rec.rows("ABORT"))), r.rec.rows()
        assert r.rec.manual_count() == 1
        r.d[1].mode = MODES["AUTO"]
        pump(1.0)
        r.d[1].pilot("ALT_HOLD")                      # a short takeover in a mode that a failsafe also uses
        pump(1.5)
        r.d[1].mode = MODES["AUTO"]
        assert pump(3, lambda: r.rec.manual_count() == 2), r.rec.rows()
    finally:
        r.close()


def test_report():
    """REPORT: area per drone, percent, survivors, kits, failsafes, aborts, link losses, interventions; also in the files."""
    r = Two()
    try:
        r.win._on_mission_started()
        r.win.planned_area = {1: 4.0, 2: 6.0}
        r.win.fly_page.search_pct = lambda s1, s2: {1: 50.0, 2: 100.0}
        r.hub.survivors.upsert(1, 19.1234567, 72.7654321, "FOUND", remote_id=1)
        r.hub.survivors.mark_kit_delivered(1, 1, 1)
        r.rec.manual(1, "MANUAL KIT RELEASE", "bay 1")
        assert pump(5, lambda: r.hub.proximity_alert is not None)         # must not hide the next one
        r.d[1].text("Battery Failsafe: low")
        assert pump(3, lambda: any("LOW BATTERY" in x["what"] for x in r.rec.rows("FAILSAFE"))), r.rec.rows()
        r.d[2].mute = True
        assert pump(6, lambda: r.rec.rows("LINK LOST")), "link loss not recorded"
        r.d[2].mute = False
        assert pump(5, lambda: "back after" in r.rec.rows("LINK LOST")[0]["what"]), r.rec.rows()
        r.hub.trigger_abort_rtl()
        pump(1.0)
        path = str(r.win.report_page.save_now())
        text = open(path).read()
        js = json.load(open(path.replace(".txt", ".json")))
        assert js["searched_pct"] == 80.0 and [d["area_ha"] for d in js["drones"]] == [4.0, 6.0], js
        assert [d["searched_pct"] for d in js["drones"]] == [50.0, 100.0]
        assert js["manual_interventions"] == 1 and js["link_losses"] == 1 and js["abort_events"] >= 1 and js["failsafe_events"] >= 1
        for word in ("4.00 ha", "80%", "19.123457, 72.765432", "KITS DELIVERED (1)", "MANUAL KIT RELEASE", "LOW BATTERY",
                     "LINK LOST", "ABORT ALL"):
            assert word in text, (word, text)
        tbl = r.win.report_page.event_table
        shown = " ".join(tbl.item(i, 2).text() for i in range(tbl.rowCount()))
        assert all(k in shown for k in ("MANUAL", "FAILSAFE", "LINK LOST", "ABORT")), shown
    finally:
        r.close()


def test_restart():
    """Closing and opening the GCS in the middle of a mission must not reset the count to 0."""
    r = Two()
    try:
        r.win._on_mission_started()
        r.d[1].pilot("LOITER")
        assert pump(3, lambda: r.rec.manual_count() == 1)
        pump(0.6)
        r.close(drones=False)
        r.open()
        assert pump(4, lambda: r.badge() == "MANUAL INTERVENTIONS: 1"), r.badge()
        assert r.rec.active(1) and r.rec.active(2)
        for d in r.d.values():
            d.armed, d.landed, d.alt = False, True, 0.0
        assert pump(5, lambda: not r.rec.active())
        r.win._on_mission_started()
        assert r.badge() == "MANUAL INTERVENTIONS: 0", "a new mission starts at 0"
    finally:
        r.close()


def test_single_mission():
    """SINGLE FLIGHT mission: the start itself is not an intervention, a takeover in the climb is."""
    r = Two(flying=False)
    try:
        r.page._climb = lambda did, alt, run: setattr(r.d[did], "armed", True) or pump_quiet(1.0)
        r.page._sm_block_reason = lambda did: ""
        r.page._sm_sent[1] = {"items": [], "alt": 5.0}
        r.hub.verify_small_mission = lambda did, items: (True, "OK")
        r.d[1].mode = MODES["GUIDED"]
        import threading
        th = threading.Thread(target=r.page._run_small_mission_seq, args=(1, 5.0), daemon=True)
        th.start()
        assert pump(3, lambda: r.rec.active(1) and r.hub.drones[1].armed), r.rec.rows()
        assert r.rec.manual_count() == 0 and not r.rec.active(2)
        r.d[1].pilot("LOITER")
        assert pump(4, lambda: r.rec.manual_count() == 1), r.rec.rows()
        r.hub.cancel_run(1, "test")
        th.join(5)
        # START that fails before arming is no mission
        r.d[1].armed = False
        assert pump(3, lambda: not r.rec.active())
        r.page._climb = lambda did, alt, run: False
        r.page._run_small_mission_seq(1, 5.0)
        assert not r.rec.active()
    finally:
        r.close()


def pump_quiet(s):
    time.sleep(s)
    return True


def main():
    want, failed = sys.argv[1:], 0
    for n, fn in [(n, f) for n, f in globals().items() if n.startswith("test_") and callable(f)]:
        if want and not any(w in n for w in want):
            continue
        try:
            fn()
            print("PASS", n, flush=True)
        except Exception as e:
            failed += 1
            print(f"FAIL {n}: {type(e).__name__}: {e}", flush=True)
    os._exit(1 if failed else 0)


if __name__ == "__main__":
    main()
