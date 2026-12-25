#!/usr/bin/env python3
"""DATA LOST IN FLIGHT, uncontrolled spinning and sudden high current. Fake drones, and the numbers that the GCS
received before the crash of 25 Dec 2026 (seconds, compass heading / amps; no positions)."""
import os
import sys
import tempfile

os.environ["HOME"] = tempfile.mkdtemp(prefix="alarm_")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_theme as tt
from fake_copter import FakeCopter
from gcs import main as gm
from gcs.air_alarm import AirAlarm

AMPS = [(-6.6, 14.8), (-5.6, 16.3), (-4.6, 12.1), (-3.6, 14.5), (-2.6, 15.2), (-1.6, 14.3), (-.6, 14.8), (.4, 16.1), (1.4, 13.7),
        (2.4, 13.0), (3.1, 14.3), (4.2, 14.7), (5.4, 19.1), (6.1, 9.8), (7.1, 13.3), (8.1, 20.4), (9.1, 18.9), (10.1, 17.9),
        (11.1, 16.6), (12.1, 12.4), (13.1, 16.8), (14.1, 25.7), (15.2, 45.3), (16.3, 107.8)]
HEAD = [(9.1, 106), (9.3, 106), (9.8, 106), (10.1, 106), (10.3, 106), (10.8, 106), (11.1, 99), (11.3, 83), (11.8, 65), (12.1, 49),
        (12.3, 34), (12.8, 26), (13.1, 27), (13.3, 30), (13.8, 352), (14.1, 221), (14.3, 96), (15.0, 251)]


def test_crash_numbers():
    a = AirAlarm()
    hits = [(t, txt) for t, amps in AMPS for txt in [a.current(amps, True, t)] if txt]
    assert [h[0] for h in hits] == [15.2] and "45" in hits[0][1], hits
    a, hits = AirAlarm(), []
    for (t0, h0), (t1, h1) in zip(HEAD, HEAD[1:]):
        txt = a.turning(((h1 - h0 + 180) % 360 - 180) / (t1 - t0), True, True, t1)
        if txt:
            hits.append(t1)
    assert hits == [14.3], hits                         # the fall began at about 15.5


def test_no_false_alarm():
    a = AirAlarm()
    for i in range(60):                                 # the pilot turns with the yaw stick
        assert not a.turning(180.0, False, True, i / 3)
    assert not a.turning(200.0, True, True, 21.0) and not a.turning(5.0, True, True, 21.3)        # one odd value
    for i in range(30):                                 # on the ground
        assert not a.turning(400.0, True, False, 30 + i / 3) and not a.current(90.0, False, 30.0 + i)
    a = AirAlarm()
    assert not a.current(5.0, False, 0.0)
    assert not any(a.current(x, True, 1.0 + i) for i, x in enumerate((30, 28, 20, 16, 15, 16, 15, 17, 30, 34, 16)))      # take-off, a climb
    a.current(60.0, True, 13.0)
    assert not a.current(62.0, True, 14.0), "the same peak alarms once"


def test_spin_limit():
    """Normal turns in the simulator mission reached 95 deg/s, the crash was above 400."""
    for dps, alarm in ((95.0, False), (-95.0, False), (250.0, True), (-250.0, True)):
        a = AirAlarm()
        got = [t for t in (a.turning(dps, True, True, i / 3) for i in range(10)) if t]
        assert len(got) == (1 if alarm else 0), (dps, got)


def test_window():
    d = FakeCopter(15851, 1, simulator=False, hb_hz=5.0)
    tmp = tempfile.mkdtemp()
    win = gm.GcsMainWindow(gm.parse_args(["--drone1", "udpin:127.0.0.1:15851", "--drone2", "udpin:127.0.0.1:15852",
                                          "--video1", "0", "--video2", "0", "--log-dir", tmp, "--out", tmp]))
    pump, box, lbl = tt.pump, win.danger_frame, win.lbl_danger
    try:
        win.resize(1366, 768)
        win.show()
        assert pump(10, lambda: win.hub.drones[1].is_link_ok())
        d.link_up = False                               # lost on the ground: no alarm of this kind
        pump(4)
        assert not box.isVisible()
        d.link_up = True
        assert pump(6, lambda: win.hub.drones[1].is_link_ok())
        d.armed, d.landed, d.alt, d.volts = True, False, 7.5, 22.4
        assert pump(6, lambda: win.hub.flight_log.recent() and win.hub.flight_log.recent()[0]["took_off"])
        pump(1.5)
        assert not box.isVisible()
        d.link_up = False
        assert pump(5, lambda: box.isVisible()), "no alarm"
        for w in ("DATA LOST IN FLIGHT", "DRONE 1", "7.5 m", "22.4 V", f"{d.lat:.6f}"[:8], f"{d.lon:.6f}"[:8]):
            assert w in lbl.text(), (w, lbl.text())
        bad = []
        for page in (win.fly_page, win.check_page, win.single_flight_page, win.report_page):
            win.tabs.setCurrentWidget(page)
            pump(0.8)
            bad += [f"{win.tabs.tabText(win.tabs.currentIndex())}: {x}" for x in tt.audit(win)]
            if tt.SHOTS:
                win.grab().save(os.path.join(tt.SHOTS, f"lost_{win.tabs.currentIndex()}.png"))
        assert (win.width(), win.height()) == (1366, 768) and not bad, bad[:6]
        d.link_up = True                                # the data comes back: the alarm goes, the record stays
        assert pump(6, lambda: not box.isVisible())
        assert "DATA LOST IN FLIGHT" in str(win.hub.flight_log.recent()[0]["warnings"])
        # spinning with a centred yaw stick
        d.yaw_dps = 250.0
        assert pump(5, lambda: box.isVisible() and "SPINNING" in lbl.text()), lbl.text()
        d.yaw_dps = 0.0
        pump(1)
        assert box.isVisible(), "stays until CONFIRM"
        win.btn_danger_confirm.click()
        assert pump(2, lambda: not box.isVisible())
        pump(7)                                         # a normal current to compare with
        d.amps = 60.0
        assert pump(4, lambda: box.isVisible() and "CURRENT" in lbl.text()), lbl.text()
        win.btn_danger_confirm.click()
        # lost again, hidden by CONFIRM, the place stays in REPORT
        d.link_up = False
        assert pump(5, lambda: "DATA LOST" in lbl.text() and box.isVisible())
        win.btn_danger_confirm.click()
        pump(1)
        assert not box.isVisible()
        win.tabs.setCurrentWidget(win.report_page)
        pump(0.5)
        t = win.report_page.flight_table
        assert f"{d.lat:.6f}"[:8] in t.item(0, 7).text(), t.item(0, 7).text()
        assert not d.flight_cmds(), "the alarm sent a command"
    finally:
        win.force_close = True
        win.close()
        d.stop()


if __name__ == "__main__":
    for f in (test_crash_numbers, test_no_false_alarm, test_spin_limit, test_window):
        f()
        print("PASS", f.__name__, flush=True)
    os._exit(0)
