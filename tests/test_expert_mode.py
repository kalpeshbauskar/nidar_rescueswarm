#!/usr/bin/env python3
"""EXPERT MODE on the SINGLE FLIGHT page: warnings never block, blockers always block. Fake drones only.

Every case uses the real page, the real hub and a fake ArduCopter. Usage: test_expert_mode.py [name part ...]
Without a name the groups run side by side, each with its own ports and its own HOME."""
import json
import os
import subprocess
import sys
import tempfile
import time

if __name__ == "__main__" and len(sys.argv) == 1:
    names = ("warn_a", "warn_b", "mission", "block", "popup", "logic")
    ps = [subprocess.Popen([sys.executable, os.path.abspath(__file__), n], env=dict(
        os.environ, HOME=tempfile.mkdtemp(prefix="expert_"), RF_PORT=str(15600 + 100 * i),
        PYTHONUSERBASE=os.environ.get("PYTHONUSERBASE") or os.path.expanduser("~/.local"))) for i, n in enumerate(names)]
    bad = [n for n, p in zip(names, ps) if p.wait()]
    print("EXPERT MODE TESTS FAILED: " + ", ".join(bad) if bad else "ALL EXPERT MODE TESTS PASSED", flush=True)
    sys.exit(1 if bad else 0)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_review_findings as rf
from test_review_findings import ANSWER, BOXES, Rig, pump, upload_mission
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QMessageBox, QPushButton

from gcs import error_help
from gcs import service_logic as sl
from gcs import single_flight_logic as sfl
from gcs.single_flight_page import SingleFlightPage

FENCE_TEXT = "the drone will hit its own fence and trigger its fence action"
REAL_ASK = getattr(SingleFlightPage, "_rf_real_ask", None)


def popups():
    return [b for b in BOXES if "WARNING" in b[0]]


def took_off(r, since):
    return [c for c in r.d.flight_cmds(after=since) if c[1] == 22]


def ready(**kw):
    """Rig with NO warning and NO blocker. The second value puts everything back to good."""
    r = Rig(**kw)
    r.page.sp_alt.setValue(5.0)
    assert pump(6, lambda: r.page._checks_for(1) == ([], [])), r.page._checks_for(1)
    return r


def land(r):
    r.page._on_land_clicked()
    assert pump(12, lambda: not r.d.armed and not r.hub.drones[1].armed and not r.hub.active_run(1)), r.status[-3:]


def fly_with(r, word, n=1):
    """TAKE OFF with exactly n warnings: one popup that shows them, then the drone really takes off."""
    alt = r.page.sp_alt.value()
    assert pump(8, lambda: r.page._checks_for(1)[0] == [] and any(
        word in w for w in r.page._checks_for(1, "TAKE OFF")[1])), (word, r.page._checks_for(1, "TAKE OFF"))
    BOXES.clear()
    t = time.monotonic()
    r.page._on_takeoff_clicked()
    assert pump(10, lambda: took_off(r, t)), f"{word}: did not take off {BOXES} {r.status[-3:]}"
    p = popups()
    assert len(p) == 1 and word in p[0][1], (word, p)
    if n:
        assert len(sfl_lines(p[0][1])) == n, (word, p[0][1])
    assert abs(took_off(r, t)[0][4] - alt) < 0.01
    assert all(c[3] == 0 for c in r.d.cmds if c[1] == 400), "force-arm used"
    land(r)


def sfl_lines(text):
    return [x for x in text.splitlines() if x.startswith("- ")]


# ---------------------------------------------------------------- each warning alone
def test_warn_a_battery_gps():
    r = ready()
    try:
        for attr, bad, word in (("volts", 23.0, "BATTERY NOT FULL"), ("volts", 0.0, "BATTERY voltage"), ("pct", 40, "Battery 40%"),
                                ("sats", 6, "Satellites 6"), ("eph", 250, "HDOP 2.50")):
            good = getattr(r.d, attr)
            setattr(r.d, attr, bad)
            fly_with(r, word)
            setattr(r.d, attr, good)
            assert pump(6, lambda: r.page._checks_for(1) == ([], [])), r.page._checks_for(1)
    finally:
        r.close()


def test_warn_a_everything_together():
    r = ready()
    try:
        r.d.volts, r.d.pct, r.d.sats, r.d.eph = 22.0, 30, 5, 300
        r.d.params["RTL_ALT"] = 2500.0
        r.hub.refresh_params(1)
        r.page._conf[1].reset()
        r.hub.set_port_usb_meta(1, "CP2102 USB to UART Bridge", "USB VID:PID=10C4:EA60", hm30_confirmed=False)
        r.page.sp_alt.setValue(60.0)
        old, sfl.LINK_GOOD_MIN_S = sfl.LINK_GOOD_MIN_S, 9999.0
        try:
            assert pump(8, lambda: "RTL_ALT" in str(r.page._checks_for(1)[1]) and "HDOP" in str(r.page._checks_for(1)[1]))
            r.page.refresh_ui()
            assert "Satellites 5" in r.page.lbl_warnings.text() and "#fbbf24" in r.page.lbl_warnings.styleSheet()
            assert r.page.btn_arm.isEnabled() and r.page.btn_takeoff.isEnabled()
            fly_with(r, FENCE_TEXT, n=0)
            text = popups()[0][1]
            for w in ("BATTERY NOT FULL", "Battery 30%", "Satellites 5", "HDOP", "stable", "HM30", "RTL_ALT", "stick", "Loiter",
                      "outside normal range"):
                assert w in text, (w, text)
        finally:
            sfl.LINK_GOOD_MIN_S = old
    finally:
        r.close()


def test_warn_b_link_backup_confirmations_height():
    r = ready()
    try:
        old, sfl.LINK_GOOD_MIN_S = sfl.LINK_GOOD_MIN_S, 9999.0
        fly_with(r, "stable")
        sfl.LINK_GOOD_MIN_S = old
        r.hub.set_port_usb_meta(1, "CP2102 USB to UART Bridge", "USB VID:PID=10C4:EA60", hm30_confirmed=False)
        fly_with(r, "HM30")
        r.hub.set_port_usb_meta(1, "CP2102 USB to UART Bridge", "USB VID:PID=10C4:EA60", hm30_confirmed=True)
        for name, word in (("sticks_ts", "stick"), ("loiter_ts", "Loiter")):
            keep = getattr(r.page._conf[1], name)
            setattr(r.page._conf[1], name, None)
            fly_with(r, word)
            setattr(r.page._conf[1], name, keep)
        for alt, word in ((15.0, "outside normal range"), (1.0, "outside normal range")):
            r.page.sp_alt.setValue(alt)
            fly_with(r, word)
        r.page.sp_alt.setValue(5.0)
    finally:
        r.close()


def test_warn_b_changed_parameter_and_backup():
    r = ready()
    try:
        r.d.params["RTL_ALT"] = 2500.0
        r.hub.refresh_params(1)
        assert pump(6, lambda: "RTL_ALT" in str(r.page._checks_for(1)[1]))
        assert pump(6, lambda: r.page._conf[1].sticks_ts is None)
        r.page._on_confirm_sticks(); r.page._on_confirm_loiter()       # a changed parameter clears these two
        fly_with(r, "RTL_ALT")
        for f in os.listdir(sl.DEFAULT_BACKUP_DIR):
            os.remove(os.path.join(sl.DEFAULT_BACKUP_DIR, f))
        fly_with(r, "backup")
        r.backup(when=time.time() - 3 * 86400)
        fly_with(r, "backup")
    finally:
        r.close()


# ---------------------------------------------------------------- mission warnings
def start_with(r, word, pts, alt=6.0, spd=3.0, moved=0.0):
    p = r.page
    p._on_sm_clear()
    p._on_sm_use_gps()
    h = p._sm_home[1]
    for dn, de in pts:
        p._on_sm_map_click(h[0] + dn / 111320.0, h[1] + de / 90800.0)
    assert len(p._sm_wps[1]) == len(pts)
    p.sp_sm_alt.setValue(alt); p.sp_sm_spd.setValue(spd)
    BOXES.clear()
    p._on_sm_upload()
    assert pump(12, lambda: "VERIFIED READY" in p.lbl_sm_info.text()), (word, BOXES, r.status[-2:])
    assert BOXES == [], f"upload asked: {BOXES}"
    lat = r.d.lat
    r.d.lat += moved / 111320.0
    pump(1.2)
    t = time.monotonic()
    p._on_sm_start()
    assert pump(12, lambda: took_off(r, t)), f"{word}: mission did not start {BOXES} {r.status[-3:]}"
    assert len(popups()) == 1 and word in popups()[0][1], (word, popups())
    land(r)
    r.d.lat = lat
    pump(1.2)


def test_mission_values_only_warn():
    r = ready()
    try:
        near = [(5, 0), (5, 5)]
        start_with(r, "waypoints", [(5, i) for i in range(8)])
        start_with(r, "Speed 12.0", near, spd=12.0)
        start_with(r, "Height 15.0", near, alt=15.0)
        start_with(r, "from launch", [(45, 0)])
        start_with(r, "FENCE_RADIUS", [(200, 0)])
        start_with(r, "launch point", near, moved=8.0)
        start_with(r, FENCE_TEXT, near, alt=60.0)
    finally:
        r.close()


# ---------------------------------------------------------------- each blocker alone
def stopped(r, word):
    assert pump(10, lambda: any(word in b for b in r.page._checks_for(1)[0])), (word, r.page._checks_for(1))
    pump(0.4)
    BOXES.clear()
    t = time.monotonic()
    ANSWER.update(value=QMessageBox.Yes, hook=None)
    for press in (r.page._on_arm_clicked, r.page._on_takeoff_clicked, r.page._on_sm_start):
        press()
    pump(1.0)
    assert r.d.flight_cmds(after=t) == [], f"{word}: sent {r.d.flight_cmds(after=t)}"
    assert popups() == [], f"{word}: could be overridden {popups()}"
    assert not r.page.btn_arm.isEnabled() and not r.page.btn_takeoff.isEnabled() and not r.page.btn_sm_start.isEnabled()
    rows = [x for x in r.page.lock_rows if not x[0].isHidden()]
    assert any(word in x[1].text() and "FIX:" in x[1].text() and x[2].text().startswith("GO TO") for x in rows), \
        (word, [x[1].text() for x in rows])


def opened(r):
    assert pump(12, lambda: r.page._checks_for(1)[0] == []), r.page._checks_for(1)


def test_block_live_values():
    r = ready()
    try:
        upload_mission(r)
        G = rf.sfl and __import__("fake_copter").GOOD_BITS
        for attr, bad, word in (("rc", [0] * 16, "Live RC"), ("bits_health", G & ~(1 << 16), "Radio failsafe"),
                                ("bits_health", G & ~(1 << 28), "Pre-arm"), ("bits_enabled", G & ~(1 << 28), "Pre-arm"),
                                ("fix", 2, "GPS fix")):
            good = getattr(r.d, attr)
            setattr(r.d, attr, bad)
            stopped(r, word)
            setattr(r.d, attr, good)
            opened(r)
        r.hub.drones[2].armed = True
        stopped(r, "Drone 2 must be")
        r.hub.drones[2].armed = None
        r.d.conn.mav.srcSystem = 7                                          # another drone answers on this port
        stopped(r, "Identity error")
        r.d.conn.mav.srcSystem = 1
        opened(r)
        r.hub.set_port_usb_meta(1, "Pixhawk6C", "USB VID:PID=3162:0053", hm30_confirmed=True)
        stopped(r, "USB")
        r.hub.set_port_usb_meta(1, "", "", hm30_confirmed=False)           # cannot prove that it is not the Pixhawk
        stopped(r, "USB")
        r.hub.set_port_usb_meta(1, "CP2102 USB to UART Bridge", "USB VID:PID=10C4:EA60", hm30_confirmed=True)
        opened(r)
        r.d.landed, r.d.armed = False, True
        stopped(r, "IN THE AIR")
        r.d.landed, r.d.armed = True, False
        opened(r)
        r.d.drop[511] = 10 ** 6                                             # GPS messages stop, all others go on
        r.d.rate.pop(24)
        stopped(r, "OLD or missing live data")
    finally:
        r.close()


def test_block_parameters():
    r = ready()
    try:
        upload_mission(r)
        for name, bad in (("ARMING_CHECK", 0.0), ("ARMING_CHECK", 11774.0), ("FENCE_ENABLE", 0.0), ("FS_THR_ENABLE", 0.0),
                          ("BATT_FS_LOW_ACT", 0.0), ("FS_GCS_ENABLE", 0.0), ("SYSID_MYGCS", 255.0)):
            good = r.d.params[name]
            r.d.params[name] = bad
            r.hub.refresh_params(1)
            stopped(r, name)
            r.d.params[name] = good
            r.hub.refresh_params(1)
            opened(r)
    finally:
        r.close()


def test_block_wins_over_warnings():
    r = ready()
    try:
        r.d.sats, r.d.fix = 5, 2
        stopped(r, "GPS fix")
    finally:
        r.close()


# ---------------------------------------------------------------- the popup, the log, the pilot
def test_popup_real_box_cancel_and_log():
    r = ready()
    shown = []

    def click(name):
        def go():
            box = QApplication.activeModalWidget()
            shown.append((box.text(), [b.text() for b in box.buttons()], box.defaultButton().text()))
            next(b for b in box.buttons() if b.text() == name).click()
        QTimer.singleShot(300, go)
    fake, SingleFlightPage._ask_fly_anyway = SingleFlightPage._ask_fly_anyway, SingleFlightPage._rf_real_ask
    log = lambda: [json.loads(x) for x in open(os.path.join(r.logger.dir, "commands.jsonl")) if "FLY_ANYWAY" in x]
    try:
        r.d.sats = 6
        assert pump(6, lambda: "Satellites 6" in str(r.page._checks_for(1)[1]))
        t = time.monotonic()
        click("CANCEL")
        r.page._on_arm_clicked()
        pump(1.0)
        assert r.d.flight_cmds(after=t) == [] and log() == [], "CANCEL did something"
        click("FLY ANYWAY")
        r.page._on_arm_clicked()
        assert pump(6, lambda: r.d.armed), r.status
        assert len(shown) == 2 and "Satellites 6" in shown[0][0], shown
        assert sorted(shown[0][1]) == ["CANCEL", "FLY ANYWAY"] and shown[0][2] == "CANCEL", shown
        e = log()
        assert len(e) == 1 and e[0]["drone_id"] == 1 and e[0]["ts_utc"] and "ARM" in e[0]["detail"] and "Satellites 6" in e[0]["detail"], e
    finally:
        SingleFlightPage._ask_fly_anyway = fake
        r.close()


def test_popup_none_without_warnings_and_strict_mode():
    r = ready()
    try:
        BOXES.clear()
        t = time.monotonic()
        r.page._on_takeoff_clicked()
        assert pump(8, lambda: took_off(r, t)) and BOXES == [], BOXES
        land(r)
        assert r.page.chk_expert.isChecked(), "expert mode must be on by default"
        r.page.chk_expert.setChecked(False)
        r.d.sats = 6
        stopped(r, "Satellites 6")
    finally:
        r.close()


def test_popup_blocker_while_box_is_open():
    r = ready()
    try:
        r.d.sats = 6
        assert pump(6, lambda: "Satellites 6" in str(r.page._checks_for(1)[1]))

        def worse(_title):
            r.d.fix = 2
            pump(2.0)
        BOXES.clear()
        ANSWER["hook"] = worse
        r.page._on_takeoff_clicked()
        pump(2)
        assert r.d.flight_cmds() == [], r.d.flight_cmds()
        assert len(popups()) == 1
    finally:
        r.close()


def test_popup_never_takes_control_from_the_pilot():
    r = ready()
    try:
        r.fly()
        r.d.pilot("LOITER")
        r.d.landed, r.d.alt, r.d.sats = True, 0.0, 6      # on the ground, still armed, pilot in control
        assert pump(6, lambda: r.page._control_state_for(1) != "GCS" and r.page._checks_for(1)[0] == []
                    and "Satellites 6" in str(r.page._checks_for(1)[1])), (r.page._control_state_for(1), r.page._checks_for(1))
        BOXES.clear()
        t = time.monotonic()
        r.page._on_arm_clicked(); r.page._on_takeoff_clicked()
        pump(2)
        assert r.d.flight_cmds(after=t) == [] and popups() == [], (r.d.flight_cmds(after=t), popups())
    finally:
        r.close()


# ---------------------------------------------------------------- pure logic and other pages
def test_logic_jetson_bridge_and_props_tick():
    import test_single_flight as ts
    kw = ts._base_lock_kwargs()
    for patch in ({"medium": "network", "hm30_network": True, "hm30_confirmed": False}, {"medium": "network", "hm30_confirmed": False}):
        blocks, warns = sfl.evaluate_single_flight(**dict(kw, **patch))
        assert blocks == [] and len(warns) == 1 and "HM30" in warns[0], (patch, blocks, warns)
    snap = {"telemetry": {"link_ok": True, "armed": False}}
    hour_ago = time.monotonic() - 3600.0
    assert sl.check_arm_allowed(1, snap, snap, True, prop_tick_ts=hour_ago)[0]
    assert sl.check_motor_test_allowed(snap, True, hour_ago, 15.0, 1.0)[0]
    assert not sl.check_arm_allowed(1, snap, snap, False, prop_tick_ts=None)[0]
    assert not sl.check_motor_test_allowed(snap, False, None, 15.0, 1.0)[0]


def test_logic_props_tick_resets():
    from gcs.service_page import ServicePage
    r = ready()
    svc = ServicePage(r.hub)
    try:
        def tick():
            svc.refresh_ui()
            svc.chk_props_off.setChecked(True)
            svc.refresh_ui()
            assert svc.chk_props_off.isChecked() and svc._prop_tick_checked[1]
        tick()
        r.d.reboot(silent_streams=True)
        assert pump(12, lambda: not svc.chk_props_off.isChecked()), "tick survived a reboot"
        assert pump(10, lambda: r.hub.drones[1].is_link_ok())
        tick()
        r.d.link_up = False
        assert pump(8, lambda: not svc.chk_props_off.isChecked()), "tick survived a disconnect"
        assert "5 min" not in svc.chk_props_off.text()
    finally:
        svc.timer.stop(); r.close()


def test_logic_buttons_open_the_right_page():
    from gcs import main as gm
    tmp = tempfile.mkdtemp()
    win = gm.GcsMainWindow(gm.parse_args(["--drone1", "", "--drone2", "", "--video1", "0", "--video2", "0", "--log-dir", tmp,
                                          "--out", tmp]), auto_start_hub=False)
    try:
        page = win.single_flight_page
        for item, tab, sub in (("Drone 1 link not active", win.connect_page, None), ("Live RC channels x", win.service_page, 0),
                               ("Fence is not enabled (FENCE_ENABLE != 1)", win.service_page, 1), ("GPS fix is NONE", win.check_page, None),
                               ("Pre-arm active: x", win.check_page, None)):
            page.goto_page.emit(error_help.lock_item_page(item), 1)
            assert win.tabs.currentWidget() is tab, item
            assert sub is None or win.service_page.subtabs.currentIndex() == sub, item
        win.tabs.setCurrentWidget(page)
        page.goto_page.emit(error_help.lock_item_page("Drone 2 must be disconnected or disarmed"), 1)
        assert win.tabs.currentWidget() is page and page.selected_did == 2
        assert not page.findChildren(QPushButton, "unlock") and not hasattr(page, "ed_unlock_name"), "typing is still asked"
    finally:
        win.force_close = True
        win.close()


if __name__ == "__main__":
    bad = 0
    for n, f in list(globals().items()):
        if n.startswith("test_") and callable(f) and any(a in n for a in sys.argv[1:]):
            t0 = time.monotonic()
            try:
                f()
                print(f"PASS {n} ({time.monotonic() - t0:.0f} s)", flush=True)
            except Exception as e:
                bad += 1
                import traceback
                if os.environ.get("TB"):
                    traceback.print_exc()
                print(f"FAIL {n}: {type(e).__name__}: {str(e)[:500]}", flush=True)
    sys.stdout.flush()
    os._exit(1 if bad else 0)
