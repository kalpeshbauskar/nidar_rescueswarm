#!/usr/bin/env python3
"""One test (or more) per finding of the real-drone review. Fake drones on 127.0.0.1 only.

The REAL SingleFlightPage is used with its REAL 250 ms timer, real clicks, and a REAL backup file.
"Real drone" here = made-up port /dev/ttyFAKEn that tests/fake_copter.py maps to local UDP.
Usage: [SHOW=1] python3 tests/test_review_findings.py [name-part ...]
"""
import os
import shutil
import sys
import tempfile
import time
import traceback

os.environ["MAVLINK20"] = "1"
if not os.environ.get("SHOW"):              # SHOW=1 opens the real page so you can watch
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
os.environ["HOME"] = tempfile.mkdtemp(prefix="gcs_home_")   # never touch the operator's own files
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "tests"))

from fake_copter import FakeCopter, SAFE_PARAMS, map_fake_serial
from gcs.before_flight import ITEMS
from PyQt5.QtWidgets import QApplication, QMessageBox

import control_centre as cc
from gcs import flight_logic as fl
from gcs import logic
from gcs import service_logic as sl
from gcs import single_flight_logic as sfl
from gcs.drone_hub import SharedDroneHub
from gcs.launcher import MissionLauncher
from gcs.single_flight_page import SingleFlightPage

sfl.play_alarm_sound_async = lambda *a, **k: (True, "")
sfl.test_sound_device = lambda *a, **k: (True, "")
sfl.LINK_GOOD_MIN_S = 1.0     # shortened wait; the SITL cycle uses the full 60 s

APP = QApplication.instance() or QApplication(sys.argv)
BOXES = []                    # every message box: (title, text)
ANSWER = {"value": QMessageBox.Yes, "hook": None}
_port = [int(os.environ.get("RF_PORT", "15100"))]   # another base port lets groups run side by side


def _box(_parent, title, text, *a, **k):
    BOXES.append((title, text))
    if ANSWER["hook"]:
        ANSWER["hook"](title)
    return ANSWER["value"]


for _n in ("warning", "critical", "question", "information"):
    setattr(QMessageBox, _n, staticmethod(_box))
SingleFlightPage._rf_real_ask = SingleFlightPage._ask_fly_anyway
SingleFlightPage._ask_fly_anyway = lambda self, did, what, warns, moved=False: _box(
    self, f"{what} WARNINGS", "\n".join(f"- {w}" for w in warns)) == QMessageBox.Yes


def pump(s, until=None):
    end = time.monotonic() + s
    while time.monotonic() < end:
        APP.processEvents()
        if until and until():
            return True
        time.sleep(0.01)
    return bool(until and until())


class Rig:
    """Hub + real page (timer running) + fake drone(s)."""

    def __init__(self, real=True, two=False, ready=True, **drone_kw):
        BOXES.clear()
        shutil.rmtree(sl.DEFAULT_BACKUP_DIR, ignore_errors=True)     # no backup left from the test before
        ANSWER.update(value=QMessageBox.Yes, hook=None)
        self.real, self.drones, ports = real, {}, {1: "", 2: ""}
        self.udp = {}
        for did in ((1, 2) if two else (1,)):
            _port[0] += 1
            self.udp[did] = _port[0]
            ports[did] = f"udpin:127.0.0.1:{_port[0]}"
            if real:
                ports[did] = f"/dev/ttyFAKE{_port[0]}"
                map_fake_serial(ports[did], _port[0])
            self.drones[did] = FakeCopter(_port[0], did, simulator=not real, **drone_kw)
        self.d = self.drones[1]
        self.events = []
        self.logger = cc.SessionLogger(tempfile.mkdtemp(prefix="rig_"), {})
        self.hub = SharedDroneHub(ports, self.logger, lambda s, m: self.events.append((s, m)), lambda *_: None)
        self.hub.start()
        if real:
            for did in self.drones:
                self.hub.set_port_usb_meta(did, "CP2102 USB to UART Bridge", "USB VID:PID=10C4:EA60", hm30_confirmed=True)
        self.page = SingleFlightPage(self.hub)
        if os.environ.get("SHOW"):
            self.page.resize(1366, 768)
            self.page.show()
        self.status = []
        self.page.action_status.connect(lambda d, t, c: self.status.append(t))
        assert self.page.timer.isActive()
        assert pump(6, lambda: self.hub.get_conn_snapshot(1)["link_ok"]), "no link to fake drone"
        assert pump(6, lambda: self.hub.drones[1].snapshot()["battery_v"] is not None), "no telemetry"
        if ready:
            self.make_ready()

    def backup(self, did=1, when=None):
        self.hub.request_all_params(did)
        n = len(self.drones[did].params)
        assert pump(6, lambda: self.hub.service_snapshot(did)["param_total_count"] >= n
                    and len(self.hub.service_snapshot(did)["params"]) >= n), "params not read"
        ss = self.hub.service_snapshot(did)
        ok, path, _ = sl.save_param_backup(did, ss["params"], now_wall=when, expected_count=ss["param_total_count"])
        assert ok, path

    def make_ready(self):
        if self.real:
            self.tick_before_flight()
            self.backup()
            pump(0.6)
            self.pilot_tests()
        ok = pump(8, lambda: self.page._is_lock_open_for(1)[0])
        assert ok, f"lock never opened: {self.page._is_lock_open_for(1)[1]}"

    def tick_before_flight(self):
        for did in (1, 2):
            self.hub.before_flight[did].update(k for k, _t in ITEMS)

    def pilot_tests(self):
        t = self.hub.pilot_tests[1]
        for _ in range(3):
            self.d.pilot_tests()
            if pump(6, lambda: t.sticks_ts and t.loiter_ts):
                break
        assert t.sticks_ts and t.loiter_ts, (t.moves(), t.sticks_ts, t.loiter_ts)
        pump(0.4)

    def missing(self):
        return "\n".join(self.page._is_lock_open_for(1)[1])

    def warned(self):
        return "\n".join(self.page._checks_for(1, "TAKE OFF")[1])

    def fly(self, alt=5.0):
        self.page.sp_alt.setValue(alt)
        self.page._on_takeoff_clicked()
        assert pump(12, lambda: self.d.alt >= alt - 0.2), f"fake did not climb: {self.status}"
        pump(1.5)

    def shown(self):
        """All text a pilot can read on the page now."""
        from PyQt5.QtWidgets import QLabel
        return "\n".join(w.text() for w in self.page.findChildren(QLabel) if not w.isHidden())

    def close(self):
        self.page.timer.stop()
        self.hub.stop()
        for d in self.drones.values():
            d.stop()
        self.logger.close()


def upload_mission(r, pts=2):
    p = r.page
    p._on_sm_use_gps()
    home = p._sm_home[1]
    for i in range(pts):
        p._on_sm_map_click(home[0] + (i + 1) * 5 / 111320.0, home[1])
    p.sp_sm_alt.setValue(6.0)
    p._on_sm_upload()
    assert pump(8, lambda: "VERIFIED READY" in p.lbl_sm_info.text()), (BOXES, r.status)


# ============================================================ 1. pilot takes over
def test_f01_pilot_takes_over_in_climb_delayed_link():
    r = Rig(hb_hz=1.0, climb_ms=0.5)
    try:
        r.d.link_delay_s = 0.8
        r.page._on_takeoff_clicked()
        assert pump(12, lambda: r.d.alt > 0.8), r.status
        r.d.pilot("LOITER")
        pump(28)       # longer than the 25 s take-off limit
        late = r.d.flight_cmds(after=r.d.pilot_took_at)
        assert late == [], f"GCS sent {late} after the pilot took over"
        assert "PILOT HAS CONTROL" in r.page.lbl_control_banner.text(), r.page.lbl_control_banner.text()
    finally:
        r.close()


def test_f01_pilot_takes_over_heartbeats_3s_late():
    r = Rig(hb_hz=1.0, climb_ms=0.5)
    try:
        r.page._on_takeoff_clicked()
        assert pump(12, lambda: r.d.alt > 0.8), r.status
        r.d.hb_delay_s = 3.0        # link now looks lost, and late heartbeats still say GUIDED
        r.d.pilot("LOITER")
        pump(12)
        late = r.d.flight_cmds(after=r.d.pilot_took_at)
        assert late == [], f"GCS sent {late} after the pilot took over"
    finally:
        r.close()


def test_f01_takeoff_refused_while_pilot_takes_over():
    r = Rig(hb_hz=1.0)
    try:
        r.d.refuse.add(22)
        r.d.hb_delay_s = 1.4
        pump(5)                      # the delay itself looks like a short link loss: wait until steady
        r.d.on_cmd = lambda c, m: r.d.pilot("LOITER") if c == 22 else None
        r.page._on_takeoff_clicked()
        assert pump(12, lambda: r.d.pilot_took_at is not None), r.status
        pump(6)
        late = r.d.flight_cmds(after=r.d.pilot_took_at + 0.02)
        assert late == [], f"failed step sent {late} over the pilot"
    finally:
        r.close()


def test_f01_pilot_switches_between_guided_and_arm():
    r = Rig(hb_hz=1.0)
    try:
        r.d.link_delay_s = 0.5
        r.d.on_cmd = lambda c, m: r.d.pilot("LOITER") if c == 512 and m.param1 == 0 and not r.d.pilot_took_at else None
        real = r.page._is_lock_open_for     # old code has no 512: switch right after GUIDED instead
        orig = r.d.on_cmd

        def cmd(c, m):
            orig(c, m)
            if c == 176 and not r.d.pilot_took_at:
                import threading
                threading.Timer(0.1, lambda: r.d.pilot_took_at or r.d.pilot("LOITER")).start()
        r.d.on_cmd = cmd
        r.page._on_takeoff_clicked()
        pump(8)
        assert r.d.pilot_took_at
        late = r.d.flight_cmds(after=r.d.pilot_took_at)
        assert late == [] and not r.d.armed, f"armed after pilot took over: {late}"
    finally:
        r.close()


def test_f01_pilot_takes_over_in_mission_hold():
    r = Rig(hb_hz=1.0)
    try:
        upload_mission(r)
        r.page._on_sm_start()
        assert pump(15, lambda: r.d.alt > 5.5), r.status
        pump(3)
        r.d.pilot("LOITER")
        pump(12)
        late = r.d.flight_cmds(after=r.d.pilot_took_at)
        assert late == [], f"GCS took the drone back: {late}"
    finally:
        r.close()


# ============================================================ 2. LAND / RTL / ABORT always work
def _mute_test(click, mode):
    r = Rig()
    try:
        r.fly()
        r.d.mute = True
        pump(3.2)
        assert not r.hub.get_conn_snapshot(1)["link_ok"]
        r.d.ignore_mode_change = True
        n0, t0 = len(r.d.cmds), time.monotonic()
        click(r)
        pump(4.5)
        got = [c for c in r.d.cmds[n0:] if c[1] in (176, 20, 21)]
        assert got and got[0][0] - t0 < 1.0, f"not sent at once on a dead-looking link: {got}"
        assert len(got) >= 3, f"not repeated: {got}"
        assert "NOT CONFIRMED" in r.shown() or r.hub.drones[1].snapshot()["abort_status"] == "NOT CONFIRMED", "no clear warning"
        r.d.ignore_mode_change = False
        r.d.mute = False
        assert pump(5, lambda: r.d.mode == mode), "drone never got it"
        pump(2.5)
        n1 = len(r.d.flight_cmds())
        pump(3)
        assert len(r.d.flight_cmds()) == n1, "kept sending after the mode changed"
        assert "NOT CONFIRMED" not in r.shown()
    finally:
        r.close()


def test_f02_land_on_dead_looking_link():
    _mute_test(lambda r: r.page._on_land_clicked(), 9)


def test_f02_rtl_on_dead_looking_link():
    _mute_test(lambda r: r.page._on_rtl_clicked(), 6)


def test_f02_abort_on_dead_looking_link():
    _mute_test(lambda r: r.hub.trigger_abort_rtl(), 6)


def test_f02_land_packets_lost():
    r = Rig()
    try:
        r.fly()
        r.d.drop[176] = 2
        r.page._on_land_clicked()
        assert pump(8, lambda: r.d.mode == 9), "LAND was lost and never repeated"
    finally:
        r.close()


def test_f02_land_repeats_stop_when_pilot_takes_over():
    r = Rig()
    try:
        r.fly()
        r.d.ignore_mode_change = True
        r.page._on_land_clicked()
        pump(3.5)
        assert len([c for c in r.d.cmds if c[1] == 176 and c[3] == 9]) >= 3, "not repeated"
        r.d.pilot("LOITER")
        pump(1.5)
        t = time.monotonic()
        pump(4)
        assert r.d.flight_cmds(after=t) == []
        assert "PILOT HAS CONTROL" in r.page.lbl_control_banner.text()
    finally:
        r.close()


def test_f02_abort_stops_a_running_mission_start():
    r = Rig()
    try:
        upload_mission(r)
        r.page._on_sm_start()
        assert pump(15, lambda: r.d.alt > 5.5), r.status
        pump(2)
        r.hub.trigger_abort_rtl()
        pump(12)
        assert r.d.mode == 6, f"mode is {r.d.mode}: mission sequence overrode ABORT"
    finally:
        r.close()


def test_f02_link_loss_in_takeoff_does_not_leave_it_hovering():
    r = Rig(climb_ms=0.7)
    try:
        r.page._on_takeoff_clicked()
        assert pump(10, lambda: r.d.alt > 1.0), r.status
        r.d.mute = True
        pump(5)
        r.d.mute = False
        assert pump(10, lambda: r.d.mode == 9), f"left hovering in GUIDED: {r.status[-3:]}"
    finally:
        r.close()


# ============================================================ 3. old data
def test_f03_reboot_with_new_battery_closes_lock():
    r = Rig()
    try:
        r.d.reboot()
        r.d.mode, r.d.volts, r.d.pct, r.d.sats = 5, 22.0, 40, 6
        pump(9)
        assert pump(8, lambda: r.hub.drones[1].snapshot()["battery_pct"] == 40), "streams never requested again"
        w = r.warned()       # battery and tests only warn, but never from data before the reboot
        assert "Battery 40%" in w and "BATTERY NOT FULL" in w and "Satellites 6" in w, w
        assert "stick" in w and "Loiter" in w, "pilot tests survived a reboot"
    finally:
        r.close()


def test_f03_stopped_streams_close_lock():
    r = Rig()
    try:
        r.d._due = lambda mid, now: False      # heartbeats only
        pump(8)
        assert not r.page._is_lock_open_for(1)[0], "lock open with heartbeats only"
    finally:
        r.close()


def test_f03_abort_with_old_height_sends_rtl():
    r = Rig()
    try:
        r.d.armed = True
        pump(1.5)
        r.d._due = lambda mid, now: False      # height frozen at 0 m
        r.d.alt, r.d.landed, r.d.mode = 20.0, False, 4
        pump(4)
        r.hub.trigger_abort_rtl()
        assert pump(8, lambda: r.d.mode == 6), f"ABORT never sent RTL: {r.d.flight_cmds()}"
    finally:
        r.close()


# ============================================================ 4. localhost is not proof of a simulator
def test_f04_real_drone_on_localhost_gets_full_locks():
    r = Rig(real=False, ready=False)
    r.close()
    _port[0] += 1
    d = FakeCopter(_port[0], 1, simulator=False)
    hub = SharedDroneHub({1: f"udpin:127.0.0.1:{_port[0]}", 2: ""}, r.logger, lambda *_: None, lambda *_: None)
    r.logger = hub.logger = cc.SessionLogger(tempfile.mkdtemp(), {})
    hub.start()
    page = SingleFlightPage(hub)
    try:
        pump(5)
        blocks, warns = page._checks_for(1)       # a simulator never gets the HM30 line
        assert any("HM30" in m for m in warns), f"real drone treated as simulator: {blocks} {warns}"
        assert hub.get_conn_snapshot(1)["medium"] != "simulator" and not hub.is_proven_sim(1)
        hub.ports[2] = "udpin:127.0.0.1:1"
        assert not MissionLauncher(hub, True).is_allowed(), "START MISSION allowed on a real drone"
        up_ok, msg = hub.upload_plan(1, {"mission": {"items": []}})
        assert not up_ok and "BLOCKED" in msg, msg
    finally:
        page.timer.stop(); hub.stop(); d.stop()


def test_f04_real_sitl_like_drone_is_a_simulator():
    r = Rig(real=False, volts=12.6)
    try:
        assert r.page._is_lock_open_for(1)[0], r.missing()
        assert pump(6, lambda: r.hub.get_conn_snapshot(1)["medium"] == "simulator")
        assert r.page._is_lock_open_for(1)[0], r.missing()
    finally:
        r.close()


# ============================================================ 5. backup and settings lock
def test_f05_lock_opens_with_real_backup_file():
    r = Rig()        # Rig asserts that the lock opens from a file saved by save_param_backup
    try:
        assert "MISSING" not in r.page.lbl_backup_ts.text(), r.page.lbl_backup_ts.text()
    finally:
        r.close()


def test_f05_old_backup_or_changed_param_keeps_lock():
    r = Rig()
    try:
        r.d.params["RTL_ALT"] = 3000.0
        r.hub.refresh_params(1)
        assert pump(4, lambda: "RTL_ALT" in r.warned()), r.warned()
        r.d.params["RTL_ALT"] = 1500.0
        r.hub.refresh_params(1)
        pump(1)
        for f in os.listdir(sl.DEFAULT_BACKUP_DIR):
            os.remove(os.path.join(sl.DEFAULT_BACKUP_DIR, f))
        r.backup(when=time.time() - 86400)
        pump(0.5)
        assert "backup" in r.warned().lower(), r.warned()
    finally:
        r.close()


def _param_lock(name, bad, word):
    r = Rig(ready=False, params={name: bad})
    try:
        r.backup()
        pump(0.6)
        r.pilot_tests()
        pump(2.5)
        assert word in r.missing(), f"{name}={bad} accepted: {r.missing()!r}"
    finally:
        r.close()


def test_f05_arming_check_must_be_1():
    _param_lock("ARMING_CHECK", 0.0, "ARMING_CHECK")


def test_f05_gcs_failsafe_must_be_on():
    _param_lock("FS_GCS_ENABLE", 0.0, "FS_GCS_ENABLE")


def test_f05_mygcs_must_match():
    _param_lock("SYSID_MYGCS", 255.0, "SYSID_MYGCS")


# ============================================================ 6 - 13
def test_f06_takeoff_or_start_while_hovering_sends_nothing():
    r = Rig()
    try:
        upload_mission(r)
        r.fly()
        t = time.monotonic()
        r.page._on_takeoff_clicked()
        pump(3)
        r.page._on_sm_start()
        pump(3)
        assert r.d.flight_cmds(after=t) == [], f"sent while hovering: {r.d.flight_cmds(after=t)}"
        assert r.d.mode == 4
    finally:
        r.close()


def test_f07_guided_refused_means_no_arm():
    r = Rig()
    try:
        r.d.refuse.add(176)
        r.page._on_arm_clicked()
        pump(5)
        assert not [c for c in r.d.cmds if c[1] == 400 and c[2] == 1], "armed without GUIDED"
        assert not any("ARMED in GUIDED" in s for s in r.status)
    finally:
        r.close()


def test_f07_disarm_cancels_pending_arm():
    r = Rig()
    try:
        r.d.link_delay_s = 0.8
        r.page._on_arm_clicked()
        pump(0.3)
        r.page._on_disarm_clicked()
        pump(5)
        assert not r.d.armed, "ARM arrived after DISARM"
    finally:
        r.close()


def test_f08_lock_checked_again_after_warning_box():
    r = Rig()
    try:
        r.page.sp_alt.setValue(15.0)

        def expire(title):
            if "WARNINGS" in title:
                r.d.fix = 2
                pump(2)
        ANSWER["hook"] = expire
        r.page._on_takeoff_clicked()
        pump(3)
        assert r.d.flight_cmds() == [], f"took off without a GPS fix: {r.d.flight_cmds()}"
    finally:
        r.close()


def test_f09_edit_during_upload_is_not_verified():
    r = Rig()
    try:
        p = r.page
        p._on_sm_use_gps()
        h = p._sm_home[1]
        p._on_sm_map_click(h[0] + 5e-5, h[1])
        r.d.link_delay_s = 0.15
        p._on_sm_upload()
        pump(0.3)
        p._on_sm_map_click(h[0] + 9e-5, h[1])
        pump(7)
        assert "VERIFIED READY" not in p.lbl_sm_info.text()
        p._on_sm_start()
        pump(2)
        assert r.d.flight_cmds() == []
    finally:
        r.close()


def test_f09_height_is_kept_per_drone():
    r = Rig()
    try:
        upload_mission(r)
        r.page.select_drone(2)
        r.page.sp_sm_alt.setValue(20.0)
        r.page.select_drone(1)
        pump(0.3)
        r.page._on_sm_start()
        assert pump(8, lambda: [c for c in r.d.cmds if c[1] == 22]) or BOXES, r.status
        tk = [c for c in r.d.cmds if c[1] == 22]
        assert not tk or tk[0][4] == 6.0, f"drone 1 told to climb to {tk[0][4]} m, mission is 6 m"
    finally:
        r.close()


def test_f09_moved_drone_is_shown_before_start():
    r = Rig()
    try:
        upload_mission(r)
        r.d.lat += 20 / 111320.0
        pump(1.5)
        BOXES.clear()
        ANSWER["value"] = QMessageBox.No                 # CANCEL
        r.page._on_sm_start()
        pump(3)
        assert len(BOXES) == 1 and "20 m from the uploaded launch point" in BOXES[0][1], BOXES
        assert r.d.flight_cmds() == [], "started after CANCEL"
    finally:
        r.close()


def test_f10_hold_reports_the_truth():
    r = Rig(climb_ms=0.8)
    try:
        r.page._on_takeoff_clicked()
        assert pump(10, lambda: r.d.alt > 1.5), r.status
        r.page._on_hold_clicked()
        pump(5)
        assert r.d.alt < 3.5, "HOLD did not stop the climb"
        assert any("HOLD CONFIRMED" in s for s in r.status), r.status[-3:]
        r.d.pilot("LOITER")
        pump(2)
        r.d.refuse.add(176)
        r.status.clear()
        r.page._on_hold_clicked()
        pump(5)
        assert not any("HOLD sent" in s or "HOLD CONFIRMED" in s for s in r.status), r.status
        assert "NOT CONFIRMED" in r.shown()
    finally:
        r.close()


def test_f11_prearm_text_clears_and_bit_is_used():
    r = Rig()
    try:
        r.d.bits_health &= ~(1 << 28)
        r.d.text("PreArm: Compass not calibrated")
        assert pump(4, lambda: "re-arm" in r.missing()), r.missing()
        r.d.bits_health |= 1 << 28
        assert pump(5, lambda: "re-arm" not in r.missing()), "old pre-arm text kept the lock closed"
        r.d.bits_health &= ~(1 << 28)          # failing, but the text was lost on the radio
        assert pump(5, lambda: "re-arm" in r.missing()), "failed pre-arm bit ignored"
    finally:
        r.close()


def test_f12_dgps_is_accepted():
    r = Rig(fix=4)
    try:
        assert "GPS" not in r.missing()
    finally:
        r.close()


def test_f13_failsafe_is_not_called_pilot():
    r = Rig()
    try:
        r.fly()
        r.d.text("Battery Failsafe")
        r.d.mode = 6
        pump(1.5)
        assert "FAILSAFE" in r.page.lbl_control_banner.text(), r.page.lbl_control_banner.text()
        pump(11.5)
        assert "FAILSAFE" in r.page.lbl_control_banner.text(), r.page.lbl_control_banner.text()
        r.d.pilot("LOITER")
        pump(1.5)
        assert "PILOT HAS CONTROL" in r.page.lbl_control_banner.text()
    finally:
        r.close()


# ============================================================ C. battery
def test_c_battery_never_skipped_on_real_drone():
    for kw in ({"volts": 12.6}, {"volts": 22.8}, {"volts": 65.535}):
        r = Rig(ready=False, **kw) if kw["volts"] < 60 else None
        if r is None:
            continue
        try:
            pump(2)
            assert "BATTERY" in r.warned(), f"{kw}: {r.warned()}"
        finally:
            r.close()


def test_c_missing_voltage_or_wrong_cell_count_locks():
    r = Rig()
    try:
        with r.hub.drones[1].lock:
            r.hub.drones[1].battery_v = None
        r.d._due = (lambda f: lambda mid, now: mid != 1 and f(mid, now))(r.d._due)
        pump(7)
        assert "BATTERY" in r.warned().upper(), "no voltage: check skipped"
    finally:
        r.close()
    fl.save_battery_cells({1: 4, 2: 4}, fl.BATTERY_CFG_PATH)
    r = Rig(ready=False, volts=22.0)          # empty 6S pack, app set to 4S = 5.5 V/cell
    try:
        pump(2)
        assert "BATTERY" in r.warned().upper(), "impossible 5.5 V/cell accepted as full"
    finally:
        r.close()
        os.remove(fl.BATTERY_CFG_PATH)


# ============================================================ A. live-data code
def _groups(r, sim=False, cells=6, **patch):
    ss = r.hub.service_snapshot(1)
    ss.update(patch)
    legacy = [(k, k, "GREEN", "ok") for k in ("fence", "fence_alt", "rtl_alt", "link", "wpnav_speed", "rtl_loit",
                                               "plan_ok", "rally_pt", "pad_wait", "bays", "camera", "rtk")]
    ok, g = fl.evaluate_grouped_checks(1, service_snap=ss, legacy_checks=legacy, cells=cells, is_simulator=sim,
                                       rec_status={"active": True})
    return ok, {k: (st, det) for _t, rows in g for k, _l, st, det in rows}


def test_a_check_page_measures_instead_of_guessing():
    r = Rig()
    try:
        assert pump(6, lambda: r.hub.service_snapshot(1)["msg_ts"].get("vibration")
                    and r.hub.service_snapshot(1)["msg_ts"].get("home"))
        rep = lambda **k: _groups(r, **k)
        ok, f = rep()
        assert "V average" in f["pwr_cell"][1], f"pack voltage shown as a cell: {f['pwr_cell']}"
        ss = r.hub.service_snapshot(1)
        log = 1 << 24                                  # MAV_SYS_STATUS_LOGGING
        assert f["rec_sd"][0] == fl.STATUS_NODATA and not ok, "logging not reported, but READY"
        base = dict(sensors_present=ss["sensors_present"] | log, sensors_enabled=ss["sensors_enabled"] | log,
                    sensors_health=ss["sensors_health"] | log)
        ok, f = rep(**base)
        assert ok, {k: v for k, v in f.items() if v[0] != fl.STATUS_GOOD}
        assert rep(**dict(base, sensors_enabled=base["sensors_enabled"] & ~(1 << 15)))[1]["ctl_safety"][0] == fl.STATUS_ACT
        assert rep(**dict(base, sensors_health=base["sensors_health"] & ~log))[1]["rec_sd"][0] == fl.STATUS_ACT
    finally:
        r.close()


def test_a_cleared_failsafe_is_not_a_failsafe():
    now = time.monotonic()
    b = lambda txt, m="LOITER", t=2.0: fl.classify_failsafe_banner(did=1, real_mode=m, armed=True,
                                        statustexts_mono=[(now - t, txt)], proximity_alert=None, now_mono=now)
    for txt in ("Radio Failsafe Cleared", "GCS Failsafe Cleared", "EKF Failsafe Cleared"):
        assert b(txt) is None, b(txt)
    assert "CONTINUES" in b("GCS Failsafe - Continuing Auto Mode", "AUTO")["doing"]
    assert b("Battery Failsafe", t=2.0)["key"] != b("Battery Failsafe", t=6.0)["key"], "second failsafe would be silent"


def test_a_fence_breach_is_shown():
    r = Rig()
    try:
        r.fly()
        send, enc = r.d._send, r.d.conn.mav.fence_status_encode
        r.d._send = lambda m, extra=0.0: send(enc(1, 1, 3, 0) if m.get_type() == "FENCE_STATUS" else m, extra)
        r.d.mode = 6
        assert pump(5, lambda: "FAILSAFE (RTL)" in r.page.lbl_control_banner.text()), r.page.lbl_control_banner.text()
        assert "GOOD" not in r.page.live_panel.nvals["fs"].text()
    finally:
        r.close()


def test_a_old_mission_time_is_not_restored():
    p = os.path.join(tempfile.mkdtemp(), "t.json")
    fl.save_mission_timer_state({"mission_started_wall": time.time() - 86400, "mission_stopped_wall": None}, p)
    assert fl.load_mission_timer_state_if_active(True, path=p) is None
    fl.save_mission_timer_state({"mission_started_wall": time.time() - 300, "mission_stopped_wall": None}, p)
    assert fl.load_mission_timer_state_if_active(True, path=p) is not None


def _launcher(r):
    from gcs.launcher import MissionLauncher
    ln = MissionLauncher(r.hub, simulator_flag=True)
    if hasattr(r.hub, "is_proven_sim"):
        assert pump(8, ln.is_allowed), "simulators not proven"
    assert ln.start()
    return ln


def test_a_mission_launcher_never_flies_over_the_pilot():
    r = Rig(real=False, two=True, ready=False, volts=12.6)
    try:
        ln = _launcher(r)
        assert pump(10, lambda: r.d.alt > 2.0), r.events[-4:]
        r.d.link_delay_s = 0.6
        assert pump(10, lambda: r.d.alt >= 8.7)
        r.d.pilot("LOITER")
        pump(8)
        assert not r.d.flight_cmds(after=r.d.pilot_took_at), r.d.flight_cmds(after=r.d.pilot_took_at)
        assert r.d.mode == 5 and not ln.running
        assert not r.drones[2].flight_cmds(), "drone 2 started"
    finally:
        r.close()


def test_a_mission_launcher_auto_refused_does_not_leave_it_hovering():
    r = Rig(real=False, two=True, ready=False, volts=12.6)
    try:
        r.d.on_cmd = lambda c, m: (r.d.refuse.add if c == 176 and m.param2 == 3 else r.d.refuse.discard)(176)
        _launcher(r)
        assert pump(25, lambda: r.d.mode == 9), (r.d.mode, r.events[-4:])
    finally:
        r.close()


def test_a_service_auto_disarm_not_over_the_pilot():
    from gcs.service_page import ServicePage
    for pilot, expected in ((False, True), (True, False)):
        r = Rig(real=False, ready=False, volts=12.6)
        pg = ServicePage(r.hub)
        try:
            pump(2)
            r.d.armed = True
            r.hub.arm_origin[1] = "service"
            assert pump(4, lambda: r.hub.drones[1].armed)
            pg._arm_mode = {1: r.hub.drones[1].mode}
            if pilot:
                r.d.pilot("ALT_HOLD")
                pump(1.5)
            pg._arm_deadline[1] = time.monotonic() + 0.3
            end = time.monotonic() + 2.5
            while time.monotonic() < end:
                pg.refresh_ui()
                pump(0.1)
            sent = any(c[1] == 400 for c in r.d.cmds)
            assert sent == expected, f"pilot={pilot}: DISARM sent={sent}"
        finally:
            for t in pg.findChildren(type(r.page.timer)):
                t.stop()
            r.close()


# ============================================================ B. READY
def test_b_ready_never_hides_red_or_unmeasured():
    r = Rig()
    try:
        assert pump(6, lambda: r.hub.service_snapshot(1)["msg_ts"].get("vibration")
                    and r.hub.service_snapshot(1)["msg_ts"].get("home"))
        ss = r.hub.service_snapshot(1)
        log = 1 << 24
        good = {k: ss[k] | log for k in ("sensors_present", "sensors_enabled", "sensors_health")}
        assert _groups(r, **good)[0]
        for kind in ("gps_raw", "ekf", "sys_status", "vibration", "rc", "battery", "heartbeat", "home"):
            ts = {k: v for k, v in ss["msg_ts"].items() if k != kind}
            ok, _ = _groups(r, **dict(good, msg_ts=ts))
            assert not ok, f"READY although {kind} was never received"
        for name in ("FS_THR_ENABLE", "BATT_FS_LOW_ACT", "FS_GCS_ENABLE", "ARMING_CHECK", "SYSID_MYGCS"):
            for val in (0.0, None):
                par = dict(ss["params"], **{name: val})
                assert not _groups(r, **dict(good, params=par))[0], f"READY with {name}={val}"
    finally:
        r.close()


def test_c_simulator_battery_is_not_called_empty():
    r = Rig(real=False, volts=12.6)
    try:
        assert pump(15, lambda: "SIM_BATT_VOLTAGE" in r.hub.service_snapshot(1)["params"])
        pump(0.6)
        t = r.page.live_panel.lbl_batt.text()
        assert "NOT FULL" not in t and "4.20V/cell" in t, t
    finally:
        r.close()


# ============================================================ D. connection and main pages
def test_d_hm30_tick_never_moves_to_another_port():
    from gcs.connect_page import ConnectPage
    meta = [{"device": "/dev/ttyFAKEA", "description": "CP2102 USB to UART", "hwid": "USB VID:PID=10C4:EA60"},
            {"device": "/dev/ttyFAKEB", "description": "CubeOrange", "hwid": "USB VID:PID=2DAE:1016"}]
    old = logic.list_available_serial_ports
    logic.list_available_serial_ports = lambda: meta
    log = cc.SessionLogger(tempfile.mkdtemp(), {})
    hub = SharedDroneHub({1: "", 2: ""}, log, lambda *_: None, lambda *_: None, auto_connect=False)   # never started
    pg = ConnectPage(hub, ports_config_path=os.path.join(tempfile.mkdtemp(), "p.json"))
    try:
        c = pg.cards[1]
        med = lambda: hub.get_conn_snapshot(1)["medium"]

        def go(port):
            c.cmb_port.setCurrentText(port)
            pg._on_connect_slot(1, port, 57600)
            pg.refresh_ui()
        c.cmb_port.setCurrentText("/dev/ttyFAKEA")
        c.chk_hm30.setChecked(True)
        pg.refresh_ui()
        go("/dev/ttyFAKEA")
        assert med() == "radio", med()
        go("/dev/ttyFAKEB")
        assert med() == "USB" and hub.conn_info[1]["usb_looks_like_fc"], "Cube USB taken for the HM30"
        go("/dev/ttyFAKEA")
        assert med() == "USB", "tick came back by itself"
        c.cmb_port.setCurrentText("/dev/ttyFAKEC")      # unknown device
        c.chk_hm30.setChecked(True)
        go("/dev/ttyFAKEC")
        assert med() != "radio", "unknown USB device accepted as HM30"
    finally:
        pg.timer.stop(); hub.stop(); logic.list_available_serial_ports = old


def test_d_main_window_with_armed_drone():
    from gcs import main as gm
    _port[0] += 2
    d = FakeCopter(_port[0], 1, simulator=False)
    tmp = tempfile.mkdtemp()
    win = gm.GcsMainWindow(gm.parse_args(["--simulator", "--drone1", f"udpin:127.0.0.1:{_port[0]}", "--drone2", "udpin:127.0.0.1:1",
                                          "--video1", "0", "--video2", "0", "--log-dir", tmp, "--out", tmp]))
    try:
        BOXES.clear()
        ANSWER.update(value=QMessageBox.No, hook=None)
        d.armed = True
        assert pump(6, lambda: win.hub.drones[1].armed)
        pump(0.5)
        assert "TREAT AS REAL DRONE D1" in win.mode_badge.text(), "real drone on localhost shown as SIM"
        assert not win.close() and "ARMED" in BOXES[-1][0], "closed with an armed drone without asking"
        assert win.hub.running
    finally:
        d.armed = False
        win.force_close = True
        win.close(); d.stop()


def test_d_ports_swapped_usb_details_move_with_port():
    r = Rig(ready=False)
    try:
        r.hub.conn_info[1].update(usb_desc="A", hm30_confirmed=True)
        r.hub.conn_info[2].update(usb_desc="B", hm30_confirmed=False)
        p1 = r.hub.ports[1]
        r.hub.ports.update({1: "", 2: p1})
        r.hub._apply_swapped_ports("", 57600, p1, 57600, False, True)
        assert r.hub.conn_info[2]["usb_desc"] == "A" and r.hub.conn_info[2]["hm30_confirmed"]
    finally:
        r.close()


def _run(names):
    tests = [(n, f) for n, f in globals().items() if n.startswith("test_") and callable(f)]
    if names:
        tests = [t for t in tests if any(x in t[0] for x in names)]
    bad = []
    for n, f in tests:
        t0 = time.monotonic()
        try:
            f()
            print(f"PASS {n} ({time.monotonic() - t0:.0f} s)", flush=True)
        except Exception as e:
            bad.append(n)
            first = str(e).strip().splitlines()[0][:170] if str(e).strip() else ""
            print(f"FAIL {n}: {type(e).__name__}: {first}", flush=True)
            if os.environ.get("TB"):
                traceback.print_exc()
    print(f"{len(tests) - len(bad)}/{len(tests)} passed", flush=True)
    return 1 if bad else 0


if __name__ == "__main__":
    rc = _run(sys.argv[1:])
    sys.stdout.flush()
    os._exit(rc)
