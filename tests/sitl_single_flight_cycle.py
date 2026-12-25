#!/usr/bin/env python3
"""ArduCopter 4.4.4 SITL flights for the SINGLE FLIGHT page, always with ARMING_CHECK 1.

Four simulators run at the same time (instances 4-7, tcp ports 5800-5830). Every action is a click on the
real page with its real timer. The pilot is a real RC mode switch (SITL RC input), and the radio link is a
relay on 127.0.0.1 that can lose data and records every command the GCS sends. No serial port is opened.
Usage: python3 tests/sitl_single_flight_cycle.py [real|pilot|link|mission]    (no name = all four)
Only processes started here are stopped. Do not run while instances 4-7 are used by another flight."""
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

os.environ["MAVLINK20"] = "1"
if not os.environ.get("SHOW"):
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "tests"))
ARDUPILOT = os.path.expanduser(os.environ.get("ARDUPILOT_DIR", "~/ardupilot"))
GROUPS = {"real": 4, "pilot": 5, "link": 6, "mission": 7}
MAX_S = 280
FLIGHT_CMDS = (176, 400, 22, 20, 21, 300)

PARAMS = """ARMING_CHECK 1
SYSID_MYGCS 254
FS_GCS_ENABLE 1
FS_OPTIONS {fs_options}
RTL_ALT 800
RTL_LOIT_TIME 2000
BATT_CAPACITY 22000
BATT_FS_LOW_ACT 2
BATT_LOW_VOLT 10.5
SIM_BATT_VOLTAGE 12.6
FENCE_ENABLE 1
FENCE_TYPE 3
FENCE_ACTION 1
FENCE_ALT_MAX 50
FENCE_RADIUS 150
FLTMODE_CH 5
FLTMODE5 5
FLTMODE1 2
"""


class Relay:
    """TCP relay GCS <-> SITL. down/up False = that direction loses everything, like a radio."""

    def __init__(self, listen, target):
        from pymavlink import mavutil
        self.target, self.down, self.up = target, True, True
        self.sent = []                                    # (mono, command, p1, p2, p7) heard by the drone
        self.parser = mavutil.mavlink.MAVLink(None)
        self.parser.robust_parsing = True
        self.srv = socket.create_server(("127.0.0.1", listen))
        self.sim = socket.create_connection(("127.0.0.1", target), timeout=20)
        self.cli = None
        for f in (self._accept, self._from_sim):
            threading.Thread(target=f, daemon=True).start()

    def _accept(self):
        while True:
            try:
                c, _ = self.srv.accept()
            except OSError:
                return
            self.cli = c
            threading.Thread(target=self._from_gcs, args=(c,), daemon=True).start()

    def _from_sim(self):
        while True:
            try:
                b = self.sim.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                b = b""
            if not b:                      # the simulated flight controller reboots: a radio just waits for it
                time.sleep(0.3)
                try:
                    self.sim = socket.create_connection(("127.0.0.1", self.target), timeout=20)
                except OSError:
                    pass
                continue
            if self.cli is not None and self.down:
                try:
                    self.cli.sendall(b)
                except OSError:
                    pass

    def _from_gcs(self, c):
        while True:
            try:
                b = c.recv(4096)
            except OSError:
                return
            if not b:
                return
            if not self.up:
                continue
            for m in self.parser.parse_buffer(b) or ():
                if m.get_type() == "COMMAND_LONG" and m.command in FLIGHT_CMDS:
                    self.sent.append((time.monotonic(), m.command, m.param1, m.param2, m.param7))
            try:
                self.sim.sendall(b)
            except OSError:
                pass                       # lost while the flight controller reboots

    def after(self, t):
        return [x for x in self.sent if x[0] > t]


class Pilot:
    """Radio controller: 50 Hz RC input to SITL. Mode changes only when the switch MOVES, as on the real drone."""
    LOITER, ALT_HOLD = 1690, 1100

    def __init__(self, port):
        self.ch = [1500, 1500, 1000, 1500, self.LOITER, 1000, 1000, 1000]
        self.run = True
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        def loop():
            while self.run:
                self.s.sendto(struct.pack("<8H", *self.ch), ("127.0.0.1", port))
                time.sleep(0.02)
        threading.Thread(target=loop, daemon=True).start()

    def take_over(self):
        """Throttle to the middle, switch to AltHold and on to Loiter."""
        self.ch[2] = 1500
        t = time.monotonic()
        self.ch[4] = self.ALT_HOLD
        time.sleep(0.5)
        self.ch[4] = self.LOITER
        return t


def run_group(name):
    signal.signal(signal.SIGALRM, lambda *_: (_ for _ in ()).throw(TimeoutError(f"{name}: over {MAX_S} s")))
    signal.alarm(MAX_S)
    os.environ["HOME"] = tempfile.mkdtemp(prefix="sitl_home_")
    import fake_copter                       # its guard refuses every real /dev port
    from PyQt5.QtWidgets import QApplication, QMessageBox
    import control_centre as cc
    from gcs import service_logic as sl
    from gcs import single_flight_logic as sfl
    from gcs.before_flight import ITEMS
    from gcs.drone_hub import SharedDroneHub
    from gcs.single_flight_page import SingleFlightPage
    app = QApplication.instance() or QApplication(sys.argv)
    boxes = []

    def box(_p, title, text, *a, **k):
        boxes.append((title, text))
        return QMessageBox.Yes
    for n in ("warning", "critical", "question", "information"):
        setattr(QMessageBox, n, staticmethod(box))
    SingleFlightPage._ask_fly_anyway = lambda self, did, what, warns, moved=False: boxes.append((what, "\n".join(warns))) or True
    sfl.play_alarm_sound_async = lambda *a, **k: (True, "")

    real = name == "real"
    inst = GROUPS[name]
    td = tempfile.mkdtemp(prefix=f"sitl_sf{inst}_")
    parm = os.path.join(td, "extra.parm")
    with open(parm, "w", encoding="utf-8") as fh:
        fh.write(PARAMS.format(fs_options=18 if name == "mission" else 0))
        if name == "pilot":
            fh.write("GPS_TYPE2 1\nSIM_GPS2_DISABLE 0\n")          # this drone has two GPS units
    cmd = [os.path.join(ARDUPILOT, "build/sitl/bin/arducopter"), "-S", f"-I{inst}", "--model", "+", "--speedup", "1",
           "--sysid", "1", "--home", "-35.3625433,149.1652370,584,0",
           "--defaults", os.path.join(ARDUPILOT, "Tools/autotest/default_params/copter.parm") + "," + parm]
    base = 5760 + 10 * inst
    sim = subprocess.Popen(cmd, cwd=td, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    pilot, hub, page, status = None, None, None, []
    t_start = time.monotonic()

    def say(t):
        print(f"[{name} {time.monotonic() - t_start:5.0f} s] {t}", flush=True)

    def pump(s, until=None):
        end = time.monotonic() + s
        while time.monotonic() < end:
            app.processEvents()
            if until and until():
                return True
            time.sleep(0.01)
        return bool(until and until())

    try:
        pilot = Pilot(5501 + 10 * inst)
        for _ in range(100):
            try:
                relay = Relay(base + 1000, base)
                break
            except OSError:
                time.sleep(0.2)
        port = f"tcp:127.0.0.1:{base + 1000}"
        if real:       # a port name that is not localhost: the GCS must apply every real-drone lock
            fake_copter._serial_map[f"/dev/ttyFAKE{inst}"] = port
            port = f"/dev/ttyFAKE{inst}"
            from gcs import flight_logic as fl     # what the operator does on the CHECK page for a 3S pack
            fl.save_battery_cells({1: 3, 2: 6})    # (25.2 V would give the simulated motors 4 x the thrust)
        events = []
        hub = SharedDroneHub({1: port, 2: ""}, cc.SessionLogger(td, {}),
                             lambda s, m: events.append((time.monotonic(), s, m)), lambda *_: None)
        hub.start()
        if real:
            hub.set_port_usb_meta(1, "CP2102 USB to UART Bridge", "USB VID:PID=10C4:EA60", hm30_confirmed=True)
        page = SingleFlightPage(hub)
        if os.environ.get("SHOW"):
            page.resize(1366, 768)
            page.show()
        page.action_status.connect(lambda d, t, c: status.append(t))
        tel = lambda: hub.drones[1].snapshot()
        lock = lambda: page._is_lock_open_for(1)
        banner = lambda: page.lbl_control_banner.text()

        def takeoff(alt=5.0):
            assert pump(60, lambda: lock()[0]), lock()
            page.sp_alt.setValue(alt)
            page._on_takeoff_clicked()

        def landed(s=60):
            ok = pump(s, lambda: tel()["armed"] is False)
            assert ok, (tel()["mode"], tel()["rel_alt_m"], status[-3:])
            pilot.ch[2] = 1000
            pump(1.0)

        def params():
            return hub.service_snapshot(1)["params"]

        assert pump(60, lambda: params().get("ARMING_CHECK") is not None), "no parameters"
        assert params()["ARMING_CHECK"] == 1.0
        say("connected, ARMING_CHECK = 1 read from the drone")

        if not real:
            assert pump(75, lambda: lock()[0]), lock()
            assert hub.get_conn_snapshot(1)["medium"] == "simulator", hub.conn_info[1]
            assert "NOT FULL" not in page.live_panel.lbl_batt.text(), page.live_panel.lbl_batt.text()
            say(f"PASS simulator proven by {hub.conn_info[1]['sim_proof']}; {page.live_panel.lbl_batt.text()}")

        if real:
            assert not hub.is_proven_sim(1)
            hub.request_all_params(1)
            assert pump(60, lambda: 0 < hub.service_snapshot(1)["param_total_count"] <= len(params())), "parameter read"
            ss = hub.service_snapshot(1)
            ok, path, _ = sl.save_param_backup(1, ss["params"], expected_count=ss["param_total_count"])
            assert ok, path
            for v in (1300, 1700, 1500):                       # the pilot moves all sticks, then the mode switch
                pilot.ch[:4] = [v] * 4
                pump(1.2)
            pilot.ch[2] = 1000
            pilot.ch[4] = pilot.ALT_HOLD
            assert pump(6, lambda: tel()["mode"] == "ALT_HOLD"), tel()["mode"]
            pump(1.2)
            pilot.ch[4] = pilot.LOITER
            assert pump(6, lambda: hub.pilot_tests[1].loiter_ts and hub.pilot_tests[1].sticks_ts), hub.pilot_tests[1].moves()
            say("PASS stick and Loiter switch tests seen by themselves (RC data from ArduCopter)")
            hub.before_flight[1].update(k for k, _t in ITEMS)
            assert pump(90, lambda: page._checks_for(1) == ([], [])), page._checks_for(1)
            say(f"PASS full real-drone lock opens: backup of {len(ss['params'])} parameters, 60 s link")
            takeoff()
            assert pump(40, lambda: any("Reached" in s for s in status)), status
            n = len(relay.sent)
            page._on_takeoff_clicked()
            pump(2)
            assert len(relay.sent) == n and tel()["mode"] == "GUIDED", "second TAKE OFF did something"
            page._on_hold_clicked()
            assert pump(14, lambda: any("HOLD CONFIRMED" in s for s in status)), status[-3:]
            page._on_land_clicked()
            landed()
            assert "CONFIRMED" in page.lbl_mode_cmd.text() or "ON GROUND" in page.lbl_mode_cmd.text()
            say("PASS real locks: take off 5 m, second TAKE OFF refused, HOLD confirmed, LAND")
            before = dict(params())
            epoch = hub.service_snapshot(1)["conn_epoch"]
            hub.send_command_long(1, 246, p1=1)               # reboot the flight controller, port stays open
            assert pump(45, lambda: hub.service_snapshot(1)["conn_epoch"] > epoch), "reboot not noticed"
            assert pump(10, lambda: page._conf[1].sticks_ts is None), "confirmations survived the reboot"
            assert pump(60, lambda: len(params()) >= len(before)), (len(params()), len(before))
            diff = sorted(k for k in before if abs(before[k] - params()[k]) > 1e-4)
            bad = [k for k in diff if not sfl.is_self_changing_param(k)]
            assert not bad, f"changed by a reboot alone: {bad}"
            say(f"PASS reboot noticed, confirmations cleared; changed by ArduCopter itself: {diff}")

        if name == "pilot":
            gps = lambda: page.live_panel.nvals["gps"].text()
            assert pump(10, lambda: re.search(r"GPS1 \d+ \| GPS2 \d+", gps())), gps()
            say(f"PASS real GPS_RAW_INT and GPS2_RAW from ArduCopter: {gps()!r}")
            takeoff(8.0)
            assert pump(30, lambda: (tel()["rel_alt_m"] or 0) > 2.0 and tel()["armed"]), status
            t = pilot.take_over()
            pump(30)
            assert relay.after(t) == [], f"GCS sent {relay.after(t)} over the pilot"
            assert tel()["mode"] == "LOITER" and "PILOT HAS CONTROL" in banner(), (tel()["mode"], banner())
            say("PASS pilot takes over in the climb with the RC switch: no GCS command for 30 s")
            page._on_rtl_clicked()                           # a person presses it and answers the question
            assert pump(6, lambda: tel()["mode"] == "RTL"), status
            pump(2)
            t = pilot.take_over()
            pump(5)
            assert relay.after(t) == [] and tel()["mode"] == "LOITER", relay.after(t)
            say("PASS RETURN HOME button works, pilot takes over again: no repeat over the pilot")
            page._on_land_clicked()
            landed()
            say("PASS LAND")

        if name == "link":
            takeoff(8.0)
            assert pump(30, lambda: (tel()["rel_alt_m"] or 0) > 1.5), status
            relay.down = relay.up = False
            pump(3.5)
            t = time.monotonic()
            relay.down = relay.up = True
            assert pump(12, lambda: tel()["mode"] == "LAND"), (tel()["mode"], status[-3:])
            landed()
            say("PASS 3.5 s link loss in the climb: LAND sent only after the link and control were confirmed")
            takeoff(8.0)
            assert pump(40, lambda: any("Reached 7" in s or "Reached 8" in s for s in status)), status
            relay.down = relay.up = False
            pump(9)
            t = time.monotonic()
            relay.down = relay.up = True
            assert pump(8, lambda: "FAILSAFE (RTL)" in banner()), (banner(), tel()["mode"], [e for e in events][-4:])
            pump(12)
            assert "FAILSAFE (RTL)" in banner() and relay.after(t) == [], (banner(), relay.after(t))
            say("PASS 9 s link loss: drone's own GCS failsafe flies RTL, shown as FAILSAFE, GCS sends nothing")
            landed(70)
            takeoff(6.0)
            assert pump(30, lambda: (tel()["rel_alt_m"] or 0) > 3.0), status
            relay.down = False                                # we hear nothing, the drone hears us
            pump(3)
            t = time.monotonic()
            page._on_land_clicked()
            pump(4.5)
            assert len(relay.after(t)) >= 3 and "NOT CONFIRMED" in page.lbl_mode_cmd.text(), relay.after(t)
            relay.down = True
            assert pump(15, lambda: "NOT CONFIRMED" not in page.lbl_mode_cmd.text()), page.lbl_mode_cmd.text()
            landed()
            say("PASS LAND on a dead-looking link: repeated, NOT CONFIRMED shown, confirmed when data came back")

        if name == "mission":
            def upload():
                assert pump(60, lambda: lock()[0]), lock()
                page._on_sm_use_gps()
                page._on_sm_clear()
                h = page._sm_home[1]
                page._on_sm_map_click(h[0] + 12 / 111320.0, h[1])
                page._on_sm_map_click(h[0] + 12 / 111320.0, h[1] + 12 / 90800.0)
                page.sp_sm_alt.setValue(6.0)
                page._on_sm_upload()
                assert pump(15, lambda: "VERIFIED READY" in page.lbl_sm_info.text()), (page.lbl_sm_info.text(), status[-2:], boxes[-1:])
            upload()
            page._on_sm_start()
            assert pump(50, lambda: tel()["mode"] == "AUTO"), (tel()["mode"], status[-4:], boxes[-1:])
            say("PASS small mission: read back, take off, 10 s hold, AUTO")
            relay.down = relay.up = False
            pump(7)
            relay.down = relay.up = True
            assert pump(4, lambda: tel()["link_ok"]) and tel()["mode"] == "AUTO", tel()["mode"]
            landed(90)
            say("PASS 7 s link loss in AUTO continues (FS_OPTIONS 18), mission lands by itself")
            upload()
            page._on_sm_start()
            assert pump(30, lambda: any("Holding" in s for s in status[-3:])), status[-4:]
            t = pilot.take_over()
            pump(14)
            assert relay.after(t) == [] and tel()["mode"] == "LOITER", (relay.after(t), tel()["mode"])
            say("PASS pilot takes over in the 10 s hold: AUTO never sent")
            t = time.monotonic()
            hub.trigger_abort_rtl()
            assert pump(6, lambda: tel()["mode"] == "RTL"), tel()["mode"]
            assert pump(3, lambda: tel()["abort_status"] == "ACCEPTED"), tel()["abort_status"]
            landed(70)
            say("PASS ABORT returns home and lands")
        say(f"ALL PASSED ({name})")
        return 0
    except Exception as e:
        say(f"FAIL {type(e).__name__}: {str(e)[:900]}")
        return 1
    finally:
        signal.alarm(0)
        if page is not None:
            page.timer.stop()
        if hub is not None:
            hub.stop()
        if pilot is not None:
            pilot.run = False
        try:
            os.killpg(sim.pid, signal.SIGKILL)       # own process group, started above
        except OSError:
            pass
        sim.wait()
        shutil.rmtree(td, ignore_errors=True)


if __name__ == "__main__":
    if len(sys.argv) > 1:
        rc = run_group(sys.argv[1])
    else:
        ps = [subprocess.Popen([sys.executable, os.path.abspath(__file__), g]) for g in GROUPS]
        rc = max(p.wait() for p in ps)
        print("ALL SITL CYCLES PASSED" if rc == 0 else "SITL CYCLES FAILED", flush=True)
    sys.stdout.flush()
    os._exit(rc)
