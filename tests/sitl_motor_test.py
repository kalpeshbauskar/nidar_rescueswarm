#!/usr/bin/env python3
"""TEST ALL MOTORS against the real ArduCopter 4.4.4 code (SITL, instance 8): does the motor that the page names
really get the power? The proof is SERVO_OUTPUT_RAW. Simulator only, about 60 s. The simulator is stopped at the end.

Usage: sitl_motor_test.py [FRAME_CLASS FRAME_TYPE model]   (default 1 1 x)"""
import os
import signal
import subprocess
import sys
import tempfile
import time

os.environ["MAVLINK20"] = "1"
os.environ["QT_QPA_PLATFORM"] = "offscreen"
os.environ["HOME"] = tempfile.mkdtemp(prefix="sitl_motor_")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, "tests")]
ARDUPILOT = os.path.expanduser(os.environ.get("ARDUPILOT_DIR", "/home/aastha/ardupilot"))
import fake_copter  # noqa: F401  (its guard refuses every real port)
from sitl_single_flight_cycle import Pilot
from PyQt5.QtWidgets import QApplication, QMessageBox

import control_centre as cc
from gcs import motor_test as mt
from gcs.drone_hub import SharedDroneHub
from gcs.service_page import ServicePage


def main():
    cls, typ, model = (sys.argv[1:4] + ["1", "1", "x"][len(sys.argv) - 1:])[:3]
    inst = 8 + int(cls)                                     # frames can be tested side by side
    app = QApplication([])
    QMessageBox.warning = staticmethod(lambda *a, **k: print("BOX:", a[2].splitlines()[0], flush=True) or QMessageBox.Yes)
    td = tempfile.mkdtemp(prefix="sitl_mt_")
    parm = os.path.join(td, "x.parm")
    with open(parm, "w", encoding="utf-8") as f:
        f.write(f"FRAME_CLASS {cls}\nFRAME_TYPE {typ}\nSYSID_MYGCS 254\nARMING_CHECK 1\n")
    sim = subprocess.Popen(
        [os.path.join(ARDUPILOT, "build/sitl/bin/arducopter"), "-S", f"-I{inst}", "--model", model, "--speedup", "1",
         "--sysid", "1", "--home", "-35.3625433,149.1652370,584,0", "--defaults",
         os.path.join(ARDUPILOT, "Tools/autotest/default_params/copter.parm") + "," + parm],
        cwd=td, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    hub, page, bad = None, None, []

    def pump(s, until=None):
        end = time.monotonic() + s
        while time.monotonic() < end:
            app.processEvents()
            if until and until():
                return True
            time.sleep(0.01)
        return bool(until and until())
    try:
        time.sleep(1.5)
        Pilot(5501 + 10 * inst)
        said = []
        hub = SharedDroneHub({1: f"tcp:127.0.0.1:{5760 + 10 * inst}", 2: ""}, cc.SessionLogger(td, {}),
                             lambda s, m: said.append(m), lambda *_: None)
        hub.start()
        page = ServicePage(hub, backup_dir=td)
        page.show()
        assert pump(40, lambda: "FRAME_TYPE" in hub.service_snapshot(1)["params"] and page.btn_test_all.isEnabled()), "no link"
        pump(8)                                             # the simulated sensors settle
        hub.send_command_long(1, 511, p1=36, p2=100000)
        page.sp_motor_dur.setValue(1.5)
        page.sp_motor_pause.setValue(2.0)
        page.chk_props_off.setChecked(True)
        frame = mt.frame_from_params(hub.service_snapshot(1)["params"])
        assert frame.known and frame.motors
        got = {}

        def look():
            kind, m, _ = page._motor_now
            if kind == "running" and m is not None:
                out = hub.service_snapshot(1)["servo_outputs"][:len(frame.motors)]
                hot = [i + 1 for i, v in enumerate(out) if v > 1100]
                if len(hot) == 1:
                    got.setdefault(m.name, set()).add(hot[0])
            return not page.motor_run.alive()
        page.btn_test_all.click()
        assert page.motor_run, "not started"
        assert pump(50, look), "never finished"
        rec = mt.latest(1)
        print(frame.text, "|", rec["ended"].splitlines()[0], flush=True)
        for m in frame.motors:
            seen = got.get(m.name, set())
            if m.number not in seen or len(seen) > 2:       # 2: the output of the motor before may still be shown
                bad.append(m.name)
            print(f"  test order {m.order}: page says {m.name}, power on output {sorted(seen)}", flush=True)
        if rec["ended"] != "FINISHED":
            bad.append(rec["ended"])
        pump(1.5)
        if hub.drones[1].armed:
            bad.append("still armed")
    finally:
        if page:
            page.shutdown()
        if hub:
            hub.stop()
        os.killpg(sim.pid, signal.SIGKILL)
    print("SITL MOTOR TEST FAILED: " + "; ".join(bad) if bad else "SITL MOTOR TEST PASSED", flush=True)
    os._exit(1 if bad else 0)


if __name__ == "__main__":
    main()
