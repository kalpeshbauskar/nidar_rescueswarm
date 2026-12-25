#!/usr/bin/env python3
"""Does the GCS name the GPS that ArduCopter 4.4.4 really uses? The proof is field U (used) of the GPS messages in
the drone's own .BIN log. Two simulators side by side (instances 11 and 12), about 60 s."""
import glob
import os
import signal
import subprocess
import sys
import tempfile
import time

os.environ["MAVLINK20"] = "1"
os.environ["HOME"] = tempfile.mkdtemp(prefix="sitl_gps_")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, "tests")]
ARDUPILOT = os.path.expanduser(os.environ.get("ARDUPILOT_DIR", "/home/aastha/ardupilot"))
import fake_copter  # noqa: F401  (its guard refuses every real port)
from pymavlink import DFReader

import control_centre as cc
from gcs.drone_hub import SharedDroneHub

# seconds, satellites of GPS1, satellites of GPS2
STEPS = ((8, 10, 10), (9, 10, 15), (3, 16, 15), (24, 16, 15), (8, 9, 15))


def drive(mode: int):
    inst = 11 + (mode == 0)
    td = tempfile.mkdtemp(prefix="sitl_gps_")
    parm = os.path.join(td, "x.parm")
    with open(parm, "w", encoding="utf-8") as f:
        f.write(f"SYSID_MYGCS 254\nGPS_TYPE2 1\nSIM_GPS2_DISABLE 0\nGPS_AUTO_SWITCH {mode}\nGPS_PRIMARY {int(mode == 0)}\n"
                "LOG_DISARMED 1\nSIM_GPS_NUMSATS 10\nSIM_GPS2_NUMSATS 10\n")
    sim = subprocess.Popen(
        [os.path.join(ARDUPILOT, "build/sitl/bin/arducopter"), "-S", f"-I{inst}", "--model", "+", "--speedup", "1",
         "--sysid", "1", "--home", "-35.3625433,149.1652370,584,0", "--defaults",
         os.path.join(ARDUPILOT, "Tools/autotest/default_params/copter.parm") + "," + parm],
        cwd=td, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    seen, hub = [], None
    try:
        time.sleep(1.5)
        hub = SharedDroneHub({1: f"tcp:127.0.0.1:{5760 + 10 * inst}", 2: ""}, cc.SessionLogger(td, {}),
                             lambda *_: None, lambda *_: None)
        hub.start()
        end = time.monotonic() + 40
        snap = lambda: hub.service_snapshot(1)
        while time.monotonic() < end and not ("GPS_AUTO_SWITCH" in snap()["params"] and len(snap()["gps_units"]) == 2
                                              and all((u[0] or 0) >= 3 for u in snap()["gps_units"].values())):
            time.sleep(0.2)
        assert snap()["params"]["GPS_AUTO_SWITCH"] == mode
        for secs, a, b in STEPS:
            hub.set_param_verified(1, "SIM_GPS_NUMSATS", a)
            hub.set_param_verified(1, "SIM_GPS2_NUMSATS", b)
            for _ in range(secs * 2):
                time.sleep(0.5)
                seen.append((time.monotonic(), snap()["gps_used"]["used"]))
        t_end = time.monotonic()
    finally:
        if hub:
            hub.stop()
        os.killpg(sim.pid, signal.SIGKILL)
    log = DFReader.DFReader_binary(sorted(glob.glob(td + "/logs/*.BIN"))[-1])
    truth = []
    while True:
        m = log.recv_match(type="GPS")
        if m is None:
            break
        if m.U:
            truth.append((m.TimeUS / 1e6, f"GPS{m.I + 1}"))
    last = truth[-1][0]                                 # the end of the log is the end of the drive
    bad = 0
    for t, used in seen:
        near = {u for tt, u in truth if abs((last - tt) - (t_end - t)) < 3.0}      # radio and 1 Hz data: 3 s
        bad += used not in near
    turns = [truth[0][1]] + [b[1] for a, b in zip(truth, truth[1:]) if a[1] != b[1]]
    print(f"GPS_AUTO_SWITCH {mode}: ArduCopter used {turns}; the GCS was right in {len(seen) - bad} of {len(seen)} looks", flush=True)
    return 1 if bad or not seen else 0


if __name__ == "__main__":
    if len(sys.argv) > 1:
        os._exit(drive(int(sys.argv[1])))
    ps = [subprocess.Popen([sys.executable, os.path.abspath(__file__), x]) for x in ("1", "0")]
    rc = [p.wait() for p in ps]
    print("SITL GPS CHOICE " + ("FAILED" if any(rc) else "PASSED"), flush=True)
    sys.exit(any(rc))
