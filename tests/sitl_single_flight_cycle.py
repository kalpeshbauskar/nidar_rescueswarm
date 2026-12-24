#!/usr/bin/env python3
"""Real ArduCopter 4.4.4 SITL cycle for SINGLE DRONE FLIGHT (-I 4, tcp:127.0.0.1:5800).
Enforces a strict total time limit and kills ONLY its own simulator process group on exit/failure.
Do NOT run while ports 5760-5773 or instance -I 4 are in use by another flight."""
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

os.environ["MAVLINK20"] = "1"
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from PyQt5.QtWidgets import QApplication
from pymavlink import mavutil

import control_centre as cc
from gcs.drone_hub import SharedDroneHub
from gcs import single_flight_logic as sfl
from gcs.single_flight_page import SingleFlightPage

MAX_TOTAL_S = 180.0


def _kill_proc_group(proc):
    if proc is None:
        return
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGTERM)
        proc.wait(timeout=5)
    except Exception:
        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGKILL)
        except Exception:
            pass


def main():
    t_suite_start = time.monotonic()
    signal.signal(signal.SIGALRM, lambda _s, _f: (_ for _ in ()).throw(TimeoutError("Hard SIGALRM 180s")))
    signal.alarm(int(MAX_TOTAL_S))

    def check_deadline(step_name: str):
        if (time.monotonic() - t_suite_start) > MAX_TOTAL_S:
            raise TimeoutError(f"SITL test exceeded {MAX_TOTAL_S:.0f}s total time limit at: {step_name}")

    app = QApplication.instance() or QApplication(sys.argv)
    td = tempfile.mkdtemp(prefix="sitl_sf4_")
    parm = os.path.join(td, "sf.parm")
    with open(parm, "w", encoding="utf-8") as fh:
        fh.write(
            "SYSID_MYGCS 254\n"
            "FS_GCS_ENABLE 1\n"
            "FS_OPTIONS 18\n"
            "RTL_ALT 1500\n"
            "BATT_CAPACITY 22000\n"
            "ARMING_CHECK 0\n"
        )

    sim = subprocess.Popen(
        [
            "python3", "../Tools/autotest/sim_vehicle.py", "-v", "ArduCopter", "-N", "-w",
            "-I", "4", "--sysid", "1", "--use-dir", td, "--add-param-file", parm,
            "--custom-location=-35.3625433,149.1652370,584,0", "--no-mavproxy",
        ],
        cwd="/home/aastha/ardupilot/ArduCopter",
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        env={k: v for k, v in os.environ.items() if k != "DISPLAY"},
        preexec_fn=os.setsid,
    )
    hub = None
    page = None
    try:
        for _ in range(60):
            check_deadline("wait_sitl_tcp")
            try:
                c = mavutil.mavlink_connection("tcp:127.0.0.1:5800", source_system=254, source_component=191)
                hb = c.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
                c.close()
                if hb and hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                    break
            except Exception:
                time.sleep(0.5)

        logger = cc.SessionLogger(td, {})
        hub = SharedDroneHub(
            {1: "tcp:127.0.0.1:5800", 2: ""},
            logger=logger,
            event_cb=lambda s, m: print(f"  [{s}] {m}", flush=True),
            on_first_takeoff=lambda _t, _d: None,
        )
        hub.start()
        page = SingleFlightPage(hub)
        page.show()

        while not hub.get_conn_snapshot(1).get("link_ok"):
            check_deadline("hub_connect")
            app.processEvents()
            time.sleep(0.05)

        while True:
            check_deadline("wait_ekf3_gps")
            app.processEvents()
            texts = [t.lower() for _, t in (hub.service_snapshot(1).get("statustexts_mono") or ())]
            if any("is using gps" in t for t in texts):
                break
            time.sleep(0.25)
        time.sleep(1.0)
        app.processEvents()

        # Measure real SITL bytes/s & compare live screen values with SITL telemetry
        time.sleep(2.5)
        page.refresh_ui()
        app.processEvents()
        cs_sitl = hub.get_conn_snapshot(1)
        ss_sitl = hub.service_snapshot(1)
        tel_sitl = ss_sitl["telemetry"]
        rx_bps = float(cs_sitl.get("rx_bps") or 0.0)
        print(f"SITL LINK LOAD: {rx_bps:.0f} B/s (57600 baud cap ~5760 B/s, safe ~4000 B/s)", flush=True)
        assert 50.0 < rx_bps < 4000.0, f"Unexpected SITL rx_bps={rx_bps}"
        assert page.live_panel.lbl_mode.text() == tel_sitl["mode"]
        print(f"SITL SCREEN VS DRONE LOG: mode={tel_sitl['mode']} alt={tel_sitl['rel_alt_m']:.2f}m batt={tel_sitl['battery_v']}V sats={tel_sitl['satellites']}", flush=True)

        # 1. ARM -> TAKE OFF 5m -> HOLD (GUIDED) -> LAND
        page._takeoff_cancel[1].clear()
        page._run_takeoff_seq(1, 5.0)
        app.processEvents()
        tel = hub.drones[1].snapshot()
        assert tel["armed"] and tel["rel_alt_m"] >= 3.8 and tel["mode"] == "GUIDED", tel
        page._on_hold_clicked()
        time.sleep(1.5)
        app.processEvents()
        assert hub.drones[1].snapshot()["mode"] == "GUIDED"
        page._on_land_clicked()
        while hub.drones[1].snapshot().get("armed"):
            check_deadline("cycle1_land")
            app.processEvents()
            time.sleep(0.2)
        print("PASS CYCLE 1: arm -> takeoff 5m -> hold (GUIDED) -> land", flush=True)

        # 2. Link loss while climbing
        page._takeoff_cancel[1].clear()
        threading.Thread(target=page._run_takeoff_seq, args=(1, 5.0), daemon=True).start()
        time.sleep(3.5)
        hub.connect_drone(1, "tcp:127.0.0.1:5999")
        time.sleep(2.6)
        page.refresh_ui()
        app.processEvents()
        assert page.lbl_link_alarm.isVisible()
        hub.connect_drone(1, "tcp:127.0.0.1:5800")
        while not hub.get_conn_snapshot(1).get("link_ok"):
            check_deadline("cycle2_reconnect")
            app.processEvents()
            time.sleep(0.1)
        page._on_land_clicked()
        while hub.drones[1].snapshot().get("armed"):
            check_deadline("cycle2_land")
            app.processEvents()
            time.sleep(0.2)
        print("PASS CYCLE 2: link loss while climbing", flush=True)

        # 3. Link loss while holding
        page._takeoff_cancel[1].clear()
        page._run_takeoff_seq(1, 5.0)
        app.processEvents()
        page._on_hold_clicked()
        time.sleep(1.0)
        hub.connect_drone(1, "tcp:127.0.0.1:5999")
        time.sleep(2.6)
        page.refresh_ui()
        app.processEvents()
        assert page.lbl_link_alarm.isVisible()
        hub.connect_drone(1, "tcp:127.0.0.1:5800")
        while not hub.get_conn_snapshot(1).get("link_ok"):
            check_deadline("cycle3_reconnect")
            app.processEvents()
            time.sleep(0.1)
        page._on_land_clicked()
        while hub.drones[1].snapshot().get("armed"):
            check_deadline("cycle3_land")
            app.processEvents()
            time.sleep(0.2)
        print("PASS CYCLE 3: link loss while holding", flush=True)

        # 4. Pilot mode change takeover
        page._takeoff_cancel[1].clear()
        page._run_takeoff_seq(1, 5.0)
        app.processEvents()
        assert hub.drones[1].snapshot().get("armed")
        page._gcs_commanded[1] = True
        page._gcs_expected_mode[1] = "GUIDED"
        hub.send_command_long_ack(1, 176, p1=1, p2=5.0, timeout=2.0)  # LOITER
        t_mode = time.monotonic()
        while time.monotonic() - t_mode < 3.0 and hub.drones[1].snapshot().get("mode") != "LOITER":
            check_deadline("cycle4_mode")
            app.processEvents()
            time.sleep(0.1)
        page.refresh_ui()
        app.processEvents()
        ctrl = page._control_state_for(1)
        assert ctrl == "PILOT HAS CONTROL", ctrl
        hub.send_command_long_ack(1, 176, p1=1, p2=9.0, timeout=2.0)
        while hub.drones[1].snapshot().get("armed"):
            check_deadline("cycle4_land")
            app.processEvents()
            time.sleep(0.2)
        print("PASS CYCLE 4: pilot mode takeover -> PILOT HAS CONTROL", flush=True)

        # 5. Small Autonomous Mission: USE DRONE GPS -> 2 WPs -> UPLOAD & VERIFY -> START (GUIDED -> 10s hold -> AUTO)
        #    + link loss in AUTO (FS_OPTIONS=18 keeps AUTO) + pilot takeover
        page._on_sm_use_gps()
        home = page._sm_home[1]
        assert home is not None
        page._sm_wps[1] = [
            (home[0] + 15.0 / 111320.0, home[1]),
            (home[0] + 15.0 / 111320.0, home[1] + 15.0 / (111320.0 * 0.815)),
        ]
        items = sfl.build_small_mission_items(home[0], home[1], page._sm_wps[1], 6.0, 3.0)
        u_ok, u_msg = hub.upload_small_mission(1, items)
        assert u_ok, u_msg
        page._sm_verified[1] = True
        print(f"PASS CYCLE 5 UPLOAD & VERIFY: {u_msg}", flush=True)

        page._sm_cancel[1].clear()
        page._run_small_mission_seq(1, 6.0)
        app.processEvents()
        tel = hub.drones[1].snapshot()
        assert tel["armed"] and tel["mode"] == "AUTO", tel
        print(f"PASS CYCLE 5 START -> AUTO (alt={tel['rel_alt_m']:.1f}m)", flush=True)

        # Link loss in AUTO -> FS_OPTIONS=18 continues AUTO
        hub.connect_drone(1, "tcp:127.0.0.1:5999")
        time.sleep(6.0)
        hub.connect_drone(1, "tcp:127.0.0.1:5800")
        while not hub.get_conn_snapshot(1).get("link_ok"):
            check_deadline("cycle5_reconnect")
            app.processEvents()
            time.sleep(0.1)
        assert hub.drones[1].snapshot()["mode"] == "AUTO"
        print("PASS CYCLE 5 LINK LOSS IN AUTO: FS_OPTIONS=18 continued AUTO", flush=True)

        # Pilot takeover in AUTO -> PILOT HAS CONTROL
        hub.send_command_long_ack(1, 176, p1=1, p2=5.0, timeout=2.0)  # LOITER
        t_m2 = time.monotonic()
        while time.monotonic() - t_m2 < 3.0 and hub.drones[1].snapshot().get("mode") != "LOITER":
            check_deadline("cycle5_pilot")
            app.processEvents()
            time.sleep(0.1)
        assert page._control_state_for(1) == "PILOT HAS CONTROL"
        hub.send_command_long_ack(1, 176, p1=1, p2=9.0, timeout=2.0)  # LAND
        while hub.drones[1].snapshot().get("armed"):
            check_deadline("cycle5_land")
            app.processEvents()
            time.sleep(0.2)
        print("PASS CYCLE 5 PILOT TAKEOVER IN SMALL MISSION", flush=True)
        print("ALL REAL SITL SINGLE FLIGHT CYCLES PASSED", flush=True)
    finally:
        if page is not None:
            page.timer.stop()
        if hub is not None:
            hub.stop()
        _kill_proc_group(sim)
        shutil.rmtree(td, ignore_errors=True)


if __name__ == "__main__":
    main()
