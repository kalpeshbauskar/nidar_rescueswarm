#!/usr/bin/env python3
"""Tests for service-rtk Stage 1 (CONNECT page + Launch Position from Drone GPS).

Uses ONLY fake UDP drones and mocked serial port probes — NEVER opens any real serial port.
"""
import os
import sys
import tempfile
import threading
import time
from types import SimpleNamespace

os.environ["QT_QPA_PLATFORM"] = "offscreen"
os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
os.environ.setdefault("MAVLINK20", "1")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "nidar_ardupilot"))

from pymavlink import mavutil
from PyQt5.QtWidgets import QApplication

import gcs.main as gcs_main
from gcs import logic

M = mavutil.mavlink
LAT0, LON0 = -35.3625433, 149.1652370
ARTIFACT_DIR = "/home/aastha/.gemini/antigravity/brain/8523b543-b3d9-4bae-8495-f6a9753f2d76"


def pump(app, secs):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.02)


class FakeTelemetryDrone:
    """Minimal fake ArduCopter 4.4.4 + comp 191 drone on local UDP."""

    def __init__(self, sysid: int, udp_port: int, lat=LAT0, lon=LON0,
                 autopilot=M.MAV_AUTOPILOT_ARDUPILOTMEGA, rtl_alt_cm=1500.0):
        self.sysid = sysid
        self.udp_port = udp_port
        self.lat = lat
        self.lon = lon
        self.autopilot = autopilot
        self.rtl_alt_cm = rtl_alt_cm
        self.fix_type = 6
        self.sats = 16
        self.armed = False
        self.speed = 0.0
        self.link_up = True
        self.running = False

    def start(self):
        self.running = True
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def stop(self):
        self.running = False
        if hasattr(self, "_t"):
            self._t.join(timeout=1.5)

    def _run(self):
        conn = mavutil.mavlink_connection(
            f"udpout:127.0.0.1:{self.udp_port}",
            source_system=self.sysid, source_component=1,
        )
        comp = mavutil.mavlink_connection(
            f"udpout:127.0.0.1:{self.udp_port}",
            source_system=self.sysid, source_component=191,
        )
        # Ensure sockets use same port
        comp.mav.srcSystem = self.sysid
        last_tx = 0.0
        while self.running:
            now = time.monotonic()
            if self.link_up and now - last_tx >= 0.2:
                last_tx = now
                bm = M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (M.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
                conn.mav.heartbeat_send(2, self.autopilot, bm, 0, 4)
                conn.mav.autopilot_version_send(
                    0, (4 << 24) | (4 << 16) | (4 << 8), 0, 0, 0,
                    b"\x00" * 8, b"\x00" * 8, b"\x00" * 8, 0, 0, 0, b"\x00" * 18
                )
                vx = int(self.speed * 100)
                conn.mav.global_position_int_send(
                    int(now * 1000) & 0xFFFFFFFF,
                    int(self.lat * 1e7), int(self.lon * 1e7), 584000, 0, vx, 0, 0, 0
                )
                conn.mav.gps_raw_int_send(0, self.fix_type, int(self.lat * 1e7), int(self.lon * 1e7),
                                          584000, 60, 80, 0, 0, self.sats)
                conn.mav.param_value_send(b"RTL_ALT", float(self.rtl_alt_cm), M.MAV_PARAM_TYPE_REAL32, 1, 0)
                comp.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, 4)
            time.sleep(0.05)
        conn.close()
        comp.close()


def test_pure_logic_and_find_drones():
    print("[1/5] Testing pure logic (baud, classify, ports.json, FIND DRONES, GPS rules)...", flush=True)
    assert logic.DEFAULT_BAUD == 115200
    assert logic.classify_connection("/dev/ttyUSB0") == "USB"
    assert logic.classify_connection("/dev/ttyACM0") == "USB"
    assert logic.classify_connection("/dev/ttyUSB0", "SIYI HM30 radio") == "radio"
    assert logic.classify_connection("udpin:127.0.0.1:14600") == "simulator"
    assert logic.is_usb_connection("/dev/ttyACM0") is True

    with tempfile.TemporaryDirectory() as td:
        pfile = os.path.join(td, "ports.json")
        assert logic.save_ports({1: {"port": "/dev/ttyUSB0", "baud": 115200},
                                 2: {"port": "/dev/ttyUSB1", "baud": 57600}}, pfile)
        loaded = logic.load_saved_ports(pfile)
        assert loaded["1"]["port"] == "/dev/ttyUSB0" and loaded["1"]["baud"] == 115200
        assert loaded["2"]["baud"] == 57600

    # Mocked FIND DRONES probe (never opens real serial port!)
    def fake_factory(port, baud):
        class _FakeConn:
            def recv_match(self, **_kw):
                if port == "/dev/fakeUSB0" and baud == 115200:
                    return SimpleNamespace(
                        get_type=lambda: "HEARTBEAT", get_srcComponent=lambda: 1,
                        get_srcSystem=lambda: 1, autopilot=M.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    )
                if port == "/dev/fakeUSB1" and baud == 57600:
                    return SimpleNamespace(
                        get_type=lambda: "HEARTBEAT", get_srcComponent=lambda: 1,
                        get_srcSystem=lambda: 2, autopilot=M.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    )
                return None
            def close(self):
                pass
        return _FakeConn()

    found = logic.probe_serial_ports(
        port_list=[{"device": "/dev/fakeUSB0", "description": "SIYI HM30"},
                   {"device": "/dev/fakeUSB1", "description": "Radio"}],
        baud_list=(115200, 57600), timeout_s=0.05, conn_factory=fake_factory,
    )
    assert len(found) == 2 and found[0]["sysid"] == 1 and found[1]["sysid"] == 2 and found[1]["baud"] == 57600

    # GPS sample validation rejections
    base = {"link_age_s": 0.2, "gps_fix_num": 6, "satellites": 14, "armed": False,
            "speed_h": 0.0, "lat": LAT0, "lon": LON0}
    assert logic.evaluate_gps_sample(base)[0] is True
    assert logic.evaluate_gps_sample({**base, "gps_fix_num": 1})[0] is False
    assert logic.evaluate_gps_sample({**base, "link_age_s": 3.5})[0] is False
    assert logic.evaluate_gps_sample({**base, "speed_h": 1.2})[0] is False
    assert logic.evaluate_gps_sample({**base, "armed": True})[0] is False
    assert logic.evaluate_gps_sample({**base, "satellites": 5})[0] is False
    assert logic.evaluate_gps_sample({**base, "lat": 0.0, "lon": 0.0})[0] is False
    print("  PASS: pure logic + FIND DRONES + GPS validation", flush=True)


def test_swapped_single_disconnect_and_screenshots(app):
    print("[2/5] Testing swapped ports, single drone, disconnect/reconnect, & screenshots...", flush=True)
    tmp = tempfile.mkdtemp(prefix="nidar_rtk1_")
    # Start D1 on 14880 and D2 on 14881, but pass SWAPPED ports to GCS!
    d1 = FakeTelemetryDrone(1, 14880, lat=LAT0, lon=LON0, rtl_alt_cm=1500.0)
    d2 = FakeTelemetryDrone(2, 14881, lat=LAT0 + 0.00003, lon=LON0 + 0.00004, rtl_alt_cm=2000.0)
    d1.start(); d2.start()

    args = gcs_main.parse_args([
        "--simulator",
        "--drone1", "udpin:127.0.0.1:14881",   # SWAPPED: D2 is here!
        "--drone2", "udpin:127.0.0.1:14880",   # SWAPPED: D1 is here!
        "--video1", "0", "--video2", "0",
        "--out", tmp, "--log-dir", tmp,
    ])
    win = gcs_main.GcsMainWindow(args, auto_start_hub=True)
    win.show()

    # Wait for automatic swapped-cable detection & routing
    t0 = time.monotonic()
    while time.monotonic() - t0 < 6.0:
        pump(app, 0.1)
        if (win.hub.ports[1].endswith("14880") and win.hub.ports[2].endswith("14881")
                and win.hub.get_conn_snapshot(1)["link_ok"]
                and win.hub.get_conn_snapshot(2)["link_ok"]):
            break

    assert win.hub.ports[1].endswith("14880"), f"Expected D1 routed to 14880, got {win.hub.ports[1]}"
    assert win.hub.ports[2].endswith("14881"), f"Expected D2 routed to 14881, got {win.hub.ports[2]}"
    s1 = win.hub.get_conn_snapshot(1)
    assert s1["firmware_version"] == "ArduCopter 4.4.4", s1
    assert s1["comp191_present"] is True, s1

    # Screenshot 1: CONNECT page
    win.tabs.setCurrentIndex(0)
    pump(app, 0.3)
    win.grab().save(os.path.join(ARTIFACT_DIR, "service_rtk_connect.png"))

    # Single-drone mode: disconnect D2, D1 keeps working, D2 shows NOT CONNECTED without error
    win.hub.disconnect_drone(2)
    pump(app, 0.4)
    assert win.hub.get_conn_snapshot(1)["link_ok"] is True
    assert win.hub.get_conn_snapshot(2)["connected_requested"] is False
    assert win.connect_page.cards[2].lbl_badge.text() == "NOT CONNECTED"

    # Reconnect D2 cleanly
    win.hub.connect_drone(2, "udpin:127.0.0.1:14881", 115200)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0 and not win.hub.get_conn_snapshot(2)["link_ok"]:
        pump(app, 0.1)
    assert win.hub.get_conn_snapshot(2)["link_ok"] is True
    print("  PASS: swapped ports, firmware/comp191, single-drone mode, reconnect", flush=True)

    print("[3/5] Testing USE DRONE GPS, live map, and >2 m drift detection...", flush=True)
    fp = os.path.join(tmp, "field.txt")
    with open(fp, "w") as fh:
        fh.write(f"{LAT0 - 0.0008},{LON0 - 0.0008}\n{LAT0 - 0.0008},{LON0 + 0.0008}\n"
                 f"{LAT0 + 0.0008},{LON0 + 0.0008}\n{LAT0 + 0.0008},{LON0 - 0.0008}\n")
    assert win.plan_page.load_area(fp)
    win.tabs.setCurrentIndex(1)
    win.plan_page.start_use_drone_gps(sample_s=0.4)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0 and (win.plan_page.home1 is None or win.plan_page.home2 is None):
        pump(app, 0.1)
    assert win.plan_page.home1 is not None and win.plan_page.home2 is not None, (
        win.plan_page.lbl_gps_status.text(),
        win.hub.drones[1].snapshot(),
        win.hub.drones[2].snapshot(),
    )
    assert abs(win.plan_page.home2[0] - (LAT0 + 0.00003)) < 1e-5
    assert win.plan_page.make_routes(save_files=True)
    pump(app, 0.3)
    win.grab().save(os.path.join(ARTIFACT_DIR, "service_rtk_plan_gps.png"))

    # Move D1 > 2 m -> LAUNCH POSITION CHANGED on PLAN and CHECK turns RED!
    d1.lat = LAT0 + 0.00005  # ~5.5 m north
    pump(app, 0.8)
    assert win.plan_page.lbl_drift.isVisible() and "LAUNCH POSITION CHANGED" in win.plan_page.lbl_drift.text()
    assert win.hub.check_states[1].launch_moved_changed is True
    ev1 = dict((k, (st, det)) for k, _, st, det in logic.evaluate_drone_checks(
        win.hub.check_states[1].snapshot(), win.hub.check_states[2].snapshot(), 25.0, 5.0
    ))
    assert ev1["plan_ok"][0] == "RED" and "LAUNCH POSITION CHANGED" in ev1["plan_ok"][1]

    # Moving drone or NO FIX keeps old value and says NO GPS FIX - go outside
    old_h1 = win.plan_page.home1
    d1.fix_type = 1
    d2.speed = 2.0
    pump(app, 0.4)
    win.plan_page.start_use_drone_gps(sample_s=0.4)
    pump(app, 0.7)
    assert win.plan_page.home1 == old_h1
    assert "NO GPS FIX - go outside" in win.plan_page.lbl_gps_status.text()

    win.close()
    d1.stop(); d2.stop()
    print("  PASS: USE DRONE GPS + drift check + NO FIX guard", flush=True)


def test_duplicate_sysid_and_real_drone_guards(app):
    print("[4/5] Testing duplicate sysid block & real-drone upload/ABORT guards...", flush=True)
    tmp = tempfile.mkdtemp(prefix="nidar_rtk2_")
    # Duplicate sysid=1 on two ports!
    d1a = FakeTelemetryDrone(1, 14882, rtl_alt_cm=1500.0)
    d1b = FakeTelemetryDrone(1, 14883, rtl_alt_cm=1500.0)
    d1a.start(); d1b.start()

    args = gcs_main.parse_args([
        "--simulator",
        "--drone1", "udpin:127.0.0.1:14882",
        "--drone2", "udpin:127.0.0.1:14883",
        "--video1", "0", "--video2", "0",
        "--out", tmp, "--log-dir", tmp,
    ])
    win = gcs_main.GcsMainWindow(args, auto_start_hub=True)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0 and not win.hub.has_identity_error()[0]:
        pump(app, 0.1)
    has_err, msg = win.hub.has_identity_error()
    assert has_err and "DUPLICATE sysid 1" in msg, (has_err, msg)

    # Real-drone guard: upload to non-127.0.0.1 port is BLOCKED in Stage 1
    win.hub.ports[1] = "udp:192.168.1.50:14550"
    win.hub.conn_info[1]["connected_requested"] = True
    win.hub.conn_info[1]["medium"] = "network"
    win.hub.conn_info[1]["identity_error"] = None
    win.hub.conn_info[2]["identity_error"] = None
    with win.hub.check_states[1].lock:
        win.hub.check_states[1].params["RTL_ALT"] = 1500.0
    abort_txt = win._build_abort_confirm_text()
    assert "RTL" in abort_txt and "15.0 m (1500 cm)" in abort_txt, abort_txt

    ok_up, up_msg = win.hub.upload_plan(1, {"mission": {"items": []}, "geoFence": {"polygons": []}})
    assert not ok_up and "real drone is disabled in Stage 1" in up_msg, (ok_up, up_msg)
    assert win.fly_page.btn_start.isEnabled() is False

    win.close()
    d1a.stop(); d1b.stop()
    print("  PASS: duplicate sysid block + real-drone upload block + ABORT RTL_ALT confirmation", flush=True)


def main():
    app = QApplication.instance() or QApplication(sys.argv)
    test_pure_logic_and_find_drones()
    test_swapped_single_disconnect_and_screenshots(app)
    test_duplicate_sysid_and_real_drone_guards(app)
    print("\nALL SERVICE-RTK STAGE 1 TESTS PASSED")


if __name__ == "__main__":
    main()
