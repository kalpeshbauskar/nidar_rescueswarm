#!/usr/bin/env python3
"""Tests for Stage 2 (RTK): CRC-24Q, <=180B fragmentation, fake F9P stream,
NO BASE normal operation, 57600 baud SIYI HM30 ABORT latency proof, & screenshots.

Uses ONLY fake F9P byte streams and fake UDP drones — NEVER opens any real serial port.
"""
import os
import struct
import sys
import tempfile
import threading
import time

os.environ["QT_QPA_PLATFORM"] = "offscreen"
os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
os.environ.setdefault("MAVLINK20", "1")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, os.path.join(REPO_ROOT, "nidar_ardupilot"))

from pymavlink import mavutil
from PyQt5.QtWidgets import QApplication

import gcs.main as gcs_main
from gcs import rtk

M = mavutil.mavlink
LAT0, LON0 = -35.3625433, 149.1652370
ARTIFACT_DIR = "/home/aastha/.gemini/antigravity/brain/8523b543-b3d9-4bae-8495-f6a9753f2d76"


def pump(app, secs):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.02)


class FakeRtkDrone:
    """Fake drone receiving GPS_RTCM_DATA + ABORT/COMMAND_LONG on local UDP."""

    def __init__(self, sysid: int, udp_port: int):
        self.sysid = sysid
        self.udp_port = udp_port
        self.rtcm_msgs = []
        self.abort_ack_at = None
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
        last_tx = 0.0
        while self.running:
            now = time.monotonic()
            if now - last_tx >= 0.2:
                last_tx = now
                conn.mav.heartbeat_send(2, M.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                        M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 3, 4)
                conn.mav.gps_raw_int_send(0, 6, int(LAT0 * 1e7), int(LON0 * 1e7),
                                          584000, 18, 25, 0, 0, 18)
            msg = conn.recv_match(blocking=False)
            if msg is None:
                time.sleep(0.005)
                continue
            mt = msg.get_type()
            if mt == "GPS_RTCM_DATA":
                self.rtcm_msgs.append((msg.flags, msg.len, bytes(msg.data[:msg.len])))
            elif mt == "COMMAND_LONG":
                cmd = int(msg.command)
                if cmd == M.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                    self.abort_ack_at = time.monotonic()
                conn.mav.command_ack_send(cmd, 0)
        conn.close()


def test_rtcm_crc_and_fragmentation():
    print("[1/4] Testing RTCM3 CRC-24Q, bad-frame drop, & <=180B reassembly...", flush=True)
    # Small frame (<= 180 B) and large frame (> 180 B, e.g. 420 B -> 3 fragments)
    small = rtk.make_rtcm3_frame(1005, b"\x01\x02\x03\x04\x05\x06")
    large = rtk.make_rtcm3_frame(1074, os.urandom(420))
    corrupt = bytearray(small)
    corrupt[-1] ^= 0xFF  # break CRC-24Q

    stream_bytes = b"\x00\x55" + small + bytes(corrupt) + large + b"\xD3\x00\x05\xAA"
    valid, rem, bad = rtk.extract_rtcm3_frames(stream_bytes)
    assert valid == [small, large], f"Expected [small, large], got {len(valid)} frames"
    assert bad >= 1, f"Expected bad_crc_count >= 1, got {bad}"
    assert rem == b"\xD3\x00\x05\xAA"

    # Fragment & reassemble exact bytes
    for frame in (small, large):
        parts = rtk.fragment_rtcm_for_mavlink(frame, seq_id=7)
        assert all(ln <= 180 and len(d180) == 180 for _, ln, d180 in parts)
        rejoined = rtk.reassemble_rtcm_fragments(parts)
        assert rejoined == frame, "Reassembled RTCM bytes differ from original!"

    # Verify UBX configuration builders produce valid UBX checksums
    pkts = rtk.build_f9p_rtcm_rates_ubx() + [rtk.build_f9p_survey_in_ubx(60, 2.0), rtk.build_f9p_fixed_ubx(LAT0, LON0, 584.0)]
    assert all(p[:2] == b"\xB5\x62" and len(p) >= 8 for p in pkts)
    # CFG-TMODE3 is 40 bytes: fixedPosAcc @20, svinMinDur @24, svinAccLimit @28 (u-blox; same as PX4 ubx.h)
    sv, fx = pkts[-2][6:-2], pkts[-1][6:-2]
    assert len(sv) == len(fx) == 40, (len(sv), len(fx))
    assert struct.unpack_from("<H", sv, 2)[0] == 1 and struct.unpack_from("<III", sv, 20) == (0, 60, 20000)
    assert struct.unpack_from("<Hiii", fx, 2) == (0x0102, round(LAT0 * 1e7), round(LON0 * 1e7), 58400)
    assert struct.unpack_from("<III", fx, 20) == (500, 0, 0)
    print("  PASS: CRC-24Q, bad-frame drop, <=180B reassembly, & UBX packets", flush=True)


def test_57600_baud_abort_not_delayed(app):
    print("[2/4] Testing 57600 baud HM30 rate limit: RTCM flood never delays ABORT...", flush=True)
    tmp = tempfile.mkdtemp(prefix="nidar_rtk_57k_")
    d1 = FakeRtkDrone(1, 14900)
    d2 = FakeRtkDrone(2, 14901)
    d1.start(); d2.start()

    args = gcs_main.parse_args([
        "--simulator",
        "--drone1", "udpin:127.0.0.1:14900",
        "--drone2", "udpin:127.0.0.1:14901",
        "--video1", "0", "--video2", "0",
        "--out", tmp, "--log-dir", tmp,
    ])
    win = gcs_main.GcsMainWindow(args, auto_start_hub=True)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0:
        pump(app, 0.05)
        if win.hub.get_conn_snapshot(1)["link_ok"] and win.hub.get_conn_snapshot(2)["link_ok"]:
            break

    # Simulate Drone 1 on slow 57600 baud SIYI HM30 link
    win.hub.ports[1] = "/dev/fake_hm30_57600"
    win.hub.bauds[1] = 57600
    win.hub.conn_info[1]["baud"] = 57600

    # Flood RTCM at > 8000 B/s while triggering ABORT
    big_rtcm = rtk.make_rtcm3_frame(1074, b"\xAB" * 400)
    mgr = win.rtk_manager
    mgr.connected_requested = True
    mgr.mode = "FIXED"
    mgr.status = "READY"
    for _ in range(15):
        mgr.process_incoming_bytes(big_rtcm)

    t_abort = time.monotonic()
    win.hub.trigger_abort_rtl()
    while time.monotonic() - t_abort < 1.5 and d1.abort_ack_at is None:
        mgr.process_incoming_bytes(big_rtcm)
        pump(app, 0.02)

    assert d1.abort_ack_at is not None, "ABORT ACK not received on 57600 baud link!"
    abort_delay = d1.abort_ack_at - t_abort
    assert abort_delay < 0.35, f"ABORT delayed by RTCM: {abort_delay:.3f} s"
    assert win.hub.conn_info[1]["rtcm_dropped_budget"] > 0, "Expected 57600 baud RTCM budget cap to drop excess frames"
    bps = win.hub.get_conn_snapshot(1)["rtcm_bps"]
    assert bps <= 2600.0, f"57600 baud RTCM rate exceeded safe budget: {bps:.0f} B/s"

    win.close()
    d1.stop(); d2.stop()
    print(f"  PASS: 57600 baud ABORT ACK in {abort_delay*1000:.1f} ms (RTCM capped at {bps:.0f} B/s, excess dropped)", flush=True)


def test_fake_f9p_unplug_reconnect_and_screenshots(app):
    print("[3/4] Testing NO BASE, fake F9P stream, unplug/reconnect, CHECK, & screenshots...", flush=True)
    tmp = tempfile.mkdtemp(prefix="nidar_rtk_ui_")
    d1 = FakeRtkDrone(1, 14902)
    d2 = FakeRtkDrone(2, 14903)
    d1.start(); d2.start()

    args = gcs_main.parse_args([
        "--simulator",
        "--drone1", "udpin:127.0.0.1:14902",
        "--drone2", "udpin:127.0.0.1:14903",
        "--video1", "0", "--video2", "0",
        "--out", tmp, "--log-dir", tmp,
    ])
    win = gcs_main.GcsMainWindow(args, auto_start_hub=True)
    win.resize(1366, 768)
    win.show()

    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0:
        pump(app, 0.05)
        if win.hub.get_conn_snapshot(1)["link_ok"] and win.hub.get_conn_snapshot(2)["link_ok"]:
            break

    # 1. With NO BASE: app works normally, header shows 'RTK: NO BASE', no error
    pump(app, 0.3)
    assert win.lbl_rtk_hdr.text() == "RTK: NO BASE"
    assert win.connect_page.lbl_rtk_badge.text() == "NO BASE"

    # 2. Inject fake F9P stream (mocked serial object, never opens real port)
    rtcm_payload = rtk.make_rtcm3_frame(1005, b"\x11\x22\x33\x44") + rtk.make_rtcm3_frame(1074, b"\x55" * 240)
    bad_frame = bytearray(rtcm_payload[:10]); bad_frame[-1] ^= 0xFF
    stream_state = {"unplugged": False, "written": bytearray(), "valid": False, "reply": b"", "opened": 0}

    class _FakeF9P:
        def __init__(self):
            stream_state["opened"] += 1
        def write(self, b):
            stream_state["written"].extend(b)
            if b[2:4] == b"\x06\x71":                # like a real base: refuse a wrong length
                stream_state["reply"] += rtk.ubx_packet(5, 1 if len(b) == 48 else 0, b"\x06\x71")
        def read(self, _n):
            if stream_state["unplugged"]:
                raise OSError("Simulated USB unplug")
            time.sleep(0.1)
            out, stream_state["reply"] = stream_state["reply"], b""
            v = stream_state["valid"]
            svin = struct.pack("<B3xII3i4bIIBB2x", 0, 0, 61 if v else 20, 0, 0, 0, 0, 0, 0, 0, 14000 if v else 53000, 20, v, not v)
            return out + bytes(bad_frame) + rtk.ubx_packet(0x01, 0x3B, svin) + rtcm_payload
        def close(self):
            pass

    win.rtk_manager._stream_factory = lambda _p, _b: _FakeF9P()
    win.rtk_manager.connect("/dev/fakeF9P", 115200, "SURVEY-IN", 60, 2.0)
    pump(app, 1.0)
    rs = win.rtk_manager.snapshot()          # data arrives, but the survey is not finished
    assert rs["status"] == "SURVEYING" and rs["frames_ok"] > 0 and abs(rs["base_acc_m"] - 5.3) < 0.01, rs
    assert not rs["refused"], "the base refused our survey command"
    assert "survey" in win.connect_page.lbl_rtk_stats.text().lower()
    stream_state["valid"] = True
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0 and win.rtk_manager.snapshot()["status"] != "READY":
        pump(app, 0.05)
    pump(app, 0.35)

    rs = win.rtk_manager.snapshot()
    assert rs["status"] == "READY" and rs["bad_crc_count"] >= 1 and rs["bytes_per_sec"] > 0, rs
    assert len(d1.rtcm_msgs) >= 1 and len(d2.rtcm_msgs) >= 1
    assert "RTK: READY" in win.lbl_rtk_hdr.text()

    # Screenshot 1: CONNECT page with RTK Base READY & drones RTK FIXED
    win.tabs.setCurrentIndex(0)
    pump(app, 0.3)
    win.grab().save(os.path.join(ARTIFACT_DIR, "rtk_connect_ready.png"))

    # Screenshot 2: CHECK page showing 'RTK corrections' GREEN
    win.tabs.setCurrentIndex(2)
    pump(app, 0.3)
    win.grab().save(os.path.join(ARTIFACT_DIR, "rtk_check_ready.png"))

    # 3. Simulate F9P unplug -> CORRECTIONS LOST, drones keep flying, then auto-reconnects
    stream_state["unplugged"] = True
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0 and win.rtk_manager.snapshot()["status"] != "CORRECTIONS LOST":
        pump(app, 0.1)
    pump(app, 0.25)
    assert win.rtk_manager.snapshot()["status"] == "CORRECTIONS LOST"
    assert "CORRECTIONS LOST" in win.lbl_rtk_hdr.text()

    stream_state["unplugged"] = stream_state["valid"] = False       # plugged in again: the survey starts again
    pump(app, 2.0)
    assert win.rtk_manager.snapshot()["status"] == "SURVEYING", win.rtk_manager.snapshot()
    stream_state["valid"] = True
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0 and win.rtk_manager.snapshot()["status"] != "READY":
        pump(app, 0.1)
    assert win.rtk_manager.snapshot()["status"] == "READY"

    # 4. FIXED: empty or wrong coordinates are refused; READY only when corrections really arrive
    cp, n = win.connect_page, stream_state["opened"]
    win.rtk_manager.disconnect()
    cp.cmb_rtk_mode.setCurrentText("FIXED")
    for lat, lon, alt in (("", "", ""), ("17.3", "", "600"), ("abc", "78.1", "600"), ("0", "0", "0"), ("95", "78.1", "600")):
        cp.ed_fix_lat.setText(lat); cp.ed_fix_lon.setText(lon); cp.ed_fix_alt.setText(alt)
        cp._on_rtk_connect()
        cp.refresh_ui()
        assert stream_state["opened"] == n and not win.rtk_manager.snapshot()["connected_requested"], (lat, lon, alt)
        assert "NOT CONNECTED" in cp.lbl_rtk_stats.text(), cp.lbl_rtk_stats.text()
    silent = type("Silent", (), {"write": lambda s, b: None, "read": lambda s, k: time.sleep(0.05) or b"", "close": lambda s: None})
    win.rtk_manager._stream_factory = lambda _p, _b: silent()
    cp.ed_fix_lat.setText("17.3"); cp.ed_fix_lon.setText("78.1"); cp.ed_fix_alt.setText("600")
    cp._on_rtk_connect()
    pump(app, 0.6)
    assert win.rtk_manager.snapshot()["status"] == "NO DATA YET", win.rtk_manager.snapshot()

    win.close()
    d1.stop(); d2.stop()
    print("  PASS: NO BASE, fake F9P stream, unplug/reconnect, & screenshots", flush=True)


def main():
    app = QApplication.instance() or QApplication(sys.argv)
    test_rtcm_crc_and_fragmentation()
    test_57600_baud_abort_not_delayed(app)
    test_fake_f9p_unplug_reconnect_and_screenshots(app)
    print("\nALL STAGE 2 RTK TESTS PASSED")


if __name__ == "__main__":
    main()
