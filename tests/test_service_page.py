#!/usr/bin/env python3
"""Tests for Stage 3 SERVICE page (fake UDP drones ONLY; 1366x768 screenshots)."""
import os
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
from gcs import service_logic as sl

M = mavutil.mavlink
LAT0, LON0 = -35.3625433, 149.1652370
ARTIFACT_DIR = "/home/aastha/.gemini/antigravity/brain/8523b543-b3d9-4bae-8495-f6a9753f2d76"


def pump(app, secs):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.02)


class FakeServiceDrone:
    """Fake ArduCopter 4.4.4 drone supporting params, commands, sensors, and logs."""

    def __init__(self, sysid: int, udp_port: int):
        self.sysid = sysid
        self.udp_port = udp_port
        self.armed = False
        self.alt_m = 0.0
        self.drop_next_param_set = False
        self.drop_param_replies = False
        self.corrupt_next_param_set = False
        self.drop_next_cmd = False
        self.params = {
            "WPNAV_SPEED": 300.0,
            "WPNAV_ACCEL": 150.0,
            "BATT_CAPACITY": 22000.0,
            "BATT_VOLT_MULT": 10.1,
            "BATT_AMP_PERVLT": 17.0,
            "BATT_FS_LOW_ACT": 0.0,
            "BATT_LOW_VOLT": 21.6,
            "FS_THR_ENABLE": 1.0,
            "FS_GCS_ENABLE": 0.0,
            "FS_EKF_ACTION": 1.0,
            "RTL_ALT": 700.0 if sysid == 1 else 2000.0,
            "RTL_LOIT_TIME": 35000.0 if sysid == 1 else 5000.0,
            "FENCE_ENABLE": 1.0,
            "FENCE_TYPE": 5.0,
            "FENCE_ACTION": 1.0,
            "FENCE_ALT_MAX": 50.0,
            "RALLY_INCL_HOME": 0.0,
            "RALLY_LIMIT_KM": 0.3,
            "SYSID_THISMAV": float(sysid),
        }
        self.log_bytes = b"NIDAR_FAKE_BIN_LOG_DATA_0123456789" * 4
        self.running = False

    def start(self):
        self.running = True
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def stop(self):
        self.running = False
        if hasattr(self, "_t"):
            self._t.join(timeout=1.5)

    def _send_all_params(self, conn):
        names = sorted(self.params)
        for i, n in enumerate(names):
            conn.mav.param_value_send(n.encode(), float(self.params[n]), M.MAV_PARAM_TYPE_REAL32, len(names), i)

    def _run(self):
        conn = mavutil.mavlink_connection(
            f"udpout:127.0.0.1:{self.udp_port}",
            source_system=self.sysid, source_component=1,
        )
        last_tx = 0.0
        sent_prearm = False
        while self.running:
            now = time.monotonic()
            if now - last_tx >= 0.2:
                last_tx = now
                bm = M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (M.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
                conn.mav.heartbeat_send(2, M.MAV_AUTOPILOT_ARDUPILOTMEGA, bm, 0, 4)
                conn.mav.autopilot_version_send(
                    0, (4 << 24) | (4 << 16) | (4 << 8), 0, 0, 0,
                    b"\x00" * 8, b"\x00" * 8, b"\x00" * 8, 0, 0, 0, b"\x00" * 18
                )
                conn.mav.global_position_int_send(
                    int(now * 1000) & 0xFFFFFFFF,
                    int(LAT0 * 1e7), int(LON0 * 1e7), int((584 + self.alt_m) * 1000),
                    int(self.alt_m * 1000), 0, 0, 0, 0
                )
                conn.mav.gps_raw_int_send(0, 6, int(LAT0 * 1e7), int(LON0 * 1e7), 584000, 60, 80, 0, 0, 16)
                mask = (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 5) | (1 << 9) | (1 << 21)
                conn.mav.sys_status_send(mask, mask, mask, 200, 24600, 1250, 85, 0, 0, 0, 0, 0, 0)
                conn.mav.vibration_send(int(now * 1e6) & 0xFFFFFFFF, 4.2, 3.8, 5.1, 0, 0, 0)
                conn.mav.rangefinder_send(1.25, 1.25)
                conn.mav.rc_channels_send(int(now * 1000) & 0xFFFFFFFF, 8,
                                          1500, 1500, 1000, 1500, 1800, 1200, 1500, 1500,
                                          0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255)
                conn.mav.servo_output_raw_send(int(now * 1e6) & 0xFFFFFFFF, 0, 1000, 1000, 1000, 1000, 0, 0, 0, 0)
                if not sent_prearm:
                    sent_prearm = True
                    conn.mav.statustext_send(4, b"PreArm: Check Fence")

            msg = conn.recv_match(blocking=False)
            if msg is None:
                time.sleep(0.02)
                continue
            mt = msg.get_type()
            if mt == "PARAM_REQUEST_LIST":
                self._send_all_params(conn)
            elif mt == "PARAM_REQUEST_READ":
                pid = msg.param_id.decode("ascii", "ignore").strip("\x00 ") if isinstance(msg.param_id, bytes) else msg.param_id.strip("\x00 ")
                if pid in self.params and not self.drop_param_replies:
                    conn.mav.param_value_send(pid.encode(), float(self.params[pid]), M.MAV_PARAM_TYPE_REAL32, len(self.params), 0)
            elif mt == "PARAM_SET":
                pid = msg.param_id.decode("ascii", "ignore").strip("\x00 ") if isinstance(msg.param_id, bytes) else msg.param_id.strip("\x00 ")
                if self.drop_next_param_set or self.drop_param_replies:
                    self.drop_next_param_set = False
                    continue
                val = float(msg.param_value) + (99.0 if self.corrupt_next_param_set else 0.0)
                self.corrupt_next_param_set = False
                self.params[pid] = val
                conn.mav.param_value_send(pid.encode(), val, M.MAV_PARAM_TYPE_REAL32, len(self.params), 0)
            elif mt == "COMMAND_LONG":
                if self.drop_next_cmd:
                    self.drop_next_cmd = False
                    continue
                cmd = int(msg.command)
                if cmd == sl.MAV_CMD_COMPONENT_ARM_DISARM:
                    self.armed = (msg.param1 == 1)
                conn.mav.command_ack_send(cmd, 0)
            elif mt == "LOG_REQUEST_LIST":
                conn.mav.log_entry_send(1, 1, 1, 1798100000, len(self.log_bytes))
            elif mt == "LOG_REQUEST_DATA":
                ofs = int(msg.ofs)
                chunk = self.log_bytes[ofs:ofs + 90]
                padded = chunk + b"\x00" * (90 - len(chunk))
                conn.mav.log_data_send(1, ofs, len(chunk), list(padded))
        conn.close()


def test_service_pure_logic():
    print("[1/3] Testing Stage 3 pure logic (units, warnings, backup, profiles, PX4, locks)...", flush=True)
    assert sl.format_param_human("RTL_ALT", 800) == "8 m"
    assert sl.format_param_human("WPNAV_SPEED", 300) == "3 m/s"
    assert sl.format_param_human("RTL_LOIT_TIME", 35000) == "35 s"

    warns = sl.check_param_safety_warnings({
        "RTL_ALT": 700, "FENCE_ALT_MAX": 8, "FENCE_ENABLE": 1,
        "BATT_FS_LOW_ACT": 0, "FS_THR_ENABLE": 0,
    })
    assert len(warns) == 4, warns

    # Backup failure blocks write (empty params)
    with tempfile.TemporaryDirectory() as td:
        ok_b, msg_b, _ = sl.save_param_backup(1, {}, td)
        assert not ok_b

        ok_b, p_b, rec = sl.save_param_backup(1, {"RTL_ALT": 800.0, "WPNAV_SPEED": 300.0}, td)
        assert ok_b and os.path.isfile(p_b) and rec["drone_id"] == 1
        chgs = sl.compute_param_changes(rec["params"], {"RTL_ALT": 1500.0, "WPNAV_SPEED": 300.0}, {"RTL_ALT": "17:00:00"})
        assert len(chgs) == 1 and chgs[0]["name"] == "RTL_ALT" and chgs[0]["old_fmt"] == "8 m" and chgs[0]["new_fmt"] == "15 m"

        # Two separate profiles: NIDAR MISSION vs FIRST REAL FLIGHT (differences only)
        diffs = sl.compare_profile(sl.NIDAR_MISSION_PROFILE[1], rec["params"])
        assert any(d["name"] == "RTL_ALT" and d["target_fmt"] == "15 m" for d in diffs)

        # Reject PX4 param file
        px4_f = os.path.join(td, "px4.params")
        with open(px4_f, "w") as fh:
            fh.write("1\t1\tMPC_XY_CRUISE\t5.0\t9\n")
        ok_px, _, msg_px = sl.parse_param_file(px4_f)
        assert not ok_px and "PX4" in msg_px, msg_px

    # Protected params never copied between drones
    assert sl.is_protected_param("SYSID_THISMAV") and sl.is_protected_param("INS_ACCOFFS_X") and sl.is_protected_param("SERIAL1_BAUD")

    # Lock & DISARM rules
    s1 = {"telemetry": {"link_ok": True, "armed": True, "rel_alt_m": 5.0}}
    s2 = {"telemetry": {"link_ok": True, "armed": False, "rel_alt_m": 0.0}}
    lk = sl.compute_service_lock_state(s1, s2, False, 1)
    assert lk["page_locked"] and lk["disarm_enabled"] and (not lk["force_disarm_allowed"]) and (not lk["writes_enabled"])

    # Disconnected blocks writes & disarm
    lk_dc = sl.compute_service_lock_state({"telemetry": {"link_ok": False, "armed": False}}, s2, False, 1)
    assert (not lk_dc["connected"]) and (not lk_dc["writes_enabled"]) and (not lk_dc["disarm_enabled"])

    # ARM & Motor test guards
    assert not sl.check_arm_allowed(1, s2, s1, True)[0]   # peer armed
    assert not sl.check_arm_allowed(1, s2, s2, False)[0]  # prop tick missing
    now_m = time.monotonic()
    assert sl.check_motor_test_allowed(s2, True, now_m - 3600.0, 5.0, 1.0, now_m)[0]     # the tick has no timer
    assert not sl.check_motor_test_allowed(s2, False, None, 5.0, 1.0, now_m)[0]          # but it is needed
    assert sl.check_motor_test_allowed(s2, True, now_m, 15.0, 1.0, now_m)[0]             # default 15% allowed
    assert sl.check_motor_test_allowed(s2, True, now_m, 25.0, 3.0, now_m)[0]             # allowed with warning
    assert "above normal range" in sl.check_motor_test_warning(25.0, 3.0)
    assert sl.check_motor_test_warning(15.0, 2.0) == ""
    assert sl.check_motor_test_allowed(s2, True, now_m, 8.0, 1.5, now_m)[0]
    # No rangefinder in sensor health & no lidar in test record
    hlth = sl.decode_sensor_health((1 << 9), 0, 0)
    assert all(n.lower() != "rangefinder" for n, _ in hlth), hlth
    rec_txt = sl.format_test_record(1, {})
    assert "lidar" not in rec_txt.lower(), rec_txt
    print("  PASS: Stage 3 pure logic", flush=True)


def test_service_app_and_screenshots(app):
    print("[2/3] Testing SERVICE page with fake drones (params, backup, NO REPLY, logs)...", flush=True)
    tmp = tempfile.mkdtemp(prefix="nidar_svc_")
    d1 = FakeServiceDrone(1, 14890)
    d2 = FakeServiceDrone(2, 14891)
    d1.start(); d2.start()

    args = gcs_main.parse_args([
        "--simulator",
        "--drone1", "udpin:127.0.0.1:14890",
        "--drone2", "udpin:127.0.0.1:14891",
        "--video1", "0", "--video2", "0",
        "--out", tmp, "--log-dir", tmp,
    ])
    win = gcs_main.GcsMainWindow(args, auto_start_hub=True)
    win.service_page.backup_dir = os.path.join(tmp, "backups")
    win.service_page._session_backup = {1: None, 2: None}
    win.resize(1366, 768)
    win.show()

    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0:
        pump(app, 0.1)
        if win.hub.get_conn_snapshot(1)["link_ok"] and win.hub.get_conn_snapshot(2)["link_ok"]:
            break
    win.hub.request_all_params(1)
    win.hub.request_all_params(2)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0 and len(win.hub.service_snapshot(1)["params"]) < 15:
        pump(app, 0.1)

    # Switch to SERVICE tab
    win.tabs.setCurrentWidget(win.service_page)
    pump(app, 0.3)

    # Screenshot 1: Sensors & Health at 1366x768
    win.service_page.subtabs.setCurrentIndex(0)
    pump(app, 0.3)
    win.grab().save(os.path.join(ARTIFACT_DIR, "service_sensors_1366x768.png"))

    # Auto-backup before first write + verified PARAM_SET + mismatch + NO REPLY
    assert win.service_page._ensure_write_allowed() is True
    assert win.service_page._session_backup[1] is not None
    ok_w, rb, msg_w = win.hub.set_param_verified(1, "RTL_ALT", 1500.0)
    assert ok_w and rb == 1500.0, (ok_w, rb, msg_w)
    win.service_page._change_times[1]["RTL_ALT"] = "17:15:00"

    d1.corrupt_next_param_set = True
    ok_bad, rb_bad, msg_bad = win.hub.set_param_verified(1, "WPNAV_SPEED", 500.0)
    assert (not ok_bad) and "MISMATCH" in msg_bad, (ok_bad, rb_bad, msg_bad)

    d1.drop_param_replies = True
    ok_nr, rb_nr, msg_nr = win.hub.set_param_verified(1, "WPNAV_SPEED", 500.0, timeout=0.4)
    d1.drop_param_replies = False
    assert (not ok_nr) and msg_nr == "NO REPLY", (ok_nr, rb_nr, msg_nr)

    d1.drop_next_cmd = True
    ok_cmd, _, msg_cmd = win.hub.send_command_long_ack(1, sl.MAV_CMD_PREFLIGHT_CALIBRATION, p1=1, timeout=0.4)
    assert (not ok_cmd) and msg_cmd == "NO REPLY", (ok_cmd, msg_cmd)

    # Screenshot 2: Parameters & Backup (with safety warnings + changes + profiles) at 1366x768
    win.service_page.subtabs.setCurrentIndex(1)
    pump(app, 0.4)
    assert win.service_page.lbl_param_warn.isVisible()
    assert win.service_page.tbl_changes.rowCount() >= 1
    win.grab().save(os.path.join(ARTIFACT_DIR, "service_params_backup_1366x768.png"))

    # Screenshot 3: Arm & Tests at 1366x768
    win.service_page.subtabs.setCurrentIndex(3)
    pump(app, 0.3)
    win.grab().save(os.path.join(ARTIFACT_DIR, "service_tests_1366x768.png"))

    # Logs list & download (no delete button)
    ok_l, entries, _ = win.hub.request_log_list(1)
    assert ok_l and len(entries) == 1
    dl_path = os.path.join(tmp, "dl1.bin")
    ok_dl, msg_dl = win.hub.download_log_file(1, 1, entries[0]["size"], dl_path)
    assert ok_dl and open(dl_path, "rb").read() == d1.log_bytes, msg_dl

    # Screenshot 4: Failsafe View at 1366x768
    win.service_page.subtabs.setCurrentIndex(5)
    pump(app, 0.3)
    win.grab().save(os.path.join(ARTIFACT_DIR, "service_failsafe_1366x768.png"))

    win.close()
    d1.stop(); d2.stop()
    print("  PASS: SERVICE page app tests + 4x 1366x768 screenshots", flush=True)


def main():
    app = QApplication.instance() or QApplication(sys.argv)
    test_service_pure_logic()
    test_service_app_and_screenshots(app)
    print("\nALL STAGE 3 SERVICE TESTS PASSED")


if __name__ == "__main__":
    main()
