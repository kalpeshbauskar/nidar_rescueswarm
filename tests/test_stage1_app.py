#!/usr/bin/env python3
"""Stage 1 Round 2 end-to-end app tests (VIDEO ENABLED on 5610/5611, free ports 14860-14871):
  - Decision 1: D1 ALWAYS lands first (even when D2 has lower battery 62% < 75%)
  - Decision 2: ABORT when D2 <= 15 m & <= 10 m from pad sends LAND (21) to D2 and RTL (20) to D1;
                if LAND refused -> falls back to RTL (20)!
  - Decision 3: RTL_ALT 1500/2000 + Highest obstacle (m) check (RED when blank or >10 m)
  - Decision 4: D2 rally point at 20 m alt, >= 20 m sideways from D1's way home
  - Hold-time fake drones (D1 first, D2 blocked while D1 flying/RTL, link lost before/after PAD_CLEAR)
  - Ctrl+C clean close + 5x open/close with video enabled + single-instance lock
"""
import os
import signal
import subprocess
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
from gcs import logic
import nidar_core as nc

M = mavutil.mavlink
LAT0, LON0 = -35.3625433, 149.1652370
HOLD_REAL_S = 1.6


def pump(app, s):
    end = time.monotonic() + s
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.02)


class Round2Drone:
    def __init__(self, sysid, port, batt=90, loit_ms=5000, rtl_alt_cm=1500):
        self.sysid = sysid
        self.port = port
        self.batt = batt
        self.mode = 0
        self.armed = False
        self.rel_alt = 0.0
        self.lat = LAT0
        self.lon = LON0 + (0.0 if sysid == 1 else 0.000033)
        self.home_lat = self.lat
        self.home_lon = self.lon
        self.seq = 0
        self.session_code = "2b"
        self.flight_num = 0
        self.running = False
        self.link_up = True
        self.refuse_land = False
        self.pad_clear_rx = []
        self.pad_wait_rx = []
        self.disarm_rx = 0
        self.land_rx = 0
        self.rtl_rx = 0
        self.rally = []
        self.mission = []
        self.fence = []
        self.upload_state = None
        self.state_word = "READY"
        self.hold_deadline = None
        self.land_outcome = None
        self.params = {
            "FENCE_ENABLE": 1.0, "FENCE_TYPE": 7.0, "FENCE_ACTION": 1.0,
            "FENCE_ALT_MAX": 50.0, "FENCE_RADIUS": 300.0,
            "WPNAV_SPEED": 500.0, "RTL_ALT": float(rtl_alt_cm),
            "RTL_LOIT_TIME": float(loit_ms),
            "RALLY_INCL_HOME": 0.0 if sysid == 2 else 1.0,
            "RALLY_LIMIT_KM": 0.3,
            "FS_THR_ENABLE": 1.0, "BATT_FS_LOW_ACT": 2.0, "FS_GCS_ENABLE": 1.0,
            "GPS_HDOP_GOOD": 140.0, "FS_EKF_THRESH": 0.8, "BATT_LOW_VOLT": 21.0,
            "ARMING_CHECK": 1.0, "SYSID_MYGCS": 254.0,
            "SIM_SPEEDUP": 1.0, "SIM_BATT_VOLTAGE": 25.2,    # proof that this is a simulator
        }
        self._conn = self._comp = None

    def start(self):
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def stop(self):
        self.running = False
        for c in (self._conn, self._comp):
            if c:
                try: c.close()
                except Exception: pass

    def enter_pad_wait(self, hold_s=HOLD_REAL_S):
        self.mode = 3; self.armed = True
        self.rel_alt = 25.0 if self.sysid == 1 else 30.0
        self.state_word = "PAD_WAIT"; self.land_outcome = None
        self.hold_deadline = time.monotonic() + hold_s
        if self.link_up:
            self.send_st("NIDAR pad wait 120s")

    def send_st(self, txt):
        if self._comp and self.link_up:
            self._comp.mav.statustext_send(6, txt[:50].encode())

    def _run(self):
        conn = mavutil.mavlink_connection(f"udpout:127.0.0.1:{self.port}", source_system=self.sysid, source_component=1)
        comp = mavutil.mavlink_connection(f"udpout:127.0.0.1:{self.port}", source_system=self.sysid, source_component=191)
        self._conn, self._comp = conn, comp
        last_hb = last_st = 0.0
        while self.running:
            now = time.monotonic()
            if self.state_word == "PAD_WAIT" and self.hold_deadline and now >= self.hold_deadline:
                self.hold_deadline = None
                if self.sysid == 2:
                    self.mode = 6; self.state_word = "RTL"; self.land_outcome = "RALLY_RTL"
                    self.armed = False; self.rel_alt = 0.0
                else:
                    self.state_word = "LANDING"; self.land_outcome = "PAD"
                    self.armed = False; self.rel_alt = 0.0

            if self.link_up and (now - last_hb >= 0.18):
                last_hb = now
                bm = M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (M.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
                conn.mav.heartbeat_send(2, 3, bm, self.mode, 4)
                conn.mav.global_position_int_send(int(now * 1000) & 0xFFFFFFFF, int(self.lat * 1e7),
                                                  int(self.lon * 1e7), int((584 + self.rel_alt) * 1000),
                                                  int(self.rel_alt * 1000), 0, 0, 0, 0)
                conn.mav.home_position_send(int(self.home_lat * 1e7), int(self.home_lon * 1e7), 584000,
                                            0, 0, 0, [1, 0, 0, 0], 0, 0, 0)
                conn.mav.gps_raw_int_send(0, 6, int(self.lat * 1e7), int(self.lon * 1e7), 584000, 70, 90, 0, 0, 18)
                s_bits = (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 5) | (1 << 15) | (1 << 24) | (1 << 28)   # 24 = logging
                conn.mav.sys_status_send(s_bits, s_bits, s_bits, 500, 24800, 1200, self.batt, 0, 0, 0, 0, 0, 0)
                conn.mav.ekf_status_report_send(31, 0.05, 0.05, 0.05, 0.05, 0.05)
                conn.mav.vibration_send(0, 4.0, 4.0, 5.0, 0, 0, 0)
                conn.mav.rc_channels_send(0, 8, 1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500,
                                          0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 200)
                conn.mav.mission_current_send(self.seq)
            if self.link_up and (now - last_st >= 0.5):
                last_st = now
                comp.mav.statustext_send(6, b"NIDAR plan ok: ready")
                comp.mav.statustext_send(6, b"NIDAR bays closed")
                if self.mission:
                    wps = [it for it in self.mission[1:] if it.command == 16]
                    if wps:
                        wps_ll = [(w.x / 1e7, w.y / 1e7) for w in wps]
                        alt_m = float(wps[-1].z)
                        csum = nc.plan_checksum(wps_ll, alt_m)
                        comp.mav.statustext_send(
                            6, f"NIDAR PL n={len(wps)} z={alt_m:.0f} c={csum} b=1".encode()
                        )
                comp.mav.statustext_send(
                    6, f"NIDAR ST {self.state_word} r{self.session_code}-{self.flight_num} t={10 if self.armed else 0} s=0 k=0 fps=25.0".encode()
                )

            msg = conn.recv_match(blocking=False)
            if msg is None:
                time.sleep(0.02); continue
            mt = msg.get_type()
            if mt == "PARAM_REQUEST_READ" and self.link_up:
                pid = msg.param_id.decode("ascii", "ignore").strip("\x00 ") if isinstance(msg.param_id, bytes) else msg.param_id.strip("\x00 ")
                if pid in self.params:
                    conn.mav.param_value_send(pid.encode(), self.params[pid], M.MAV_PARAM_TYPE_REAL32, len(self.params), 0)
            elif mt == "MISSION_COUNT" and self.link_up:
                k = msg.mission_type
                self.upload_state = (k, msg.count, [])
                if msg.count == 0:
                    if k == 2: self.rally = []
                    self.upload_state = None
                    conn.mav.mission_ack_send(254, 1, 0, k)
                else:
                    conn.mav.mission_request_int_send(254, 1, 0, k)
            elif mt == "MISSION_ITEM_INT" and self.upload_state and self.link_up:
                k, tot, buf = self.upload_state
                if msg.mission_type == k:
                    buf.append(msg)
                    if len(buf) >= tot:
                        if k == 0: self.mission = buf
                        elif k == 1: self.fence = buf
                        elif k == 2: self.rally = buf
                        self.upload_state = None
                        conn.mav.mission_ack_send(254, 1, 0, k)
                    else:
                        conn.mav.mission_request_int_send(254, 1, len(buf), k)
            elif mt == "MISSION_REQUEST_LIST" and self.link_up:
                k = msg.mission_type
                arr = self.mission if k == 0 else (self.fence if k == 1 else self.rally)
                conn.mav.mission_count_send(254, 1, len(arr), k)
            elif mt == "MISSION_REQUEST_INT" and self.link_up:
                k = msg.mission_type
                arr = self.mission if k == 0 else (self.fence if k == 1 else self.rally)
                if msg.seq < len(arr):
                    it = arr[msg.seq]
                    conn.mav.mission_item_int_send(254, 1, it.seq, it.frame, it.command, it.current,
                                                   it.autocontinue, it.param1, it.param2, it.param3,
                                                   it.param4, it.x, it.y, it.z, k)
            elif mt == "COMMAND_INT" and msg.command == 31012 and self.link_up:
                self.pad_clear_rx.append(time.time())
                self.hold_deadline = None; self.state_word = "LANDING"; self.land_outcome = "PAD"
                comp.mav.command_ack_send(31012, 0, 0, 0, 254, 190)
            elif mt == "COMMAND_INT" and msg.command == 31013 and self.link_up:
                self.pad_wait_rx.append((msg.x / 1e7, msg.y / 1e7))
                comp.mav.command_ack_send(31013, 0, 0, 0, 254, 190)
            elif mt == "COMMAND_LONG" and self.link_up:
                if msg.command == 400 and msg.param1 == 0:
                    self.disarm_rx += 1; self.armed = False
                    conn.mav.command_ack_send(400, 0)
                elif msg.command == 21:  # NAV_LAND
                    self.land_rx += 1
                    if self.refuse_land:
                        conn.mav.command_ack_send(21, M.MAV_RESULT_TEMPORARILY_REJECTED)
                    else:
                        self.mode = 9; self.state_word = "LANDING"
                        conn.mav.command_ack_send(21, 0)
                elif msg.command == 20:  # RTL
                    self.rtl_rx += 1; self.mode = 6; self.state_word = "RTL"
                    conn.mav.command_ack_send(20, 0)
                elif msg.command in (176, 400, 22, 511):
                    conn.mav.command_ack_send(msg.command, 0)


def make_rect_field(path):
    open(path, "w").write(
        f"{LAT0 - 0.0005:.6f},{LON0 - 0.0006:.6f}\n"
        f"{LAT0 - 0.0005:.6f},{LON0 + 0.0012:.6f}\n"
        f"{LAT0 + 0.0011:.6f},{LON0 + 0.0012:.6f}\n"
        f"{LAT0 + 0.0011:.6f},{LON0 - 0.0006:.6f}\n"
    )


def reset_pair(win, d1, d2, app, fnum):
    win._on_mission_started()
    for d in (d1, d2):
        d.link_up = True; d.refuse_land = False; d.flight_num = fnum
        d.pad_clear_rx.clear(); d.land_rx = 0; d.rtl_rx = 0
        d.hold_deadline = None; d.land_outcome = None
        d.mode = 3; d.armed = True
        d.rel_alt = 25.0 if d.sysid == 1 else 30.0
        d.lat = d.home_lat; d.lon = d.home_lon
        d.state_word = "SEARCH"
    pump(app, 0.7)


def test_round2_app(app):
    tmp = tempfile.mkdtemp(prefix="nidar_r2_")
    fp = os.path.join(tmp, "field.txt")
    make_rect_field(fp)
    d1 = Round2Drone(1, 14860, batt=75, loit_ms=35000, rtl_alt_cm=1500)
    d2 = Round2Drone(2, 14861, batt=62, loit_ms=5000, rtl_alt_cm=2000)
    d1.start(); d2.start()

    args = gcs_main.parse_args(["--simulator", "--drone1", "udpin:127.0.0.1:14860",
                                "--drone2", "udpin:127.0.0.1:14861",
                                "--video1", "5610", "--video2", "5611",
                                "--out", tmp, "--log-dir", tmp])
    win = gcs_main.GcsMainWindow(args, auto_start_hub=True)
    win.show()
    assert win.plan_page.load_area(fp) and win.plan_page.set_launch_point(LAT0, LON0)
    assert win.plan_page.make_routes(save_files=True)
    # Decision 4: rally alt must be 20 m and valid against D1's way home
    assert win.plan_page.d2_rally is not None and win.plan_page.d2_rally[2] == 20.0 and win.plan_page.rally_ok
    assert win.plan_page.wait_ok and 1 in win.plan_page.wait_points and 2 in win.plan_page.wait_points
    win.plan_page.chk_rally_clear.setChecked(True)
    # Plan upload stays BLOCKED until each drone has proved that it is a simulator
    end = time.time() + 10.0
    while time.time() < end and not (win.hub.is_proven_sim(1) and win.hub.is_proven_sim(2)):
        app.processEvents()
        time.sleep(0.02)
    ok1, _ = win.hub.upload_plan(1, win.plan_page.plans[1], rally_point=None,
                                 wait_point=win.plan_page.wait_points[1])
    ok2, _ = win.hub.upload_plan(2, win.plan_page.plans[2], rally_point=win.plan_page.d2_rally,
                                 wait_point=win.plan_page.wait_points[2])
    assert ok1 and ok2 and len(d1.rally) == 0 and len(d2.rally) == 1 and abs(d2.rally[0].z - 20.0) < 0.1
    assert len(d1.pad_wait_rx) == 1 and len(d2.pad_wait_rx) == 1
    print(f"PASS Decision 3/4/5 D2 rally=20m & W1/W2 sent/ACKed via CMD_SET_PAD_WAIT")

    # Decision 3: CHECK MUST be RED when Highest obstacle is blank OR > 10 m!
    pump(app, 1.5)
    assert not win.check_page.is_ready(), "CHECK must stay RED until Highest obstacle is entered!"
    win.plan_page.ed_obstacle.setText("12")
    pump(app, 0.5)
    assert not win.check_page.is_ready(), "CHECK must stay RED when obstacle 12 m + 5 m > 15 m!"
    assert "CANNOT be used" in win.plan_page.lbl_obs_warn.text()
    win.plan_page.ed_obstacle.setText("8")
    win.check_page.chk_allow_no_rtk.setChecked(True)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0 and not win.check_page.is_ready():
        pump(app, 0.15)
    assert win.check_page.is_ready(), win.check_page.lbl_ready.text()
    print(f"PASS Decision 3 Highest obstacle check (blank=RED, 12m=RED, 8m={win.check_page.lbl_ready.text()})")

    # Decision 1: D1 ALWAYS LANDS FIRST (even though D2 batt 62% < D1 batt 75%)
    reset_pair(win, d1, d2, app, 1)
    d2.enter_pad_wait(hold_s=4.0)
    pump(app, 0.9)
    assert len(d2.pad_clear_rx) == 0, "Decision 1 VIOLATED: D2 cleared while D1 airborne!"
    d1.enter_pad_wait(hold_s=3.0)
    pump(app, 0.8)
    assert len(d1.pad_clear_rx) >= 1 and len(d2.pad_clear_rx) == 0, "D1 MUST go first even with higher battery!"
    d1.armed = False; d1.rel_alt = 0.0; d1.state_word = "LANDED"
    pump(app, 0.8)
    assert len(d2.pad_clear_rx) >= 1
    print("PASS Decision 1 D1 ALWAYS lands first (D2 62% held until D1 75% disarmed)")

    # Decision 2a: ABORT while D2 <= 15 m & <= 10 m from pad -> LAND to D2, RTL to D1
    reset_pair(win, d1, d2, app, 2)
    d2.rel_alt = 8.0
    pump(app, 0.5)
    win.hub.trigger_abort_rtl()
    pump(app, 0.8)
    assert d1.rtl_rx >= 1 and d2.land_rx == 1 and d2.rtl_rx == 0, (d1.rtl_rx, d2.land_rx, d2.rtl_rx)
    print("PASS Decision 2a ABORT D2 low near pad -> LAND(21) sent to D2, RTL(20) sent to D1")

    # Decision 2b: LAND refused -> falls back to RTL
    reset_pair(win, d1, d2, app, 3)
    d2.rel_alt = 8.0; d2.refuse_land = True
    pump(app, 0.5)
    win.hub.trigger_abort_rtl()
    pump(app, 2.2)
    assert d2.land_rx == 1 and d2.rtl_rx >= 1, (d2.land_rx, d2.rtl_rx)
    print("PASS Decision 2b D2 refused LAND -> fell back immediately to RTL(20)")

    # Round 3 Item 1: ABORT while D2 is ARMED ON THE GROUND -> DISARM(400, p1=0), NOT RTL!
    reset_pair(win, d1, d2, app, 5)
    d2.disarm_rx = 0; d2.rtl_rx = 0; d2.rel_alt = 0.0; d2.armed = True
    pump(app, 0.4)
    win.hub.trigger_abort_rtl()
    pump(app, 0.8)
    assert d2.disarm_rx >= 1 and d2.rtl_rx == 0 and d2.land_rx == 0, (d2.disarm_rx, d2.rtl_rx, d2.land_rx)
    print("PASS Round3 Item1 ABORT while D2 armed on ground -> DISARM sent (NO RTL)")

    # Round 3 Item 2: Launcher gate requires D1 AUTO, alt 25+-2 m, >=60 m from pads
    win.launcher.pads = {1: win.plan_page.home1, 2: win.plan_page.home2}
    win.launcher.d1_search_alt_m = 25.0
    win.launcher.d2_delay_s = 0.0
    d1.mode = 3; d1.rel_alt = 25.0; d1.lat = d1.home_lat; d1.lon = d1.home_lon
    pump(app, 0.4)
    ok_g, rsn_g = win.launcher._d2_launch_gate(time.monotonic() - 35.0)
    assert not ok_g and "60 m" in rsn_g, (ok_g, rsn_g)
    d1.lat = d1.home_lat + 70.0 / 111320.0
    pump(app, 0.4)
    ok_g2, rsn_g2 = win.launcher._d2_launch_gate(time.monotonic() - 35.0)
    assert ok_g2, rsn_g2
    print(f"PASS Round3 Item2 D2 launch gate blocked <60m ({rsn_g}) & allowed >=60m ({rsn_g2})")

    # Link lost BEFORE PAD_CLEAR -> D2 hits rally RTL
    reset_pair(win, d1, d2, app, 4)
    d2.link_up = False
    d2.enter_pad_wait(hold_s=0.6)
    pump(app, 1.0)
    assert d2.land_outcome == "RALLY_RTL" and len(d2.pad_clear_rx) == 0
    print("PASS Link lost before PAD_CLEAR -> D2 hold expired -> RTL to rally (NOT pad)")

    t_c = time.monotonic()
    win.force_close = True      # this test may close with an armed fake drone
    win.close(); d1.stop(); d2.stop()
    assert time.monotonic() - t_c <= 3.0
    print(f"PASS clean close with video enabled in {time.monotonic() - t_c:.2f} s")


def test_ctrl_c_and_5x_video():
    tmp = tempfile.mkdtemp(prefix="nidar_h9_")
    env = dict(os.environ)
    env["NIDAR_GCS_LOCK_PATH"] = os.path.join(tmp, "test_gcs.lock")
    cmd = [
        sys.executable, os.path.join(REPO_ROOT, "gcs/main.py"),
        "--simulator", "--drone1", "udpin:127.0.0.1:14870",
        "--drone2", "udpin:127.0.0.1:14871",
        "--video1", "5610", "--video2", "5611",
        "--out", tmp, "--log-dir", tmp,
    ]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env)
    time.sleep(1.2)
    assert p.poll() is None, p.stderr.read()
    t0 = time.monotonic()
    p.send_signal(signal.SIGINT)
    p.wait(timeout=3.0)
    print(f"PASS Ctrl+C (SIGINT) closed app cleanly in {time.monotonic() - t0:.2f} s (rc={p.returncode})")
    for i in range(1, 6):
        p1 = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env)
        time.sleep(1.0)
        assert p1.poll() is None
        if i == 1:
            p2 = subprocess.run(cmd, capture_output=True, text=True, timeout=5, env=env)
            assert p2.returncode == 2 and "already running" in p2.stderr.lower()
            print("PASS Single-instance lock refused 2nd copy (rc=2)")
        t0 = time.monotonic(); p1.terminate(); p1.wait(timeout=3.0)
        assert time.monotonic() - t0 <= 3.0
    print("PASS 5x open/close with video enabled (no orphan)")


def main():
    app = QApplication(sys.argv)
    test_round2_app(app)
    test_ctrl_c_and_5x_video()
    print("ALL ROUND 2 APP TESTS PASSED")


if __name__ == "__main__":
    main()
