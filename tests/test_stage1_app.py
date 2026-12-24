#!/usr/bin/env python3
"""Stage 1 end-to-end app tests (VIDEO ENABLED on 5610/5611, free ports 14850-14899):
  - H5: Simultaneous PAD_WAIT -> lowest battery gets PAD_CLEAR first, next only after DISARMED.
  - H6: ABORT during search (real search %, ABORTED, LANDED, finished_at only at landing).
  - H8: Two flights in a row without restarting (G1 reload lock + G6 clean reset).
  - H9: Open & close real gcs/main.py subprocess 5 times with video enabled (<=3s, no orphan)
        + verify second copy refuses to start.
  - All 4 pages opened with video enabled & ABORT visible.
"""
import os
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

M = mavutil.mavlink
LAT0, LON0 = -35.363262, 149.165237


def pump(app, s):
    end = time.monotonic() + s
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.02)


class FakeStage1Drone:
    def __init__(self, sysid, port, batt=90, loit_ms=5000, rtl_alt_cm=2500):
        self.sysid = sysid
        self.port = port
        self.batt = batt
        self.mode = 0
        self.armed = False
        self.rel_alt = 0.0
        self.lat = LAT0
        self.lon = LON0 + (0.0 if sysid == 1 else 0.000033)
        self.seq = 0
        self.flight_num = 0
        self.running = False
        self.pad_clear_rx = []
        self.rtl_rx = 0
        self.rally = []
        self.mission = []
        self.fence = []
        self.upload_state = None
        self.params = {
            "FENCE_ENABLE": 1.0, "FENCE_TYPE": 7.0, "FENCE_ACTION": 1.0,
            "FENCE_ALT_MAX": 50.0, "FENCE_RADIUS": 300.0,
            "WPNAV_SPEED": 500.0, "RTL_ALT": float(rtl_alt_cm),
            "RTL_LOIT_TIME": float(loit_ms),
            "RALLY_INCL_HOME": 0.0 if sysid == 2 else 1.0,
            "RALLY_LIMIT_KM": 0.3,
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

    def send_st(self, txt):
        if self._comp:
            self._comp.mav.statustext_send(6, txt[:50].encode())

    def _run(self):
        conn = mavutil.mavlink_connection(f"udpout:127.0.0.1:{self.port}", source_system=self.sysid, source_component=1)
        comp = mavutil.mavlink_connection(f"udpout:127.0.0.1:{self.port}", source_system=self.sysid, source_component=191)
        self._conn, self._comp = conn, comp
        last_hb = last_st = 0.0
        while self.running:
            now = time.monotonic()
            if now - last_hb >= 0.2:
                last_hb = now
                bm = M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (M.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
                conn.mav.heartbeat_send(2, 3, bm, self.mode, 4)
                conn.mav.global_position_int_send(int(now * 1000) & 0xFFFFFFFF, int(self.lat * 1e7),
                                                  int(self.lon * 1e7), int((584 + self.rel_alt) * 1000),
                                                  int(self.rel_alt * 1000), 0, 0, 0, 0)
                conn.mav.gps_raw_int_send(0, 6, int(self.lat * 1e7), int(self.lon * 1e7), 584000, 70, 90, 0, 0, 18)
                conn.mav.sys_status_send(0, 0, 0, 500, 24800, 1200, self.batt, 0, 0, 0, 0, 0, 0)
                conn.mav.mission_current_send(self.seq)
            if now - last_st >= 0.7:
                last_st = now
                comp.mav.statustext_send(6, b"NIDAR plan ok: ready")
                comp.mav.statustext_send(6, b"NIDAR bays closed")
                st_w = "SEARCH" if (self.armed and self.mode == 3) else ("LANDED" if not self.armed and self.flight_num > 0 else "READY")
                comp.mav.statustext_send(6, f"NIDAR ST {st_w} f{self.flight_num} t={10 if self.armed else 0} s=0 k=0 fps=25.0".encode())
            msg = conn.recv_match(blocking=False)
            if msg is None:
                time.sleep(0.02); continue
            mt = msg.get_type()
            if mt == "PARAM_REQUEST_READ":
                pid = msg.param_id.decode("ascii", "ignore").strip("\x00 ") if isinstance(msg.param_id, bytes) else msg.param_id.strip("\x00 ")
                if pid in self.params:
                    conn.mav.param_value_send(pid.encode(), self.params[pid], M.MAV_PARAM_TYPE_REAL32, len(self.params), 0)
            elif mt == "MISSION_COUNT":
                k = msg.mission_type
                self.upload_state = (k, msg.count, [])
                if msg.count == 0:
                    if k == 2: self.rally = []
                    self.upload_state = None
                    conn.mav.mission_ack_send(254, 1, 0, k)
                else:
                    conn.mav.mission_request_int_send(254, 1, 0, k)
            elif mt == "MISSION_ITEM_INT" and self.upload_state:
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
            elif mt == "MISSION_REQUEST_LIST":
                k = msg.mission_type
                arr = self.mission if k == 0 else (self.fence if k == 1 else self.rally)
                conn.mav.mission_count_send(254, 1, len(arr), k)
            elif mt == "MISSION_REQUEST_INT":
                k = msg.mission_type
                arr = self.mission if k == 0 else (self.fence if k == 1 else self.rally)
                if msg.seq < len(arr):
                    it = arr[msg.seq]
                    conn.mav.mission_item_int_send(254, 1, it.seq, it.frame, it.command, it.current,
                                                   it.autocontinue, it.param1, it.param2, it.param3,
                                                   it.param4, it.x, it.y, it.z, k)
            elif mt == "COMMAND_INT" and msg.command == 31012:
                self.pad_clear_rx.append(time.time())
                comp.mav.command_ack_send(31012, 0, 0, 0, 254, 190)
            elif mt == "COMMAND_LONG":
                if msg.command == 20:
                    self.rtl_rx += 1; self.mode = 6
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


def test_h5_h6_h8_and_all_pages(app):
    tmp = tempfile.mkdtemp(prefix="nidar_s1_app_")
    fp = os.path.join(tmp, "field.txt")
    make_rect_field(fp)
    d1 = FakeStage1Drone(1, 14850, batt=75, loit_ms=5000, rtl_alt_cm=2500)
    d2 = FakeStage1Drone(2, 14851, batt=62, loit_ms=60000, rtl_alt_cm=3000)
    d1.start(); d2.start()

    # Video ENABLED on free ports 5610 / 5611
    args = gcs_main.parse_args(["--simulator", "--drone1", "udpin:127.0.0.1:14850",
                                "--drone2", "udpin:127.0.0.1:14851",
                                "--video1", "5610", "--video2", "5611",
                                "--out", tmp, "--log-dir", tmp])
    win = gcs_main.GcsMainWindow(args, auto_start_hub=True)
    win.show()
    for tab_i in range(4):
        win.tabs.setCurrentIndex(tab_i); pump(app, 0.15)
        assert win.btn_abort.isVisible()

    # Plan + Rally + Upload (D1: 0 rally, D2: 1 rally)
    win.tabs.setCurrentIndex(0)
    assert win.plan_page.load_area(fp)
    assert win.plan_page.set_launch_point(LAT0, LON0)
    assert win.plan_page.make_routes(save_files=True)
    assert win.plan_page.d2_rally is not None and win.plan_page.rally_ok
    assert not win.plan_page.btn_upload[2].isEnabled(), "D2 upload must stay blocked until ground clear ticked"
    win.plan_page.chk_rally_clear.setChecked(True)
    assert win.plan_page.btn_upload[2].isEnabled()
    ok1, m1 = win.hub.upload_plan(1, win.plan_page.plans[1], rally_point=None)
    ok2, m2 = win.hub.upload_plan(2, win.plan_page.plans[2], rally_point=win.plan_page.d2_rally)
    assert ok1 and ok2 and len(d1.rally) == 0 and len(d2.rally) == 1, (m1, m2, len(d1.rally), len(d2.rally))

    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0 and not win.check_page.is_ready():
        pump(app, 0.15)
    assert win.check_page.is_ready(), win.check_page.lbl_ready.text()
    print(f"PASS CHECK 26/26 READY incl. RTL_LOIT_TIME & D2 Rally ({win.check_page.lbl_ready.text()})")

    # --- H5: Simultaneous PAD_WAIT -> lowest battery (D2: 62%) gets pad first ---
    d1.flight_num = d2.flight_num = 1
    d1.armed = d2.armed = True; d1.rel_alt = 25.0; d2.rel_alt = 30.0; d1.mode = d2.mode = 3
    win._on_mission_started()
    pump(app, 0.3)
    d1.send_st("NIDAR pad wait 30s")
    d2.send_st("NIDAR pad wait 120s")
    pump(app, 0.6)
    assert len(d2.pad_clear_rx) >= 1 and len(d1.pad_clear_rx) == 0, f"Expected D2 first: D1={d1.pad_clear_rx}, D2={d2.pad_clear_rx}"
    assert win.hub.pad_owner == 2
    d2.armed = False; d2.rel_alt = 0.0
    pump(app, 0.8)
    assert len(d1.pad_clear_rx) >= 1 and win.hub.pad_owner == 1, f"Expected D1 after D2 disarmed: D1={d1.pad_clear_rx}"
    d1.armed = False; d1.rel_alt = 0.0
    pump(app, 0.6)
    print("PASS H5 simultaneous PAD_WAIT: D2 (62%) cleared first -> D1 (75%) only after D2 disarmed")

    # --- G1: START locked 'MISSION DONE - RELOAD KITS' until confirmed on CHECK while disarmed ---
    assert win.fly_page.btn_start.text() == "MISSION DONE - RELOAD KITS" and not win.fly_page.btn_start.isEnabled()
    win.check_page.btn_kits_reloaded.click()
    pump(app, 0.4)
    assert win.fly_page.btn_start.isEnabled(), "START should unlock after KITS RELOADED while both disarmed"
    print("PASS G1 START locked with 'MISSION DONE - RELOAD KITS' -> unlocked via CHECK confirmation")

    # --- H8: Flight 1 survivors -> Flight 2 reset (nothing carried over) ---
    d1.send_st("NIDAR SR 1 f1 -35.363100 149.165400 DELIVERED")
    d1.send_st("NIDAR KIT 1 S1")
    pump(app, 0.4)
    assert len(win.hub.survivors.snapshot()) == 1
    # Start Flight 2
    win._on_mission_started()
    d1.flight_num = d2.flight_num = 2
    assert len(win.hub.survivors.snapshot()) == 0
    assert win.first_takeoff_wall is None
    assert win.hub.drones[1].max_wp_seq is None
    # Stale f1 SR arrives during Flight 2 -> ignored!
    d1.send_st("NIDAR SR 1 f1 -35.363100 149.165400 DELIVERED")
    pump(app, 0.4)
    assert len(win.hub.survivors.snapshot()) == 0, "Stale f1 survivor leaked into Flight 2!"
    print("PASS H8 Flight 2 completely clean (0 leftover survivors/kits/timers; stale f1 ignored)")

    # --- H6 + G4 + G5: ABORT during search (real search %, finished_at only at landing, ABORTED, LANDED) ---
    d1.armed = d2.armed = True; d1.rel_alt = 25.0; d2.rel_alt = 30.0; d1.mode = d2.mode = 3
    d1.seq = win.fly_page.plans[1].wp_seqs[len(win.fly_page.plans[1].wp_seqs) // 2]
    d2.seq = win.fly_page.plans[2].wp_seqs[0]
    d1.send_st("NIDAR search started f2")
    d2.send_st("NIDAR search started f2")
    pump(app, 0.5)
    win.hub.trigger_abort_rtl()
    pump(app, 0.6)
    assert d1.rtl_rx >= 1 and d2.rtl_rx >= 1
    assert win.hub.drones[1].finished_at is None, "G4 violated: finished_at set before landing!"
    d1.armed = d2.armed = False; d1.rel_alt = d2.rel_alt = 0.0
    pump(app, 0.6)
    assert win.hub.drones[1].finished_at is not None
    assert win.hub.drones[1].snapshot()["mission_status"] == "ABORTED, LANDED"
    assert "ABORTED, LANDED" in win.fly_page.kpi_status.text()
    assert "100%" not in win.fly_page.kpi_search.text(), f"G5 violated: {win.fly_page.kpi_search.text()}"
    print(f"PASS H6/G4/G5 ABORT during search: status='{win.fly_page.kpi_status.text()}', {win.fly_page.kpi_search.text()}")

    t_close = time.monotonic()
    win.close()
    dt_close = time.monotonic() - t_close
    d1.stop(); d2.stop()
    assert dt_close <= 3.0, f"Close took {dt_close:.2f}s (> 3s)"
    print(f"PASS clean close with video enabled in {dt_close:.2f} s")


def test_h9_single_instance_and_5_open_close_video():
    tmp = tempfile.mkdtemp(prefix="nidar_h9_")
    cmd = [
        sys.executable, os.path.join(REPO_ROOT, "gcs/main.py"),
        "--simulator", "--drone1", "udpin:127.0.0.1:14870",
        "--drone2", "udpin:127.0.0.1:14871",
        "--video1", "5610", "--video2", "5611",
        "--out", tmp, "--log-dir", tmp,
    ]
    for i in range(1, 6):
        p1 = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        time.sleep(1.2)
        assert p1.poll() is None, f"Run {i} exited early: {p1.stderr.read()}"
        # Verify 2nd copy refuses to start!
        if i == 1:
            p2 = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
            assert p2.returncode == 2 and "already running" in p2.stderr.lower(), (p2.returncode, p2.stderr)
            print("PASS G9 second copy refused to start (rc=2, 'already running')")
        t0 = time.monotonic()
        p1.terminate()
        p1.wait(timeout=3.0)
        dt = time.monotonic() - t0
        assert dt <= 3.0, f"Run {i} took {dt:.2f}s to exit"
    print("PASS H9 opened & closed app 5 times with video enabled (no lingering process)")


def main():
    app = QApplication(sys.argv)
    test_h5_h6_h8_and_all_pages(app)
    test_h9_single_instance_and_5_open_close_video()
    print("ALL STAGE 1 APP TESTS PASSED")


if __name__ == "__main__":
    main()
