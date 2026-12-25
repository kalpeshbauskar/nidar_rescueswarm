"""Fake ArduCopter 4.4.4 for GCS tests. LOCAL UDP ONLY - never opens a serial port.

Rules copied from the ArduCopter 4.4.4 source (file names are in ~/ardupilot):
  - streams are silent until SET_MESSAGE_INTERVAL, and silent again after a reboot
  - NAV_TAKEOFF: refused unless armed AND landed; accepted in GUIDED *and* LOITER (takeoff.cpp, mode.h)
  - MAVLink DISARM: refused unless landed (AP_Arming.cpp)
  - RTL / LAND while landed: motors stay in safe ground handling (mode_rtl.cpp)
  - SIM_* params exist only in simulator builds (Parameters.cpp, AP_SIM_ENABLED)
  - without a cell monitor BATTERY_STATUS puts the PACK voltage into cell 1 (GCS_Common.cpp)
  - DO_MOTOR_TEST: param1 = test order; the drone reports itself ARMED while a motor turns and disarms at the
    end; an unknown order is accepted and turns nothing; refused when armed off the ground (motor_test.cpp)
  - link_delay_s delays EVERYTHING the drone sends, in order, like a slow radio
"""
import collections
import os
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil

M = mavutil.mavlink
LAT0, LON0 = -35.3625433, 149.1652370
MODES = {"STABILIZE": 0, "ALT_HOLD": 2, "AUTO": 3, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9}
MODE_NAMES = {v: k for k, v in MODES.items()}
FLIGHT_CMDS = (176, 400, 22, 20, 21, 300)
USER_TAKEOFF_MODES = (4, 5)

GOOD_BITS = sum(1 << b for b in (0, 1, 2, 3, 5, 15, 16, 23, 28))

SAFE_PARAMS = {
    "FENCE_ENABLE": 1.0, "FENCE_TYPE": 3.0, "FENCE_ACTION": 1.0, "FENCE_ALT_MAX": 50.0, "FENCE_RADIUS": 150.0,
    "WPNAV_SPEED": 500.0, "RTL_ALT": 1500.0, "RTL_LOIT_TIME": 5000.0,
    "RALLY_INCL_HOME": 1.0, "RALLY_LIMIT_KM": 0.3,
    "FS_THR_ENABLE": 1.0, "BATT_FS_LOW_ACT": 2.0, "FS_GCS_ENABLE": 1.0, "FS_OPTIONS": 0.0,
    "GPS_HDOP_GOOD": 140.0, "FS_EKF_THRESH": 0.8, "BATT_LOW_VOLT": 21.0, "BATT_CAPACITY": 22000.0,
    "ARMING_CHECK": 1.0, "SYSID_MYGCS": 254.0, "FRAME_CLASS": 1.0, "FRAME_TYPE": 1.0,
}

_real_factory = mavutil.mavlink_connection
_serial_map = {}


def map_fake_serial(name: str, udp_port: int):
    """Give a made-up /dev name a local UDP endpoint. Any OTHER /dev path is refused in tests."""
    _serial_map[name] = f"udpin:127.0.0.1:{udp_port}"


def _factory(device, *a, **kw):
    dev = str(device)
    if dev in _serial_map:
        kw.pop("baud", None)
        return _real_factory(_serial_map[dev], *a, **kw)
    if dev.startswith("/dev") or "127.0.0.1" not in dev:
        raise RuntimeError(f"TEST GUARD: refused to open {dev}")
    return _real_factory(device, *a, **kw)


mavutil.mavlink_connection = _factory


class FakeCopter:
    def __init__(self, port, sysid=1, simulator=False, params=None, volts=25.0, pct=95, cells=None,
                 climb_ms=2.5, hb_hz=2.0, fix=3, sats=14):
        self.sysid, self.port, self.simulator = sysid, port, simulator
        self.params = dict(SAFE_PARAMS)
        self.params.update(params or {})
        if simulator:
            self.params.update({"SIM_SPEEDUP": 1.0, "SIM_BATT_VOLTAGE": 12.6})
        self.eph = 80                    # HDOP x 100
        self.sats2 = None                # None = no second GPS fitted
        self.volts, self.pct, self.cells = volts, pct, cells
        self.climb_ms, self.hb_hz, self.fix, self.sats = climb_ms, hb_hz, fix, sats
        self.lat, self.lon = LAT0 + (0.0 if sysid == 1 else 4e-5), LON0
        self.mode, self.armed, self.alt, self.landed, self.target_alt = 5, False, 0.0, True, None
        self.rc = [1500, 1500, 1000, 1500, 1800] + [1500] * 11
        self.bits_enabled = self.bits_health = GOOD_BITS
        self.link_up = True              # False: nothing in or out
        self.mute = False                # True: drone hears us, we do not hear it
        self.link_delay_s = 0.0          # delays everything the drone sends, in order
        self.hb_delay_s = 0.0            # extra delay for heartbeats only (packed early, sent late)
        self.refuse = set()              # command ids answered FAILED
        self.drop = collections.Counter()  # command id -> how many to lose silently
        self.ignore_mode_change = False  # ACK the mode command but never change mode
        self.on_cmd = None               # hook(cmd, msg) before handling
        self.cmds = []                   # (mono, cmd, p1, p2, p7)
        self.yaw_dps, self.amps = 0.0, 0.5
        self.param_sets = []             # (name, value) of every PARAM_SET
        self.param_locked = set()        # names that keep their old value
        self.motor = None                # (test order, throttle, end time) while a motor test runs
        self.motor_log = []              # (mono, test order, throttle, seconds) of every accepted motor test
        self.motor_amps = {}             # test order -> amps above idle
        self.motor_vib = {}              # test order -> vibration
        self.pos_targets = []
        self.pilot_took_at = None
        self.rate = {}
        self.mission = []
        self.upload = None
        self.boot = time.monotonic()
        self._out = collections.deque()
        self._stop = threading.Event()
        self.conn = _real_factory(f"udpout:127.0.0.1:{port}", source_system=sysid, source_component=1)
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    # ---- things the test does to the drone
    def pilot(self, mode):
        self.mode = MODES[mode]
        self.target_alt = None
        self.pilot_took_at = time.monotonic()

    def pilot_tests(self):
        """What a pilot does while disarmed: all sticks, then the mode switch away from and back to Loiter."""
        def go():
            keep = list(self.rc)
            for v in (1300, 1700):
                self.rc = [v] * 4 + keep[4:]
                time.sleep(0.5)
            self.rc = keep[:4] + [1100] + keep[5:]
            self.mode = 2
            time.sleep(1.1)
            self.rc = keep
            self.mode = 5
        threading.Thread(target=go, daemon=True).start()

    def reboot(self, silent_streams=True):
        self.boot = time.monotonic()
        self.rate = {} if silent_streams else self.rate
        self.mode, self.armed = 0, False

    def text(self, t, sev=4):
        self._send(self.conn.mav.statustext_encode(sev, t.encode()[:50]))

    def flight_cmds(self, after=0.0):
        return [c for c in self.cmds if c[1] in FLIGHT_CMDS and c[0] > after]

    def stop(self):
        self._stop.set()
        self.th.join(timeout=2)
        self.conn.close()

    # ---- link
    def _send(self, msg, extra=0.0):
        buf = msg.pack(self.conn.mav)
        self.conn.mav.seq = (self.conn.mav.seq + 1) % 256
        self._out.append((time.monotonic() + self.link_delay_s + extra, buf))

    def _flush(self):
        now = time.monotonic()
        keep = collections.deque()
        while self._out:
            t, b = self._out.popleft()
            if t <= now:
                if self.link_up and not self.mute:
                    self.conn.write(b)
            else:
                keep.append((t, b))
        self._out = keep

    def _ms(self):
        return int((time.monotonic() - self.boot) * 1000) + 100

    def _due(self, mid, now):
        r = self.rate.get(mid)
        if not r or now < r[1]:
            return False
        r[1] = now + r[0]
        return True

    def heartbeat(self):
        bm = 1 | (128 if self.armed else 0)
        self._send(self.conn.mav.heartbeat_encode(2, 3, bm, self.mode, 4, 3), self.hb_delay_s)

    def _telemetry(self, now):
        mv = self.conn.mav
        la, lo = int(round(self.lat * 1e7)), int(round(self.lon * 1e7))
        vz = -250 if (self.target_alt is not None and self.alt < self.target_alt) else 0
        if self._due(33, now):
            self._send(mv.global_position_int_encode(self._ms(), la, lo, int((584 + self.alt) * 1000),
                                                     int(self.alt * 1000), 0, 0, vz, 0))
        if self._due(74, now):
            self._send(mv.vfr_hud_encode(0, 0, 0, 30, 584 + self.alt, -vz / 100.0))
        if self._due(30, now):
            self._send(mv.attitude_encode(self._ms(), 0, 0, 0, 0, 0, self.yaw_dps / 57.29578))
        if self._due(24, now):
            self._send(mv.gps_raw_int_encode(0, self.fix, la, lo, 584000, self.eph, 100, 0, 0, self.sats))
        if self.sats2 is not None and self._due(124, now):
            self._send(mv.gps2_raw_encode(0, self.fix, la, lo, 584000, 80, 100, 0, 0, self.sats2, 0, 0))
        if self._due(1, now):
            amps = self.amps + (self.motor_amps.get(self.motor[0], 0.6) if self.motor else 0.0)
            self._send(mv.sys_status_encode(GOOD_BITS, self.bits_enabled, self.bits_health, 100,
                                            int(self.volts * 1000), int(amps * 100), self.pct, 0, 0, 0, 0, 0, 0))
        if self._due(245, now):
            ls = 1 if self.landed else (3 if vz else 2)
            self._send(mv.extended_sys_state_encode(0, ls))
        if self._due(65, now):
            self._send(mv.rc_channels_encode(self._ms(), 16, *self.rc, 0, 0, 200))
        if self._due(193, now):
            self._send(mv.ekf_status_report_encode(831, .05, .05, .05, .05, .05))
        if self._due(241, now):
            v = self.motor_vib.get(self.motor[0], 5.0) if self.motor else 0.2
            self._send(mv.vibration_encode(0, v, v, v, 0, 0, 0))
        if self._due(242, now):
            self._send(mv.home_position_encode(int(LAT0 * 1e7), int(LON0 * 1e7), 584000, 0, 0, 0,
                                               [1, 0, 0, 0], 0, 0, 0))
        if self._due(147, now):
            c = [int(x * 1000) for x in self.cells] if self.cells else [int(self.volts * 1000)]
            self._send(mv.battery_status_encode(0, 0, 0, 32767, (c + [65535] * 10)[:10], 50, 100, -1, self.pct))
        if self._due(162, now):
            self._send(mv.fence_status_encode(0, 0, 0, 0))

    def _stop_motor(self):
        if self.motor:
            self.motor, self.armed = None, False
            self._send(self.conn.mav.statustext_encode(6, b"finished motor test"))

    def _physics(self, dt):
        if self.motor:
            if time.monotonic() >= self.motor[2]:
                self._stop_motor()
            return
        if not self.armed:
            return
        if self.mode == 4 and self.target_alt is not None:
            if self.alt < self.target_alt:
                self.alt = min(self.target_alt, self.alt + self.climb_ms * dt)
                self.landed = False
        elif self.mode == 9 and not self.landed:
            self.alt = max(0.0, self.alt - 3.0 * dt)
            if self.alt <= 0.0:
                self.landed, self.armed = True, False

    # ---- protocol
    def _command(self, m):
        cid, res = int(m.command), 0
        self.cmds.append((time.monotonic(), cid, float(m.param1), float(m.param2), float(m.param7)))
        if self.on_cmd:
            self.on_cmd(cid, m)
        if self.drop[cid] > 0:
            self.drop[cid] -= 1
            return
        if cid in self.refuse:
            res = 4
        elif cid in (176, 20, 21):
            new = int(m.param2) if cid == 176 else (6 if cid == 20 else 9)
            if not self.ignore_mode_change and new != self.mode:
                self.mode, self.target_alt = new, None
        elif cid == 400:
            if m.param1 > 0.5:
                if self.mode in (3, 6, 9):
                    res = 4
                else:
                    self.armed = True
            elif self.armed and not self.landed:
                res = 4
            else:
                self.armed = False
        elif cid == 209:
            if not self.landed:
                res = 4
            elif m.param4 <= 0:
                self._stop_motor()
            else:
                now = time.monotonic()
                self.motor = (int(m.param1), float(m.param3), now + float(m.param4))
                self.motor_log.append((now, int(m.param1), float(m.param3), float(m.param4)))
                self.armed = True
        elif cid == 22:
            if self.armed and self.landed and self.mode in USER_TAKEOFF_MODES:
                self.target_alt = float(m.param7)
            else:
                res = 4
        elif cid == 511:
            mid, us = int(m.param1), float(m.param2)
            self.rate[mid] = [max(0.05, us / 1e6), 0.0]
        elif cid in (512, 520):
            mid = 148 if cid == 520 else int(m.param1)
            if mid == 0:
                self.heartbeat()
            elif mid == 148:
                bv = 0 if self.simulator else (140 << 16)
                self._send(self.conn.mav.autopilot_version_encode(0, 0x040404FF, 0, 0, bv, [0] * 8, [0] * 8, [0] * 8,
                                                                  0 if self.simulator else 0x2DAE, 0, 0))
        self._send(self.conn.mav.command_ack_encode(cid, res))

    def _param(self, name):
        names = sorted(self.params)
        self._send(self.conn.mav.param_value_encode(name.encode(), self.params[name], 9, len(names), names.index(name)))

    def _handle(self, m):
        t, mv = m.get_type(), self.conn.mav
        if t == "COMMAND_LONG" and m.target_system == self.sysid:
            self._command(m)
        elif t == "PARAM_REQUEST_READ":
            pid = m.param_id if isinstance(m.param_id, str) else m.param_id.decode()
            if pid.strip("\x00") in self.params:
                self._param(pid.strip("\x00"))
        elif t == "PARAM_SET":
            pid = m.param_id if isinstance(m.param_id, str) else m.param_id.decode()
            pid = pid.strip("\x00")
            if pid in self.params:
                self.param_sets.append((pid, m.param_value))
                if pid not in self.param_locked:
                    self.params[pid] = m.param_value
                self._param(pid)
        elif t == "PARAM_REQUEST_LIST":
            for n in sorted(self.params):
                self._param(n)
        elif t == "SET_POSITION_TARGET_GLOBAL_INT":
            self.pos_targets.append((time.monotonic(), m.lat_int, m.lon_int, m.alt))
            if self.mode == 4 and self.target_alt is not None:
                self.target_alt = min(self.alt, float(m.alt))
        elif t == "MISSION_COUNT":
            self.upload = (m.mission_type, m.count, [])
            self._send(mv.mission_request_int_encode(254, 190, 0, m.mission_type))
        elif t == "MISSION_ITEM_INT" and self.upload:
            k, n, buf = self.upload
            if m.seq == len(buf):
                buf.append(m)
            if len(buf) >= n:
                if k == 0:
                    self.mission = buf
                self.upload = None
                self._send(mv.mission_ack_encode(254, 190, 0, k))
            else:
                self._send(mv.mission_request_int_encode(254, 190, len(buf), k))
        elif t == "MISSION_REQUEST_LIST":
            n = len(self.mission) if m.mission_type == 0 else 0
            self._send(mv.mission_count_encode(254, 190, n, m.mission_type))
        elif t == "MISSION_REQUEST_INT" and m.mission_type == 0 and m.seq < len(self.mission):
            i = self.mission[m.seq]
            self._send(mv.mission_item_int_encode(254, 190, i.seq, i.frame, i.command, 0, 1, i.param1, i.param2,
                                                  i.param3, i.param4, i.x, i.y, i.z, 0))

    def _run(self):
        last_hb = last = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            self._physics(min(0.1, now - last) if last else 0.0)
            last = now
            if now - last_hb >= 1.0 / self.hb_hz:
                last_hb = now
                self.heartbeat()
            self._telemetry(now)
            try:
                self._flush()
                for _ in range(50):
                    m = self.conn.recv_match(blocking=False)
                    if m is None:
                        break
                    if self.link_up:
                        self._handle(m)
            except OSError:
                pass
            time.sleep(0.01)
