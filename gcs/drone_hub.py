"""Single shared MAVLink connection per drone for ALL GCS pages (Plan, Check, Fly, Report).

Opens each drone's port ONCE so Plan uploads, Check parameter queries, Fly telemetry,
Report data, Start Mission, and Abort never clash on UDP ports.
Reuses control_centre.py classes directly without editing control_centre.py.
"""
import collections
import math
import os
import sys
import threading
import time
from urllib.parse import urlparse

os.environ.setdefault("MAVLINK20", "1")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

import control_centre as cc
from gcs import logic
from gcs import rtk

CMD_SHARED_ASSIGN = 31010   # MAV_CMD_USER_1 (Stage 2)
CMD_RELEASE_SURV = 31011    # MAV_CMD_USER_2 (Stage 2)
CMD_PAD_CLEAR = 31012       # MAV_CMD_USER_3 (normal landing clearance)
CMD_SET_PAD_WAIT = 31013    # MAV_CMD_USER_4 (pre-planned pad wait point)
CMD_EXTEND_PAD_WAIT = 31014 # MAV_CMD_USER_5 (extend D2 hold while D1 airborne)
PAD_HOLD_EXTEND_AFTER_S = 80.0   # send extend before ArduCopter 120 s hold expires
PAD_HOLD_EXTEND_EVERY_S = 60.0   # repeat interval while D1 is still not disarmed
PAD_HOLD_MIN_BATT_PCT = 45       # stop extending if D2 battery drops below reserve
PAD_HOLD_MAX_MISSION_S = 26 * 60 # leave >= 2 min margin before 28 min limit
MAV_CMD_NAV_LAND = 21       # Decision 2: ABORT when D2 <= 15 m & <= 10 m from pad
MAV_CMD_ARM_DISARM = 400    # Round 3 Item 1: disarm if armed on ground at ABORT
ABORT_D2_LOW_ALT_M = 15.0
ABORT_D2_NEAR_PAD_M = 10.0
GCS_SYSID = 254


def is_local_127_endpoint(port: str) -> bool:
    """Strictly True ONLY for network endpoints hosted on 127.0.0.1."""
    if not port:
        return False
    if "://" in port:
        parsed = urlparse(port)
        return parsed.scheme.lower() in ("tcp", "udp", "udpin", "udpout") and parsed.hostname == "127.0.0.1"
    parts = port.split(":")
    return (
        len(parts) == 3
        and parts[0].lower() in ("tcp", "udp", "udpin", "udpout")
        and parts[1] == "127.0.0.1"
        and parts[2].isdigit()
    )


class SharedDroneHub:
    """Owns ONE pymavlink connection per drone and fans data out to all 4 pages."""

    def __init__(self, ports: dict, logger: cc.SessionLogger, event_cb, on_first_takeoff,
                 bauds: dict = None, auto_connect: bool = True):
        self.ports = {1: (ports or {}).get(1, ""), 2: (ports or {}).get(2, "")}
        self.bauds = {
            1: int((bauds or {}).get(1, logic.DEFAULT_BAUD)),
            2: int((bauds or {}).get(2, logic.DEFAULT_BAUD)),
        }
        self.auto_connect = bool(auto_connect)
        self.logger = logger
        self.event_cb = event_cb
        self.on_first_takeoff = on_first_takeoff

        # Shared state models reused directly from control_centre.py + gcs/logic.py
        self.drones = {1: cc.DroneTelemetry(1, 1), 2: cc.DroneTelemetry(2, 2)}
        self.check_states = {1: logic.DroneCheckState(1, 1), 2: logic.DroneCheckState(2, 2)}
        self.survivors = cc.SurvivorRegistry(cc.DUP_RADIUS_M)

        self.conns = {}
        self.send_locks = {1: threading.Lock(), 2: threading.Lock()}
        self._conn_lock = threading.RLock()
        self._slot_generation = {1: 0, 2: 0}
        self._slot_threads = {1: None, 2: None}
        self.conn_info = {
            did: {
                "port": self.ports[did],
                "baud": self.bauds[did],
                "connected_requested": bool(self.ports[did]) and self.auto_connect,
                "medium": logic.classify_connection(self.ports[did]) if (self.ports[did] and self.auto_connect) else "disconnected",
                "seen_sysid": None,
                "firmware_version": None,
                "comp191_last_seen": None,
                "identity_error": None,
                "last_open_error": None,
                "gps_eph_m": None,
                "rtk_fixed_since": None,
                "rtcm_byte_window": collections.deque(),
                "rtcm_dropped_budget": 0,
                "hm30_confirmed": False,
                "usb_desc": "",
                "usb_hwid": "",
                "usb_looks_like_fc": False,
                "usb_detect_reason": "",
                "msg_lost_count": 0,
                "last_seq_by_src": {},
                "rx_byte_window": collections.deque(),
                "hb_intervals": collections.deque(maxlen=20),
                "last_hb_rx_mono": None,
                "last_rx_mono": None,
            }
            for did in (1, 2)
        }
        self.running = False
        self._threads = []

        # Per-drone mailboxes routed by the single reader thread
        self._mission_boxes = {
            1: collections.defaultdict(collections.deque),
            2: collections.defaultdict(collections.deque),
        }
        self._mission_cond = {1: threading.Condition(), 2: threading.Condition()}
        self._ack_boxes = {1: collections.deque(maxlen=64), 2: collections.deque(maxlen=64)}
        self._ack_cond = {1: threading.Condition(), 2: threading.Condition()}
        self._param_cond = {1: threading.Condition(), 2: threading.Condition()}
        self._log_boxes = {1: collections.deque(maxlen=256), 2: collections.deque(maxlen=256)}
        self._log_data_boxes = {1: collections.deque(maxlen=512), 2: collections.deque(maxlen=512)}
        self._log_cond = {1: threading.Condition(), 2: threading.Condition()}
        self._service_lock = {1: threading.Lock(), 2: threading.Lock()}
        self.service_data = {
            did: {
                "sensors_present": 0, "sensors_enabled": 0, "sensors_health": 0,
                "vibration": None,        # (vx, vy, vz, clip0, clip1, clip2)
                "imu": None,              # (xacc, yacc, zacc, xgyro, ygyro, zgyro, xmag, ymag, zmag)
                "ekf_flags": None, "ekf_vel_var": None, "ekf_pos_var": None, "ekf_compass_var": None,
                "rangefinder_m": None, "rangefinder_v": None,
                "rc_channels": [],        # list of ch1..ch16 PWM
                "servo_outputs": [],      # list of servo1..servo8 PWM
                "param_types": {},        # name -> int param_type
                "param_rx_seq": {},       # name -> monotonic rx counter
                "param_total_count": 0,
                "statustexts": collections.deque(maxlen=60),
                "statustexts_mono": collections.deque(maxlen=60),
                "prearm_messages": collections.deque(maxlen=15),
                "last_cal_text": None,
                "reboot_needed": False,
                "conn_epoch": 0,
                "landed_state": None,
                "msg_ts": {},             # kind -> last monotonic timestamp
                "hdop": None,
                "throttle_pct": None,
                "yaw_rate_dps": 0.0,
                "home_lat": None, "home_lon": None,
                "wind_speed_ms": None, "wind_dir_deg": None,
                "cell_voltages": [],      # mV per cell if BATTERY_STATUS sends it
                "mah_used": None,
                "min_voltage_v": None,
                "baseline_clips": None,
                "current_window": collections.deque(maxlen=30),   # (ts, amps)
                "motor_spread_window": collections.deque(maxlen=20), # (ts, spread_us)
                "imbalance_since": None,
                "armed_since": None,
            }
            for did in (1, 2)
        }

        # Track whether 'NIDAR search started' arrived for each drone
        self.search_started = {1: threading.Event(), 2: threading.Event()}

        # Change 3: Clock drift monitor (wall vs monotonic) — rate-limited once/min after first
        self._t0_wall = time.time()
        self._t0_mono = time.monotonic()
        self._last_drift_tick = self._t0_mono
        self._warn_lock = threading.Lock()
        self._warn_state = {}   # key -> {"last": float, "repeats": int}

        # One-at-a-time normal-mission pad coordinator (Item 2 + Round 4 Item 1/2)
        self._pad_lock = threading.Lock()
        self.pad_owner = None            # None, 1, or 2
        self._pad_waiters = set()
        self._pad_clear_inflight = set()
        self._d2_hold_started = None
        self._d2_last_extend = 0.0
        self.pad_wait_points = {1: None, 2: None}
        self.arm_origin = {1: None, 2: None}   # None, 'service', 'single_flight', 'fly', 'pilot'
        self.pads = {1: None, 2: None}
        self.expected_plan_spec = {1: None, 2: None}

        # Proximity monitor (D4)
        self.proximity_alert = None      # (dh, dv) or None
        self._last_prox_log = 0.0

        # Abort control
        self._abort_lock = threading.Lock()
        self._abort_active = False
        self._cancel_launch_cb = None

    def reset_for_new_flight(self):
        """G6: Clear all per-flight state at START so flight 2 never shows flight 1 data."""
        next_f = {}
        for did in (1, 2):
            d = self.drones[did]
            with d.lock:
                next_f[did] = d.flight_num + 1 if d.flight_num > 0 else 1
                if d.flight_num > 0:
                    d.flight_num = next_f[did]
                d.had_flight = False
                d.took_off_at = None
                d.finished_at = None
                d.max_wp_seq = None
                d.kits_dropped = None
                d.kits_planned = None
                d.reported_surv_count = None
                d.abort_triggered = False
                d.abort_status = None
                d.abort_detail = None
                d.raw_state = "READY" if d.last_heartbeat is not None else None
                d.trail.clear()
        self.survivors.clear(min_flights=next_f)
        with self._pad_lock:
            self.pad_owner = None
            self._pad_waiters.clear()
            self._pad_clear_inflight.clear()
            self._pad_timer_pending = False
            self._d2_hold_started = None
            self._d2_last_extend = 0.0
        self.proximity_alert = None
        for did in (1, 2):
            self.search_started[did].clear()

    def set_expected_plans(self, plans: dict):
        """Round 4 Item 4: Store expected route (count, alt, checksum) for CHECK."""
        for did in (1, 2):
            spec = logic.plan_spec_from_qgc((plans or {}).get(did))
            self.expected_plan_spec[did] = spec
            with self.check_states[did].lock:
                if spec is not None:
                    self.check_states[did].expected_wp_count = spec["wp_count"]
                    self.check_states[did].expected_alt_m_plan = spec["alt_m"]
                    self.check_states[did].expected_csum = spec["csum"]
                else:
                    self.check_states[did].expected_wp_count = None
                    self.check_states[did].expected_alt_m_plan = None
                    self.check_states[did].expected_csum = None

    def set_cancel_launch_callback(self, cb):
        self._cancel_launch_cb = cb

    def start(self):
        if self.running:
            return
        self.running = True
        for did in (1, 2):
            if self.auto_connect and self.ports.get(did):
                self._start_slot_thread(did)
            else:
                with self.check_states[did].lock:
                    self.check_states[did].connected_requested = False

    def _start_slot_thread(self, did: int):
        with self._conn_lock:
            self._slot_generation[did] += 1
            gen = self._slot_generation[did]
            self.conn_info[did]["port"] = self.ports[did]
            self.conn_info[did]["baud"] = self.bauds[did]
            self.conn_info[did]["connected_requested"] = True
            self.conn_info[did]["medium"] = logic.classify_connection(self.ports[did])
            self.conn_info[did]["seen_sysid"] = None
            self.conn_info[did]["identity_error"] = None
            self.conn_info[did]["last_open_error"] = None
            with self.check_states[did].lock:
                self.check_states[did].connected_requested = True
                self.check_states[did].identity_error = None
            t = threading.Thread(target=self._run_drone, args=(did, gen),
                                 daemon=True, name=f"HubD{did}g{gen}")
            self._slot_threads[did] = t
            self._threads.append(t)
            t.start()

    def connect_drone(self, did: int, port: str, baud: int = logic.DEFAULT_BAUD):
        """Connect (or reconnect) slot `did` without disturbing the other drone or plans."""
        port = (port or "").strip()
        baud = int(baud or logic.DEFAULT_BAUD)
        self.disconnect_drone(did, quiet=True)
        if not port:
            return
        with self._conn_lock:
            self.ports[did] = port
            self.bauds[did] = baud
            if self.running:
                self._start_slot_thread(did)
            else:
                self.conn_info[did]["port"] = port
                self.conn_info[did]["baud"] = baud
                self.conn_info[did]["connected_requested"] = True
                self.conn_info[did]["medium"] = logic.classify_connection(port)

    def disconnect_drone(self, did: int, quiet: bool = False):
        """Disconnect slot `did` cleanly without touching the peer drone or loaded plans."""
        with self._conn_lock:
            self._slot_generation[did] += 1
            self.conn_info[did]["connected_requested"] = False
            self.conn_info[did]["medium"] = "disconnected"
            self.conn_info[did]["seen_sysid"] = None
            self.conn_info[did]["firmware_version"] = None
            self.conn_info[did]["comp191_last_seen"] = None
            self.conn_info[did]["identity_error"] = None
            self.conn_info[did]["last_open_error"] = None
            conn = self.conns.pop(did, None)
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass
        d = self.drones[did]
        with d.lock:
            d.last_heartbeat = None
            d.wrong_sysid_seen = None
        cst = self.check_states[did]
        with cst.lock:
            cst.last_heartbeat = None
            cst.sysid = None
            cst.wrong_sysid = None
            cst.identity_error = None
            cst.connected_requested = False
        with self._service_lock[did]:
            self.service_data[did]["conn_epoch"] += 1
        if not quiet:
            self.event_cb(f"D{did}_LINK", "Disconnected")
            self.logger.log_message(f"D{did}_LINK", "Disconnected by operator", drone_id=did)

    def has_identity_error(self):
        with self._conn_lock:
            errs = [
                f"D{did}: {self.conn_info[did]['identity_error']}"
                for did in (1, 2) if self.conn_info[did].get("identity_error")
            ]
        return (bool(errs), "; ".join(errs))

    def set_port_usb_meta(self, did: int, description: str = "", hwid: str = "",
                          hm30_confirmed: bool = None):
        with self._conn_lock:
            ci = self.conn_info[did]
            if description:
                ci["usb_desc"] = description
            if hwid:
                ci["usb_hwid"] = hwid
            det = logic.detect_usb_device_kind(self.ports.get(did, ""), ci["usb_desc"], ci["usb_hwid"])
            ci["usb_looks_like_fc"] = det["looks_like_fc"]
            ci["usb_detect_reason"] = det["reason"]
            if hm30_confirmed is not None:
                ci["hm30_confirmed"] = bool(hm30_confirmed) and (not det["looks_like_fc"])
            if ci["connected_requested"]:
                ci["medium"] = logic.classify_connection(
                    self.ports.get(did, ""), ci["usb_desc"], ci["usb_hwid"],
                    hm30_confirmed=ci["hm30_confirmed"],
                )

    def has_usb_connection(self) -> bool:
        with self._conn_lock:
            return any(
                self.conn_info[did].get("connected_requested")
                and logic.is_usb_connection(
                    self.ports.get(did, ""),
                    self.conn_info[did].get("usb_desc", ""),
                    self.conn_info[did].get("usb_hwid", ""),
                    hm30_confirmed=self.conn_info[did].get("hm30_confirmed", False),
                )
                for did in (1, 2)
            )

    def has_real_drone_connected(self) -> bool:
        with self._conn_lock:
            return any(
                self.conn_info[did].get("connected_requested")
                and self.ports.get(did)
                and not is_local_127_endpoint(self.ports[did])
                for did in (1, 2)
            )

    def describe_abort_plan(self) -> list:
        """Describe what ABORT will do per drone (used in ABORT confirmation dialog)."""
        lines = []
        for did in (1, 2):
            port = self.ports.get(did, "")
            with self._conn_lock:
                req = self.conn_info[did].get("connected_requested")
                med = self.conn_info[did].get("medium", "disconnected")
            if not req or not port:
                lines.append(f"D{did}: NOT CONNECTED")
                continue
            with self.check_states[did].lock:
                rtl_cm = self.check_states[did].params.get("RTL_ALT")
            rtl_txt = f"{rtl_cm / 100.0:.1f} m ({rtl_cm:.0f} cm)" if rtl_cm is not None else "unknown (not read yet)"
            if not is_local_127_endpoint(port):
                lines.append(f"D{did} (REAL {med}): will send RTL — RTL_ALT = {rtl_txt}")
            else:
                lines.append(f"D{did} (sim): will send RTL — RTL_ALT = {rtl_txt}")
        return lines

    def get_conn_snapshot(self, did: int) -> dict:
        with self._conn_lock:
            info = dict(self.conn_info[did])
        d = self.drones[did].snapshot()
        now = time.monotonic()
        c191 = info.get("comp191_last_seen")
        info["comp191_present"] = (c191 is not None and (now - c191) <= 10.0)
        info["link_ok"] = d["link_ok"]
        info["link_age_s"] = d["link_age_s"]
        info["link_quality_pct"] = d["link_quality_pct"]
        info["sysid"] = d["sysid"]
        info["gps_fix"] = d["gps_fix"]
        info["satellites"] = d["satellites"]
        fixed_since = info.get("rtk_fixed_since")
        info["rtk_fixed_s"] = (now - fixed_since) if fixed_since is not None else 0.0
        bw = info.get("rtcm_byte_window")
        if bw is not None:
            while bw and (now - bw[0][0]) > 2.0:
                bw.popleft()
            info["rtcm_bps"] = sum(sz for _, sz in bw) / 2.0
        else:
            info["rtcm_bps"] = 0.0
        rbw = info.get("rx_byte_window")
        if rbw is not None:
            while rbw and (now - rbw[0][0]) > 2.0:
                rbw.popleft()
            info["rx_bps"] = sum(sz for _, sz in rbw) / 2.0
        else:
            info["rx_bps"] = 0.0
        ivs = list(info.get("hb_intervals") or ())
        info["hb_delay_ms"] = (max(ivs) * 1000.0) if ivs else None
        lrx = info.get("last_rx_mono")
        info["last_rx_age_s"] = (now - lrx) if lrx is not None else None
        return info

    def stop(self):
        self.running = False
        with self._conn_lock:
            for did in (1, 2):
                self._slot_generation[did] += 1
            conns = list(self.conns.values())
            self.conns.clear()
        for did in (1, 2):
            with self._mission_cond[did]:
                self._mission_cond[did].notify_all()
            with self._ack_cond[did]:
                self._ack_cond[did].notify_all()
            with self._param_cond[did]:
                self._param_cond[did].notify_all()
            with self._log_cond[did]:
                self._log_cond[did].notify_all()
        for conn in conns:
            try:
                conn.close()
            except Exception:
                pass

    def _run_drone(self, did: int, gen: int):
        from pymavlink import mavutil

        from pymavlink import mavutil
        M = mavutil.mavlink
        drone = self.drones[did]
        cst = self.check_states[did]
        expected_sysid = did

        while self.running and self._slot_generation.get(did) == gen:
            with self._conn_lock:
                port = self.ports[did]
                baud = self.bauds[did]
            if not port:
                return

            self.event_cb(f"D{did}", f"Connecting {port} @ {baud} (expecting sysid {expected_sysid})")
            self.logger.log_message(f"D{did}_LINK", f"Opening shared link {port} @ {baud}", drone_id=did)

            try:
                conn = mavutil.mavlink_connection(port, baud=baud, source_system=254,
                                                  source_component=M.MAV_COMP_ID_MISSIONPLANNER)
            except Exception as e:
                with self._conn_lock:
                    self.conn_info[did]["last_open_error"] = str(e)
                ok_w, rep = self._rate_limit_warn(f"open_err:{did}", 60.0)
                if ok_w:
                    rep_txt = f" (repeats: {rep})" if rep else ""
                    self.event_cb(f"D{did}_ERR", f"Cannot open {port}: {e} (retrying...){rep_txt}")
                    self.logger.log_message(f"D{did}_ERR", f"Cannot open {port}: {e}{rep_txt}", drone_id=did)
                time.sleep(1.5)
                continue

            with self._conn_lock:
                if self._slot_generation.get(did) != gen or not self.running:
                    try:
                        conn.close()
                    except Exception:
                        pass
                    return
                self.conns[did] = conn
                self.conn_info[did]["last_open_error"] = None

            asked_streams = False
            asked_params_at = 0.0
            was_link_ok = False
            last_hb_out = 0.0
            last_rx_any = time.monotonic()
            need_reopen = False

            while self.running and self._slot_generation.get(did) == gen and not need_reopen:
                now = time.monotonic()
                now_wall = time.time()
                # Change 3: Log warning if wall clock and monotonic clock drift > 1.0 s
                # Checked at most 1 Hz (never tight loop); logged once first, then <= once/min with repeats.
                if did == 1 and (now - self._last_drift_tick) >= 1.0:
                    self._last_drift_tick = now
                    drift = abs((now_wall - self._t0_wall) - (now - self._t0_mono))
                    if drift > 1.0:
                        ok_w, rep = self._rate_limit_warn("CLOCK_WARN", 60.0, now_mono=now)
                        if ok_w:
                            rep_txt = f" (repeats: {rep})" if rep else ""
                            msg = f"CLOCK DRIFT: wall vs monotonic diverged by {drift:.1f} s{rep_txt}"
                            self.event_cb("CLOCK_WARN", msg)
                            self.logger.log_message("CLOCK_WARN", msg)

                if now - last_hb_out >= 1.0:
                    last_hb_out = now
                    try:
                        with self.send_locks[did]:
                            conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    except Exception:
                        need_reopen = True
                        break

                if was_link_ok and not drone.is_link_ok(now):
                    was_link_ok = False
                    self.event_cb(f"D{did}_ALERT", "NO LINK (heartbeat timeout > 2 s)")
                    self.logger.log_message(f"D{did}_LINK", "NO LINK (> 2 s without heartbeat)", drone_id=did)
                    # Auto-reconnect on serial/TCP if link stays dead > 6 s
                    if (not port.lower().startswith("udp")) and (now - last_rx_any) > 6.0:
                        need_reopen = True
                        break

                if cst.sysid is not None and (now - asked_params_at) >= 3.0:
                    with cst.lock:
                        extra_p = ("FS_THR_ENABLE", "BATT_FS_LOW_ACT", "FS_GCS_ENABLE",
                                   "GPS_HDOP_GOOD", "FS_EKF_THRESH", "BATT_LOW_VOLT")
                        missing = [n for n in tuple(logic.PARAM_NAMES) + extra_p if n not in cst.params]
                    if missing:
                        asked_params_at = now
                        for name in missing:
                            self._send_param_read(conn, did, expected_sysid, name)

                try:
                    msg = conn.recv_match(blocking=True, timeout=0.05)
                except Exception as e:
                    if self.running and self._slot_generation.get(did) == gen:
                        ok_w, rep = self._rate_limit_warn(f"link_err:{did}", 60.0)
                        if ok_w:
                            rep_txt = f" (repeats: {rep})" if rep else ""
                            self.event_cb(f"D{did}_ERR", f"Link error ({e}) — reconnecting...{rep_txt}")
                        need_reopen = True
                    time.sleep(1.0)
                    break
                if msg is None:
                    continue
                last_rx_any = time.monotonic()
                mtype = msg.get_type()
                if mtype == "BAD_DATA":
                    continue
                # Track HM30 link health: rx bytes/s, packet seq drops, heartbeat jitter
                try:
                    raw_len = len(msg.get_msgbuf() or b"")
                except Exception:
                    raw_len = 24
                m_hdr = getattr(msg, "_header", None)
                m_seq = getattr(m_hdr, "seq", None) if m_hdr is not None else None
                with self._conn_lock:
                    ci = self.conn_info[did]
                    ci["last_rx_mono"] = last_rx_any
                    ci["rx_byte_window"].append((last_rx_any, raw_len))
                    if m_seq is not None:
                        s_key = (msg.get_srcSystem(), msg.get_srcComponent())
                        prev_seq = ci["last_seq_by_src"].get(s_key)
                        if prev_seq is not None:
                            gap = (m_seq - prev_seq - 1) & 0xFF
                            if 0 < gap < 128:
                                ci["msg_lost_count"] += gap
                        ci["last_seq_by_src"][s_key] = m_seq

                src_sys = msg.get_srcSystem()
                src_comp = msg.get_srcComponent()

                # Ignore GCS heartbeats
                if mtype == "HEARTBEAT" and msg.type == M.MAV_TYPE_GCS:
                    continue

                # System ID verification & swapped-cable auto-routing
                if mtype == "HEARTBEAT" and src_comp == 1:
                    if msg.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                        err = f"Not ArduCopter (autopilot={msg.autopilot})"
                        with self._conn_lock:
                            self.conn_info[did]["identity_error"] = err
                        with cst.lock:
                            cst.identity_error = err
                        ok_w, rep = self._rate_limit_warn(f"non_arducopter:{did}", 60.0)
                        if ok_w:
                            self.event_cb(f"D{did}_ERR", f"{err}{f' (repeats: {rep})' if rep else ''}")
                        continue
                    if src_sys not in (1, 2):
                        err = f"Unknown sysid {src_sys} (expected 1 or 2)"
                        with self._conn_lock:
                            self.conn_info[did]["seen_sysid"] = src_sys
                            self.conn_info[did]["identity_error"] = err
                        with cst.lock:
                            cst.identity_error = err
                        ok_w, rep = self._rate_limit_warn(f"unknown_sysid:{did}", 60.0)
                        if ok_w:
                            self.event_cb(f"D{did}_ERR", f"{err}{f' (repeats: {rep})' if rep else ''}")
                        continue
                    other = 2 if did == 1 else 1
                    with self._conn_lock:
                        if self._slot_generation.get(did) != gen:
                            return
                        self.conn_info[did]["seen_sysid"] = src_sys
                        other_sys = self.conn_info[other].get("seen_sysid")
                        other_req = self.conn_info[other].get("connected_requested")
                        if other_req and other_sys == src_sys:
                            dup_err = f"DUPLICATE sysid {src_sys} on both ports!"
                            self.conn_info[did]["identity_error"] = dup_err
                            self.conn_info[other]["identity_error"] = dup_err
                            with self.check_states[did].lock:
                                self.check_states[did].identity_error = dup_err
                            with self.check_states[other].lock:
                                self.check_states[other].identity_error = dup_err
                            ok_w, rep = self._rate_limit_warn(f"dup_sysid:{src_sys}", 60.0)
                            if ok_w:
                                self.event_cb("SYSID_ERR", f"{dup_err}{f' (repeats: {rep})' if rep else ''}")
                            continue
                        elif src_sys != expected_sysid:
                            # Swapped cable: route port/baud into matching sysid slot
                            p_cur, b_cur = self.ports[did], self.bauds[did]
                            p_oth, b_oth = self.ports[other], self.bauds[other]
                            if p_cur != p_oth:
                                p1_new = p_oth if did == 1 else p_cur
                                b1_new = b_oth if did == 1 else b_cur
                                p2_new = p_cur if did == 1 else p_oth
                                b2_new = b_cur if did == 1 else b_oth
                                self.ports[1], self.ports[2] = p1_new, p2_new
                                self.bauds[1], self.bauds[2] = b1_new, b2_new
                                # Invalidate BOTH current slot threads synchronously so the peer
                                # thread cannot also trigger a reverse swap!
                                self._slot_generation[1] += 1
                                self._slot_generation[2] += 1
                                self.event_cb("SWAP", f"Cables swapped — routing {p_cur} (sysid {src_sys}) -> D{src_sys}")
                                self.logger.log_message("SWAP", f"Routed {p_cur} sysid {src_sys} -> D{src_sys}", drone_id=src_sys)
                                threading.Thread(
                                    target=self._apply_swapped_ports,
                                    args=(p1_new, b1_new, p2_new, b2_new,
                                          bool(self.conn_info[1]["connected_requested"] or True),
                                          bool(self.conn_info[2]["connected_requested"] or other_req)),
                                    daemon=True,
                                ).start()
                                return
                        else:
                            self.conn_info[did]["identity_error"] = None
                            with cst.lock:
                                cst.identity_error = None

                if src_sys != expected_sysid:
                    with cst.lock:
                        cst.wrong_sysid = src_sys
                    with drone.lock:
                        if drone.wrong_sysid_seen != src_sys:
                            drone.wrong_sysid_seen = src_sys
                            msg_err = f"Ignoring unexpected sysid {src_sys} (expected {expected_sysid})"
                            self.event_cb(f"D{did}_ERR", msg_err)
                            self.logger.log_message(f"D{did}_ERR", msg_err, drone_id=did)
                    continue

                if src_comp == cc.MAV_COMP_ONBOARD_COMPUTER:
                    with self._conn_lock:
                        self.conn_info[did]["comp191_last_seen"] = time.monotonic()

                # Route COMMAND_ACK from onboard computer (comp 191) to ACK queue too
                if mtype == "COMMAND_ACK" and src_comp == cc.MAV_COMP_ONBOARD_COMPUTER:
                    cmd_id, result = int(msg.command), int(msg.result)
                    rname = cc.MAV_RESULT_NAMES.get(result, f"CODE_{result}")
                    self.logger.log_message(f"D{did}_ACK191", f"cmd={cmd_id} result={rname}",
                                            drone_id=did, raw_type="COMMAND_ACK")
                    with self._ack_cond[did]:
                        self._ack_boxes[did].append((time.monotonic(), cmd_id, result))
                        self._ack_cond[did].notify_all()
                    continue

                # Route STATUSTEXT from both autopilot (1) and Jetson onboard computer (191)
                if mtype == "STATUSTEXT":
                    if src_comp in (1, cc.MAV_COMP_ONBOARD_COMPUTER):
                        raw_text = msg.text if isinstance(msg.text, str) else msg.text.decode("utf-8", "replace")
                        txt = raw_text.strip("\x00 ").strip()
                        if src_comp == 1 and not txt.startswith("NIDAR "):
                            with self._service_lock[did]:
                                sd = self.service_data[did]
                                sd["statustexts"].append((time.strftime("%H:%M:%S"), txt))
                                sd["statustexts_mono"].append((time.monotonic(), txt))
                                tl = txt.lower()
                                if "prearm" in tl or "arm:" in tl or "check" in tl:
                                    sd["prearm_messages"].append(txt)
                                if any(k in tl for k in ("calibrat", "place vehicle", "compass", "accel", "gyro", "baro", "success", "failed")):
                                    sd["last_cal_text"] = txt
                                if "reboot" in tl or "restart" in tl:
                                    sd["reboot_needed"] = True
                        if not cc.is_hidden_statustext(txt):
                            cc.handle_nidar_statustext(
                                drone, self.survivors, self.logger, self.event_cb,
                                self.on_first_takeoff, txt, severity=getattr(msg, "severity", None),
                            )
                            self._mirror_statustext_to_check(did, cst, txt)
                    continue

                if src_comp != 1:
                    continue

                if mtype in ("MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK",
                             "MISSION_COUNT", "MISSION_ITEM_INT"):
                    with self._mission_cond[did]:
                        self._mission_boxes[did][mtype].append(msg)
                        self._mission_cond[did].notify_all()
                    continue

                now = time.monotonic()
                now_wall = time.time()
                changed = False
                if mtype == "HEARTBEAT":
                    if msg.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                        continue
                    with self._service_lock[did]:
                        self.service_data[did]["msg_ts"]["heartbeat"] = now
                    was_ok = drone.is_link_ok(now)
                    disarmed_now = False
                    with drone.lock:
                        drone.last_heartbeat = now
                        drone.hb_times.append(now)
                        drone.sysid = src_sys
                        drone.mode_num = int(msg.custom_mode)
                        drone.mode = cc.ARDUPILOT_MODES.get(drone.mode_num, f"MODE_{drone.mode_num}")
                        new_armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                        if drone.armed is True and new_armed is False:
                            self.arm_origin[did] = None
                        elif (drone.armed is False or drone.armed is None) and new_armed is True:
                            if self.arm_origin.get(did) is None:
                                self.arm_origin[did] = "pilot"
                        if drone.armed is True and new_armed is False and drone.had_flight:
                            if drone.finished_at is None:
                                drone.finished_at = now_wall
                            drone.raw_state = "LANDED"
                            disarmed_now = True
                        drone.armed = new_armed
                        conn.target_system = src_sys
                        conn.target_component = 1
                    if disarmed_now:
                        self._on_drone_disarmed(did)
                    with cst.lock:
                        cst.last_heartbeat = now
                        cst.sysid = src_sys
                        cst.wrong_sysid = None
                    if not was_ok:
                        was_link_ok = True
                        self.event_cb(f"D{did}", f"LINK OK (sysid {src_sys})")
                        self.logger.log_message(f"D{did}_LINK", f"LINK OK (sysid {src_sys})", drone_id=did)
                    with self._conn_lock:
                        ci = self.conn_info[did]
                        if ci["last_hb_rx_mono"] is not None:
                            ci["hb_intervals"].append(now - ci["last_hb_rx_mono"])
                        ci["last_hb_rx_mono"] = now
                    if not asked_streams:
                        asked_streams = True
                        self._request_streams(conn, did, src_sys, M)
                        self.refresh_params(did)
                        asked_params_at = now
                    changed = True

                elif mtype == "AUTOPILOT_VERSION":
                    v = int(getattr(msg, "flight_sw_version", 0) or 0)
                    maj, min_, pat = (v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF
                    fw = f"ArduCopter {maj}.{min_}.{pat}" if v else "ArduCopter"
                    with self._conn_lock:
                        self.conn_info[did]["firmware_version"] = fw

                elif mtype == "GLOBAL_POSITION_INT":
                    lat, lon = msg.lat / 1e7, msg.lon / 1e7
                    rel_alt = msg.relative_alt / 1000.0
                    vx, vy, vz = msg.vx / 100.0, msg.vy / 100.0, msg.vz / 100.0
                    took_off_now = False
                    with self._service_lock[did]:
                        self.service_data[did]["msg_ts"]["position"] = now
                    with drone.lock:
                        drone.lat, drone.lon, drone.rel_alt_m = lat, lon, rel_alt
                        if drone.max_alt_m is None or rel_alt > drone.max_alt_m:
                            drone.max_alt_m = rel_alt
                        drone.vx, drone.vy, drone.vz = vx, vy, vz
                        drone.speed_h = math.hypot(vx, vy)
                        drone.climb_rate = -vz
                        if not drone.trail or cc.geo_dist_m(drone.trail[-1], (lat, lon)) >= 0.5:
                            drone.trail.append((lat, lon))
                        if drone.armed and rel_alt > 1.0:
                            drone.had_flight = True
                            if drone.took_off_at is None:
                                drone.took_off_at = now_wall
                                took_off_now = True
                    if took_off_now:
                        self.on_first_takeoff(now_wall, did)
                    self._check_proximity()
                    changed = True

                elif mtype == "VFR_HUD":
                    with drone.lock:
                        drone.speed_h = float(msg.groundspeed)
                        drone.climb_rate = float(msg.climb)
                        drone.heading_deg = float(msg.heading)
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["vfr_hud"] = now
                        sd["throttle_pct"] = int(getattr(msg, "throttle", 0))
                    changed = True

                elif mtype == "ATTITUDE":
                    with drone.lock:
                        drone.roll_deg = math.degrees(msg.roll)
                        drone.pitch_deg = math.degrees(msg.pitch)
                        drone.heading_deg = (math.degrees(msg.yaw) + 360.0) % 360.0
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["attitude"] = now
                        sd["yaw_rate_dps"] = math.degrees(float(getattr(msg, "yawspeed", 0.0)))
                    changed = True

                elif mtype == "SYS_STATUS":
                    with drone.lock:
                        is_armed_now = bool(drone.armed)
                        if msg.battery_remaining >= 0:
                            bp = int(msg.battery_remaining)
                            drone.battery_pct = bp
                            if drone.min_battery_pct is None or bp < drone.min_battery_pct:
                                drone.min_battery_pct = bp
                        if msg.voltage_battery != 65535:
                            drone.battery_v = msg.voltage_battery / 1000.0
                        if msg.current_battery != -1:
                            drone.battery_a = msg.current_battery / 100.0
                        batt_v_now = drone.battery_v
                        batt_a_now = drone.battery_a
                    with cst.lock:
                        if msg.battery_remaining >= 0:
                            cst.battery_pct = int(msg.battery_remaining)
                        if msg.voltage_battery != 65535:
                            cst.battery_v = msg.voltage_battery / 1000.0
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["sys_status"] = now
                        sd["msg_ts"]["battery"] = now
                        sd["sensors_present"] = int(getattr(msg, "onboard_control_sensors_present", 0))
                        sd["sensors_enabled"] = int(getattr(msg, "onboard_control_sensors_enabled", 0))
                        sd["sensors_health"] = int(getattr(msg, "onboard_control_sensors_health", 0))
                        # Clear stale pre-arm messages when SYS_STATUS pre-arm bit (1<<28) is healthy
                        if (sd["sensors_enabled"] & (1 << 28)) and (sd["sensors_health"] & (1 << 28)):
                            sd["prearm_messages"].clear()
                        if is_armed_now and batt_v_now is not None:
                            if sd["min_voltage_v"] is None or batt_v_now < sd["min_voltage_v"]:
                                sd["min_voltage_v"] = batt_v_now
                        elif not is_armed_now:
                            sd["min_voltage_v"] = None
                        if batt_a_now is not None:
                            sd["current_window"].append((now, float(batt_a_now)))
                    changed = True

                elif mtype == "VIBRATION":
                    with drone.lock:
                        is_armed_v = bool(drone.armed)
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["vibration"] = now
                        clips = (int(msg.clipping_0), int(msg.clipping_1), int(msg.clipping_2))
                        sd["vibration"] = (
                            float(msg.vibration_x), float(msg.vibration_y), float(msg.vibration_z),
                            *clips,
                        )
                        if not is_armed_v or sd["baseline_clips"] is None:
                            sd["baseline_clips"] = clips

                elif mtype == "RAW_IMU":
                    with self._service_lock[did]:
                        self.service_data[did]["imu"] = (
                            int(msg.xacc), int(msg.yacc), int(msg.zacc),
                            int(msg.xgyro), int(msg.ygyro), int(msg.zgyro),
                            int(msg.xmag), int(msg.ymag), int(msg.zmag),
                        )

                elif mtype == "EKF_STATUS_REPORT":
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["ekf"] = now
                        sd["ekf_flags"] = int(msg.flags)
                        sd["ekf_vel_var"] = float(msg.velocity_variance)
                        sd["ekf_pos_var"] = float(msg.pos_horiz_variance)
                        sd["ekf_compass_var"] = float(msg.compass_variance)

                elif mtype == "RANGEFINDER":
                    pass  # Lidar removed (Part A1)

                elif mtype == "RC_CHANNELS":
                    chans = [int(getattr(msg, f"chan{i}_raw", 0)) for i in range(1, 17)]
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["rc"] = now
                        sd["rc_channels"] = chans

                elif mtype == "SERVO_OUTPUT_RAW":
                    servos = [int(getattr(msg, f"servo{i}_raw", 0)) for i in range(1, 17)]
                    with drone.lock:
                        roll_d = float(drone.roll_deg or 0.0)
                        pitch_d = float(drone.pitch_deg or 0.0)
                        armed_s = bool(drone.armed)
                    with cst.lock:
                        params_s = dict(cst.params)
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["servo"] = now
                        sd["servo_outputs"] = servos
                        from gcs import flight_logic as fl
                        mchs = fl.find_motor_channels(params_s)
                        if armed_s and len(mchs) >= 2:
                            mvals = [servos[ch - 1] for ch in mchs if 0 <= ch - 1 < len(servos)]
                            if len(mvals) >= 2:
                                sp = float(max(mvals) - min(mvals))
                                sd["motor_spread_window"].append((now, sp))
                                steady = (
                                    abs(roll_d) < fl.STEADY_ATT_DEG
                                    and abs(pitch_d) < fl.STEADY_ATT_DEG
                                    and abs(float(sd["yaw_rate_dps"] or 0.0)) < fl.STEADY_YAW_DPS
                                )
                                avg_sp = sum(v for t, v in sd["motor_spread_window"] if (now - t) <= 5.0) / max(
                                    1, sum(1 for t, _ in sd["motor_spread_window"] if (now - t) <= 5.0)
                                )
                                if steady and avg_sp > fl.MOTOR_IMBALANCE_US:
                                    if sd["imbalance_since"] is None:
                                        sd["imbalance_since"] = now
                                else:
                                    sd["imbalance_since"] = None
                        else:
                            sd["imbalance_since"] = None

                elif mtype == "WIND":
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["wind"] = now
                        sd["wind_dir_deg"] = float(msg.direction) % 360.0
                        sd["wind_speed_ms"] = float(msg.speed)

                elif mtype == "LOG_ENTRY":
                    with self._log_cond[did]:
                        self._log_boxes[did].append((
                            int(msg.id), int(msg.num_logs), int(msg.last_log_num),
                            int(msg.time_utc), int(msg.size),
                        ))
                        self._log_cond[did].notify_all()

                elif mtype == "LOG_DATA":
                    data_bytes = bytes(msg.data[:int(msg.count)])
                    with self._log_cond[did]:
                        self._log_data_boxes[did].append((int(msg.id), int(msg.ofs), data_bytes))
                        self._log_cond[did].notify_all()

                elif mtype == "BATTERY_STATUS":
                    with drone.lock:
                        if msg.battery_remaining >= 0:
                            bp = int(msg.battery_remaining)
                            drone.battery_pct = bp
                            if drone.min_battery_pct is None or bp < drone.min_battery_pct:
                                drone.min_battery_pct = bp
                        if msg.current_battery != -1:
                            drone.battery_a = msg.current_battery / 100.0
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["battery"] = now
                        volts = [int(v) for v in (getattr(msg, "voltages", ()) or ()) if 0 < int(v) < 65535]
                        if volts:
                            sd["cell_voltages"] = volts
                        mc = int(getattr(msg, "current_consumed", -1))
                        if mc >= 0:
                            sd["mah_used"] = float(mc)
                    changed = True

                elif mtype == "GPS_RAW_INT":
                    fix_num = int(msg.fix_type)
                    sats = int(msg.satellites_visible)
                    eph_raw = int(getattr(msg, "eph", 65535))
                    eph_m = (eph_raw / 100.0) if (0 < eph_raw < 65535) else None
                    with self._service_lock[did]:
                        self.service_data[did]["msg_ts"]["gps_raw"] = now
                        self.service_data[did]["hdop"] = eph_m
                    with drone.lock:
                        drone.gps_fix_num = fix_num
                        drone.gps_fix = cc.GPS_FIX_TYPES.get(fix_num, f"FIX_{fix_num}")
                        if sats != 255:
                            drone.satellites = sats
                    with cst.lock:
                        cst.gps_fix = fix_num
                        if sats != 255:
                            cst.satellites = sats
                    with self._conn_lock:
                        self.conn_info[did]["gps_eph_m"] = eph_m
                        if fix_num == 6:
                            if self.conn_info[did]["rtk_fixed_since"] is None:
                                self.conn_info[did]["rtk_fixed_since"] = time.monotonic()
                        else:
                            self.conn_info[did]["rtk_fixed_since"] = None
                    changed = True

                elif mtype == "PARAM_VALUE":
                    pid = (msg.param_id if isinstance(msg.param_id, str)
                           else msg.param_id.decode("ascii", "ignore")).strip("\x00 ")
                    pval = float(msg.param_value)
                    ptype = int(getattr(msg, "param_type", 9))
                    pcnt = int(getattr(msg, "param_count", 0))
                    with cst.lock:
                        cst.params[pid] = pval
                    with self._service_lock[did]:
                        self.service_data[did]["param_types"][pid] = ptype
                        self.service_data[did]["param_rx_seq"][pid] = (
                            self.service_data[did]["param_rx_seq"].get(pid, 0) + 1
                        )
                        if pcnt > self.service_data[did]["param_total_count"]:
                            self.service_data[did]["param_total_count"] = pcnt
                    with self._param_cond[did]:
                        self._param_cond[did].notify_all()

                elif mtype == "MISSION_CURRENT":
                    with drone.lock:
                        seq = int(msg.seq)
                        drone.current_wp = seq
                        if drone.raw_state == "SEARCH":
                            if drone.max_wp_seq is None or seq > drone.max_wp_seq:
                                drone.max_wp_seq = seq
                    changed = True

                elif mtype == "EXTENDED_SYS_STATE":
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["landed_state"] = now
                        sd["landed_state"] = int(getattr(msg, "landed_state", 0))

                elif mtype == "HOME_POSITION":
                    la, lo = msg.latitude / 1e7, msg.longitude / 1e7
                    with drone.lock:
                        drone.home_lat = la
                        drone.home_lon = lo
                    with self._service_lock[did]:
                        sd = self.service_data[did]
                        sd["msg_ts"]["home"] = now
                        sd["home_lat"] = la
                        sd["home_lon"] = lo
                    changed = True

                elif mtype == "COMMAND_ACK":
                    cmd_id, result = int(msg.command), int(msg.result)
                    rname = cc.MAV_RESULT_NAMES.get(result, f"CODE_{result}")
                    self.logger.log_message(f"D{did}_ACK", f"cmd={cmd_id} result={rname}",
                                            drone_id=did, raw_type="COMMAND_ACK")
                    with self._ack_cond[did]:
                        self._ack_boxes[did].append((now, cmd_id, result))
                        self._ack_cond[did].notify_all()

                if changed:
                    self.logger.log_telemetry(did, drone.snapshot())

            with self._conn_lock:
                if self.conns.get(did) is conn:
                    self.conns.pop(did, None)
            try:
                conn.close()
            except Exception:
                pass
            if need_reopen and self.running and self._slot_generation.get(did) == gen:
                time.sleep(1.0)

    def _apply_swapped_ports(self, p1, b1, p2, b2, req1, req2):
        self.disconnect_drone(1, quiet=True)
        self.disconnect_drone(2, quiet=True)
        if req1 and p1:
            self.connect_drone(1, p1, b1)
        if req2 and p2:
            self.connect_drone(2, p2, b2)

    def _mirror_statustext_to_check(self, did: int, cst: logic.DroneCheckState, txt: str):
        if not txt.startswith("NIDAR "):
            return
        body = txt[6:].strip()
        if body == "search started" or body.startswith("search started "):
            self.search_started[did].set()
        if body.startswith("pad wait") or body == "all kits dropped, waiting for pad":
            self._on_drone_pad_wait(did)
        with cst.lock:
            if body.startswith("plan ok:"):
                cst.plan_ok, cst.plan_info = True, body[8:].strip()
            elif body in (
                "plan is not a NIDAR search plan",
                "no fence on the Pixhawk",
                "fence is switched off",
                "could not read the fence settings",
                "plan could not be read again",
                "no plan was loaded, watching only",
            ) or body.startswith(("FENCE_ALT_MAX is too low", "FENCE_RADIUS is too small")):
                cst.plan_ok, cst.plan_info = False, body
            elif body == "bays closed":
                cst.bays_closed = True
            elif body in ("servo outputs refused, no delivery", "servo outputs not ready, no delivery"):
                cst.bays_closed = False
            elif body == "NO CAMERA PICTURES":
                cst.camera_alert = True
            pl = logic.parse_nidar_plan_body(body)
            if pl is not None:
                cst.plan_ok = pl["has_plan"]
                cst.plan_wp_count = pl["wp_count"]
                cst.plan_alt_m = pl["alt_m"]
                cst.plan_csum = pl["csum"]
                if pl["bays_closed"] is not None:
                    cst.bays_closed = pl["bays_closed"]
                if pl["has_plan"]:
                    cst.plan_info = f"{pl['wp_count']} pts, {pl['alt_m']:.0f} m, #{pl['csum']}"
            st_info = cc.parse_nidar_status_body(body)
            if st_info is not None:
                fps = st_info["fps"]
                cst.cam_fps, cst.last_st_time = fps, time.monotonic()
                if fps > 0.0:
                    cst.camera_alert = False
                if st_info["state"] == "PAD_WAIT":
                    self._on_drone_pad_wait(did)

    def _request_streams(self, conn, did: int, sysid: int, M):
        # Per-drone 57600 HM30 link stream rates: keep position 5 Hz, landed_state 2 Hz,
        # attitude 3 Hz, vfr_hud 2 Hz, wind/battery_status 0.5 Hz, others 1 Hz.
        for msg_id, hz in ((30, 3), (33, 5), (24, 1), (1, 1), (42, 1), (74, 2), (242, 0.2),
                           (65, 1), (36, 1), (241, 1), (193, 1), (245, 2), (147, 0.5), (168, 0.5)):
            try:
                with self.send_locks[did]:
                    conn.mav.command_long_send(
                        sysid, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                        msg_id, 1e6 / hz, 0, 0, 0, 0, 0,
                    )
            except Exception:
                pass
        # Request AUTOPILOT_VERSION (148) for firmware version display on CONNECT
        try:
            with self.send_locks[did]:
                conn.mav.command_long_send(sysid, 1, 512, 0, 148, 0, 0, 0, 0, 0, 0)
        except Exception:
            pass

    def _send_param_read(self, conn, did: int, sysid: int, name: str):
        try:
            with self.send_locks[did]:
                conn.mav.param_request_read_send(sysid, 1, name.encode("ascii"), -1)
        except Exception:
            pass

    def refresh_params(self, drone_id=None):
        targets = (drone_id,) if drone_id else (1, 2)
        for did in targets:
            conn = self.conns.get(did)
            if conn is None:
                continue
            for name in tuple(logic.PARAM_NAMES) + (
                "FS_THR_ENABLE", "BATT_FS_LOW_ACT", "FS_GCS_ENABLE",
                "GPS_HDOP_GOOD", "FS_EKF_THRESH", "BATT_LOW_VOLT",
            ):
                self._send_param_read(conn, did, did, name)

    # ------------------------------------------------------------------ Stage 3 SERVICE Helpers
    def request_all_params(self, did: int) -> bool:
        """Send PARAM_REQUEST_LIST over the single shared connection."""
        conn = self.conns.get(did)
        if conn is None:
            return False
        try:
            with self.send_locks[did]:
                conn.mav.param_request_list_send(did, 1)
            return True
        except Exception:
            return False

    def set_param_verified(self, did: int, name: str, value: float, timeout: float = 2.0):
        """Write ONE parameter via PARAM_SET, read back PARAM_VALUE, and compare.

        Returns (ok: bool, readback_or_None, message: str).
        No reply -> 'NO REPLY', NEVER 'OK'. Never wipes existing cached value!
        """
        conn = self.conns.get(did)
        if conn is None or not self.drones[did].is_link_ok():
            return False, None, "NO LINK"
        with self._service_lock[did]:
            ptype = self.service_data[did]["param_types"].get(name, 9)
            start_seq = self.service_data[did]["param_rx_seq"].get(name, 0)
        cst = self.check_states[did]
        try:
            with self.send_locks[did]:
                conn.mav.param_set_send(did, 1, name.encode("ascii"), float(value), ptype)
        except Exception as e:
            return False, None, f"SEND ERR: {e}"

        deadline = time.monotonic() + timeout
        got = None
        with self._param_cond[did]:
            while time.monotonic() < deadline:
                with self._service_lock[did]:
                    cur_seq = self.service_data[did]["param_rx_seq"].get(name, 0)
                if cur_seq > start_seq:
                    with cst.lock:
                        got = cst.params.get(name)
                    break
                rem = deadline - time.monotonic()
                if rem <= 0:
                    break
                self._param_cond[did].wait(timeout=min(0.15, rem))

        if got is None:
            # Explicit read-back retry once
            self._send_param_read(conn, did, did, name)
            deadline2 = time.monotonic() + min(1.0, max(0.05, timeout))
            with self._param_cond[did]:
                while time.monotonic() < deadline2:
                    with self._service_lock[did]:
                        cur_seq = self.service_data[did]["param_rx_seq"].get(name, 0)
                    if cur_seq > start_seq:
                        with cst.lock:
                            got = cst.params.get(name)
                        break
                    rem = deadline2 - time.monotonic()
                    if rem <= 0:
                        break
                    self._param_cond[did].wait(timeout=min(0.15, rem))

        if got is None:
            self.logger.log_command("PARAM_SET", did, "NO_REPLY", f"{name}={value}")
            return False, None, "NO REPLY"

        tol = max(1e-3, abs(float(value)) * 1e-4)
        if abs(got - float(value)) <= tol:
            self.logger.log_command("PARAM_SET", did, "OK", f"{name}={got}")
            return True, got, f"OK ({name}={got:g})"
        self.logger.log_command("PARAM_SET", did, "MISMATCH", f"{name}: wanted {value}, got {got}")
        return False, got, f"MISMATCH: wrote {value:g}, read back {got:g}"

    def send_command_long_ack(self, did: int, cmd_id: int, p1=0, p2=0, p3=0, p4=0,
                              p5=0, p6=0, p7=0, timeout: float = 2.0, target_comp: int = 1):
        """Send COMMAND_LONG and wait for COMMAND_ACK. Returns (ok, result_int_or_None, msg)."""
        if did not in self.conns or not self.drones[did].is_link_ok():
            return False, None, "NO LINK"
        self.clear_acks(did, cmd_id)
        if not self.send_command_long(did, cmd_id, p1, p2, p3, p4, p5, p6, p7, target_comp=target_comp):
            return False, None, "SEND ERR"
        res = self.wait_ack(did, cmd_id, timeout)
        if res is None:
            self.logger.log_command(f"SVC_CMD_{cmd_id}", did, "NO_REPLY", "")
            return False, None, "NO REPLY"
        rname = cc.MAV_RESULT_NAMES.get(res, f"CODE_{res}")
        self.logger.log_command(f"SVC_CMD_{cmd_id}", did, rname, f"p1={p1}")
        return (res == 0), res, rname

    def request_log_list(self, did: int, timeout: float = 4.0):
        """Fetch onboard DataFlash log list (LOG_REQUEST_LIST -> LOG_ENTRY)."""
        conn = self.conns.get(did)
        if conn is None or not self.drones[did].is_link_ok():
            return False, [], "NO LINK"
        with self._log_cond[did]:
            self._log_boxes[did].clear()
        try:
            with self.send_locks[did]:
                conn.mav.log_request_list_send(did, 1, 0, 0xFFFF)
        except Exception as e:
            return False, [], f"SEND ERR: {e}"
        entries = {}
        expected_total = None
        deadline = time.monotonic() + timeout
        with self._log_cond[did]:
            while time.monotonic() < deadline:
                while self._log_boxes[did]:
                    lid, num_logs, last_num, t_utc, size = self._log_boxes[did].popleft()
                    expected_total = num_logs
                    entries[lid] = {"id": lid, "num_logs": num_logs, "time_utc": t_utc, "size": size}
                if expected_total is not None and (expected_total == 0 or len(entries) >= expected_total):
                    break
                rem = deadline - time.monotonic()
                if rem <= 0:
                    break
                self._log_cond[did].wait(timeout=min(0.15, rem))
        if not entries and expected_total is None:
            return False, [], "NO REPLY"
        return True, [entries[k] for k in sorted(entries)], f"{len(entries)} log(s)"

    def download_log_file(self, did: int, log_id: int, size_bytes: int, dest_path: str,
                          progress_cb=None, timeout: float = 12.0):
        """Download one DataFlash log via LOG_REQUEST_DATA -> LOG_DATA."""
        conn = self.conns.get(did)
        if conn is None or not self.drones[did].is_link_ok():
            return False, "NO LINK"
        with self._log_cond[did]:
            self._log_data_boxes[did].clear()
        buf = bytearray()
        ofs = 0
        total = max(1, int(size_bytes))
        while ofs < size_bytes or size_bytes == 0:
            chunk = min(4096, size_bytes - ofs) if size_bytes > 0 else 90
            try:
                with self.send_locks[did]:
                    conn.mav.log_request_data_send(did, 1, int(log_id), ofs, chunk)
            except Exception as e:
                return False, f"SEND ERR: {e}"
            got_any = False
            deadline = time.monotonic() + min(3.0, timeout)
            with self._log_cond[did]:
                while time.monotonic() < deadline:
                    while self._log_data_boxes[did]:
                        lid, d_ofs, data_bytes = self._log_data_boxes[did].popleft()
                        if lid != int(log_id):
                            continue
                        got_any = True
                        if d_ofs == len(buf):
                            buf.extend(data_bytes)
                        elif d_ofs > len(buf):
                            buf.extend(b"\x00" * (d_ofs - len(buf)) + data_bytes)
                        else:
                            end = d_ofs + len(data_bytes)
                            if end > len(buf):
                                buf.extend(b"\x00" * (end - len(buf)))
                            buf[d_ofs:end] = data_bytes
                        if len(data_bytes) < 90:
                            # End of log reached
                            size_bytes = len(buf)
                    if size_bytes > 0 and len(buf) >= size_bytes:
                        break
                    if got_any and len(buf) >= ofs + chunk:
                        break
                    rem = deadline - time.monotonic()
                    if rem <= 0:
                        break
                    self._log_cond[did].wait(timeout=min(0.1, rem))
            if not got_any:
                return False, "NO REPLY"
            ofs = len(buf)
            if progress_cb:
                progress_cb(min(100, int(100 * ofs / total)))
            if size_bytes > 0 and ofs >= size_bytes:
                break
        with open(dest_path, "wb") as fh:
            fh.write(buf)
        self.logger.log_command("LOG_DOWNLOAD", did, "OK", f"id={log_id} bytes={len(buf)}")
        return True, f"Saved {len(buf)} bytes to {dest_path}"

    def service_snapshot(self, did: int) -> dict:
        d = self.drones[did].snapshot()
        cst = self.check_states[did].snapshot()
        conn = self.get_conn_snapshot(did)
        with self._service_lock[did]:
            sd = self.service_data[did]
            snap = {
                "drone_id": did,
                "telemetry": d,
                "check": cst,
                "conn": conn,
                "params": cst["params"],
                "param_total_count": sd["param_total_count"],
                "sensors_present": sd["sensors_present"],
                "sensors_enabled": sd["sensors_enabled"],
                "sensors_health": sd["sensors_health"],
                "vibration": sd["vibration"],
                "imu": sd["imu"],
                "ekf_flags": sd["ekf_flags"],
                "ekf_vel_var": sd["ekf_vel_var"],
                "ekf_pos_var": sd["ekf_pos_var"],
                "ekf_compass_var": sd["ekf_compass_var"],
                "rangefinder_m": sd["rangefinder_m"],
                "rangefinder_v": sd["rangefinder_v"],
                "rc_channels": list(sd["rc_channels"]),
                "servo_outputs": list(sd["servo_outputs"]),
                "statustexts": list(sd["statustexts"]),
                "statustexts_mono": list(sd["statustexts_mono"]),
                "prearm_messages": list(sd["prearm_messages"]),
                "last_cal_text": sd["last_cal_text"],
                "reboot_needed": sd["reboot_needed"],
                "conn_epoch": sd["conn_epoch"],
                "landed_state": sd["landed_state"],
                "msg_ts": dict(sd["msg_ts"]),
                "hdop": sd["hdop"],
                "throttle_pct": sd["throttle_pct"],
                "yaw_rate_dps": sd["yaw_rate_dps"],
                "home_lat": sd["home_lat"], "home_lon": sd["home_lon"],
                "wind_speed_ms": sd["wind_speed_ms"], "wind_dir_deg": sd["wind_dir_deg"],
                "cell_voltages": list(sd["cell_voltages"]),
                "mah_used": sd["mah_used"],
                "min_voltage_v": sd["min_voltage_v"],
                "baseline_clips": sd["baseline_clips"],
                "avg_current_a": (
                    sum(a for t, a in sd["current_window"] if (time.monotonic() - t) <= 6.0) /
                    max(1, sum(1 for t, _ in sd["current_window"] if (time.monotonic() - t) <= 6.0))
                ) if sd["current_window"] else None,
                "avg_motor_spread_us": (
                    sum(v for t, v in sd["motor_spread_window"] if (time.monotonic() - t) <= 5.0) /
                    max(1, sum(1 for t, _ in sd["motor_spread_window"] if (time.monotonic() - t) <= 5.0))
                ) if sd["motor_spread_window"] else None,
                "imbalance_dur_s": (time.monotonic() - sd["imbalance_since"]) if sd["imbalance_since"] else 0.0,
            }
        return snap

    def run_prearm_checks(self, did: int) -> tuple:
        """Send MAV_CMD_RUN_PREARM_CHECKS (401) on the single shared connection."""
        with self._service_lock[did]:
            self.service_data[did]["prearm_messages"].clear()
        return self.send_command_long_ack(did, 401, timeout=2.5)

    # ------------------------------------------------------------------ Commands
    def send_command_long(self, did: int, cmd_id: int, p1=0, p2=0, p3=0, p4=0,
                          p5=0, p6=0, p7=0, confirmation=0, target_comp=1):
        conn = self.conns.get(did)
        if conn is None:
            return False
        try:
            with self.send_locks[did]:
                conn.mav.command_long_send(did, target_comp, cmd_id, confirmation, p1, p2, p3, p4, p5, p6, p7)
            return True
        except Exception as e:
            self.logger.log_command(f"CMD_{cmd_id}", did, "SEND_ERR", str(e))
            return False

    def send_command_int(self, did: int, cmd_id: int, p1=0.0, p2=0.0, p3=0.0, p4=0.0,
                         x=0, y=0, z=0.0, target_comp=cc.MAV_COMP_ONBOARD_COMPUTER, frame=6):
        """Send COMMAND_INT (frame 6 = GLOBAL_RELATIVE_ALT_INT) to autopilot or comp 191."""
        conn = self.conns.get(did)
        if conn is None:
            return False
        try:
            with self.send_locks[did]:
                conn.mav.command_int_send(
                    did, target_comp, frame, cmd_id, 0, 0,
                    float(p1), float(p2), float(p3), float(p4),
                    int(x), int(y), float(z),
                )
            return True
        except Exception as e:
            self.logger.log_command(f"CMD_INT_{cmd_id}", did, "SEND_ERR", str(e))
            return False

    def send_rtcm_frame(self, frame_bytes: bytes, seq_id: int):
        """Forward valid RTCM3 frame to BOTH drones as <= 180 B GPS_RTCM_DATA.

        Non-blocking & rate-budgeted so ABORT, heartbeats, and commands are NEVER
        delayed even on a slow 57600 baud SIYI HM30 link.
        """
        parts = rtk.fragment_rtcm_for_mavlink(frame_bytes, seq_id)
        if not parts:
            return
        now = time.monotonic()
        for did in (1, 2):
            conn = self.conns.get(did)
            if conn is None or not self.drones[did].is_link_ok(now):
                continue
            baud = self.bauds.get(did, logic.DEFAULT_BAUD)
            max_bps = 2400.0 if (not is_local_127_endpoint(self.ports.get(did, "")) and baud <= 57600) else 12000.0
            with self._conn_lock:
                bw = self.conn_info[did]["rtcm_byte_window"]
                while bw and (now - bw[0][0]) > 2.0:
                    bw.popleft()
                cur_bps = sum(sz for _, sz in bw) / 2.0
                if cur_bps + (len(frame_bytes) / 2.0) > max_bps:
                    self.conn_info[did]["rtcm_dropped_budget"] += 1
                    continue
            # Non-blocking lock acquisition: ABORT / HEARTBEAT / commands always win!
            if not self.send_locks[did].acquire(blocking=False):
                with self._conn_lock:
                    self.conn_info[did]["rtcm_dropped_budget"] += 1
                continue
            try:
                sent_bytes = 0
                for flags, ln, data180 in parts:
                    conn.mav.gps_rtcm_data_send(flags, ln, data180)
                    sent_bytes += ln
                with self._conn_lock:
                    self.conn_info[did]["rtcm_byte_window"].append((now, sent_bytes))
            except Exception:
                pass
            finally:
                self.send_locks[did].release()

    # ------------------------------------------------------------------ Pad coordinator (Item 2)
    def _on_drone_pad_wait(self, did: int):
        need_timer = False
        now = time.monotonic()
        with self._pad_lock:
            self._pad_waiters.add(did)
            if did == 2 and self._d2_hold_started is None:
                self._d2_hold_started = now
            if self.pad_owner is None and not getattr(self, "_pad_timer_pending", False):
                self._pad_timer_pending = True
                need_timer = True
        if need_timer:
            t = threading.Timer(0.35, self._grant_pending_pad)
            t.daemon = True
            t.start()

    def _on_drone_disarmed(self, did: int):
        with self._pad_lock:
            self._pad_waiters.discard(did)
            if did == 2:
                self._d2_hold_started = None
            if self.pad_owner == did:
                self.pad_owner = None
                self.event_cb("PAD", f"D{did} disarmed — pad released")
        self._grant_pending_pad()

    def _d1_safe_for_d2_pad(self) -> bool:
        """Decision 1: D1 ALWAYS LANDS FIRST.
        D2 gets PAD_CLEAR ONLY after D1 is DISARMED, never while D1 is in the air."""
        d1 = self.drones[1]
        with d1.lock:
            return d1.armed is False

    def _d2_safe_for_d1_pad(self) -> bool:
        """Round 4 Item 2: D1 gets PAD_CLEAR for W1 -> pad ONLY when D2 is not
        descending, dropping, or climbing within 20 m of the W1 -> H1 segment."""
        d2 = self.drones[2]
        now = time.monotonic()
        with d2.lock:
            if d2.armed is False:
                return True
            if d2.armed is None or not d2.is_link_ok(now):
                return False
            mode = d2.mode
            raw_state = d2.raw_state
            alt = d2.rel_alt_m or 0.0
            climb = abs(d2.climb_rate or 0.0)
            spd = d2.speed_h if d2.speed_h is not None else 0.0
            lat, lon = d2.lat, d2.lon
        if mode == "AUTO" and raw_state in ("SEARCH", "PAD_WAIT"):
            return True
        if mode == "AUTO" and raw_state == "DELIVER":
            vertical_busy = (alt < 30.0) or (climb > 0.3) or (spd < 0.5)
            if not vertical_busy:
                return True
            w1 = self.pad_wait_points.get(1)
            h1 = self.pads.get(1)
            if w1 is not None and h1 is not None and lat is not None and lon is not None:
                import nidar_core as nc
                fr = nc.LocalFrame(*h1)
                d_line = nc.seg_dist(fr.ne(lat, lon), fr.ne(*w1), (0.0, 0.0))
                return d_line >= logic.MIN_RALLY_PAD_DIST_M
            return False
        if mode == "RTL" and alt >= 18.0:
            w1 = self.pad_wait_points.get(1)
            h1 = self.pads.get(1)
            if alt < 30.0 and w1 is not None and h1 is not None and lat is not None and lon is not None:
                import nidar_core as nc
                fr = nc.LocalFrame(*h1)
                d_line = nc.seg_dist(fr.ne(lat, lon), fr.ne(*w1), (0.0, 0.0))
                return d_line >= logic.MIN_RALLY_PAD_DIST_M
            return True
        return False

    def _maybe_extend_d2_hold(self):
        """Round 4 Item 1: While link is good and D1 is NOT down, extend D2's hold
        before its 120 s timer expires, limited by battery reserve and mission time."""
        now_mono = time.monotonic()
        with self._pad_lock:
            if 2 not in self._pad_waiters or self._d2_hold_started is None:
                return False
            if self.pad_owner == 2 or 2 in self._pad_clear_inflight:
                return False
            held_s = now_mono - self._d2_hold_started
            since_ext = now_mono - self._d2_last_extend
            if held_s < PAD_HOLD_EXTEND_AFTER_S or since_ext < PAD_HOLD_EXTEND_EVERY_S:
                return False
        if self._d1_safe_for_d2_pad():
            return False
        d2 = self.drones[2]
        with d2.lock:
            if not d2.is_link_ok(now_mono) or d2.abort_triggered:
                return False
            batt = d2.battery_pct
            t_start = d2.took_off_at
        if batt is not None and batt < PAD_HOLD_MIN_BATT_PCT:
            self.event_cb("PAD", f"D2 hold NOT extended: battery {batt}% < {PAD_HOLD_MIN_BATT_PCT}%")
            self.logger.log_command("PAD_WAIT_EXTEND", 2, "SKIPPED", f"battery {batt}%")
            return False
        if t_start is not None and (time.time() - t_start) >= PAD_HOLD_MAX_MISSION_S:
            self.event_cb("PAD", "D2 hold NOT extended: near 28 min mission limit")
            self.logger.log_command("PAD_WAIT_EXTEND", 2, "SKIPPED", "near time limit")
            return False
        with self._pad_lock:
            self._d2_last_extend = now_mono
        self.clear_acks(2, CMD_EXTEND_PAD_WAIT)
        ok_tx = self.send_command_int(2, CMD_EXTEND_PAD_WAIT, p1=1.0,
                                      target_comp=cc.MAV_COMP_ONBOARD_COMPUTER)
        res = self.wait_ack(2, CMD_EXTEND_PAD_WAIT, 1.5) if ok_tx else None
        status = "ACCEPTED" if res == 0 else ("DENIED" if res is not None else "NO_ACK")
        self.event_cb("PAD", f"D2 hold extended (D1 still not disarmed) -> {status}")
        self.logger.log_command("PAD_WAIT_EXTEND", 2, status, f"held {held_s:.0f}s")
        return res == 0

    def _grant_pending_pad(self):
        with self._pad_lock:
            self._pad_timer_pending = False
            if self.pad_owner is not None or not self._pad_waiters:
                return
            # Decision 1: D1 ALWAYS goes first; D2 ONLY after D1 is DISARMED.
            chosen = None
            if 1 in self._pad_waiters and self._d2_safe_for_d1_pad():
                chosen = 1
            elif 2 in self._pad_waiters and self._d1_safe_for_d2_pad():
                chosen = 2
            if chosen is None:
                need_extend_check = (2 in self._pad_waiters)
                if not getattr(self, "_pad_timer_pending", False):
                    self._pad_timer_pending = True
                    t = threading.Timer(0.5, self._grant_pending_pad)
                    t.daemon = True
                    t.start()
            else:
                need_extend_check = False
                if chosen in self._pad_clear_inflight:
                    return
                self.pad_owner = chosen
                self._pad_waiters.discard(chosen)
                self._pad_clear_inflight.add(chosen)
        if chosen is None:
            if need_extend_check:
                self._maybe_extend_d2_hold()
            return
        reason = "D1 always lands first" if chosen == 1 else "D1 is disarmed"
        self.event_cb("PAD", f"Granting pad landing clearance to D{chosen} ({reason})")
        self.logger.log_command("PAD_CLEAR", chosen, "GRANTED", reason)
        threading.Thread(target=self._send_pad_clear_worker, args=(chosen,),
                         daemon=True, name=f"PadClearD{chosen}").start()

    def _send_pad_clear_worker(self, did: int):
        try:
            for attempt in range(1, 6):
                if not self.running or self.drones[did].abort_triggered:
                    return
                self.clear_acks(did, CMD_PAD_CLEAR)
                self.send_command_int(did, CMD_PAD_CLEAR, p1=1.0,
                                      target_comp=cc.MAV_COMP_ONBOARD_COMPUTER)
                res = self.wait_ack(did, CMD_PAD_CLEAR, 1.5)
                if res == 0:
                    self.event_cb("PAD", f"D{did} accepted PAD_CLEAR")
                    self.logger.log_command("PAD_CLEAR", did, "ACCEPTED", f"attempt {attempt}")
                    return
            self.logger.log_command("PAD_CLEAR", did, "NO_ACK", "will rely on onboard hold timeout")
        finally:
            with self._pad_lock:
                self._pad_clear_inflight.discard(did)

    # ------------------------------------------------------------------ Proximity Monitor (D4)
    def _check_proximity(self):
        d1, d2 = self.drones[1], self.drones[2]
        with d1.lock:
            p1 = (d1.lat, d1.lon, d1.rel_alt_m, d1.armed)
        with d2.lock:
            p2 = (d2.lat, d2.lon, d2.rel_alt_m, d2.armed)
        if None in p1[:3] or None in p2[:3] or not (p1[3] and p2[3]):
            self.proximity_alert = None
            return
        if p1[2] < 1.0 and p2[2] < 1.0:
            self.proximity_alert = None
            return
        dh = cc.geo_dist_m((p1[0], p1[1]), (p2[0], p2[1]))
        dv = abs(p1[2] - p2[2])
        if dh < logic.PROX_HORIZ_M and dv < logic.PROX_VERT_M:
            self.proximity_alert = (dh, dv)
            now = time.monotonic()
            if now - self._last_prox_log >= 2.0:
                self._last_prox_log = now
                msg = f"PROXIMITY WARNING: {dh:.1f} m horiz, {dv:.1f} m vert (D1={p1[2]:.1f}m D2={p2[2]:.1f}m)"
                self.event_cb("PROXIMITY", msg)
                self.logger.log_message("PROXIMITY", msg, severity=2)
        else:
            self.proximity_alert = None

    def _rate_limit_warn(self, key: str, interval_s: float = 60.0, now_mono: float = None) -> tuple:
        """Log first occurrence immediately, then at most once per interval_s with repeat count."""
        now = time.monotonic() if now_mono is None else now_mono
        with self._warn_lock:
            st = self._warn_state.get(key)
            if st is None:
                self._warn_state[key] = {"last": now, "repeats": 0}
                return True, 0
            if (now - st["last"]) >= interval_s:
                rep = st["repeats"] + 1
                st["last"] = now
                st["repeats"] = 0
                return True, rep
            st["repeats"] += 1
            return False, 0

    def clear_acks(self, did: int, cmd_id: int = None):
        with self._ack_cond[did]:
            if cmd_id is None:
                self._ack_boxes[did].clear()
            else:
                kept = [x for x in self._ack_boxes[did] if x[1] != cmd_id]
                self._ack_boxes[did].clear()
                self._ack_boxes[did].extend(kept)

    def wait_ack(self, did: int, cmd_id: int, timeout: float, cancel_event=None):
        """Waits for COMMAND_ACK for cmd_id. Returns result int, 'CANCELLED', or None."""
        end = time.monotonic() + timeout
        with self._ack_cond[did]:
            while True:
                if cancel_event is not None and cancel_event.is_set():
                    return "CANCELLED"
                for idx, (ts, cid, res) in enumerate(self._ack_boxes[did]):
                    if cid == cmd_id:
                        del self._ack_boxes[did][idx]
                        return res
                rem = end - time.monotonic()
                if rem <= 0:
                    return None
                self._ack_cond[did].wait(timeout=min(0.1, rem))

    # ------------------------------------------------------------------ Upload via shared link
    def _wait_mission_msg(self, did: int, kinds: tuple, timeout: float, predicate=None):
        end = time.monotonic() + timeout
        with self._mission_cond[did]:
            while True:
                for k in kinds:
                    q = self._mission_boxes[did][k]
                    while q:
                        msg = q.popleft()
                        if predicate is None or predicate(msg):
                            return msg
                rem = end - time.monotonic()
                if rem <= 0:
                    return None
                self._mission_cond[did].wait(timeout=min(0.1, rem))

    def upload_plan(self, did: int, plan: dict, progress_cb=None, timeout: float = 15.0,
                    rally_point=None, wait_point=None):
        """Uploads fence + mission (+ optional rally list type 2) over the EXISTING shared connection."""
        from pymavlink import mavutil
        import upload_plan as up

        id_err, id_msg = self.has_identity_error()
        if id_err:
            return False, f"BLOCKED: {id_msg}"
        if not is_local_127_endpoint(self.ports.get(did, "")):
            return False, "BLOCKED: Plan upload to real drone is disabled in Stage 1 (watch & ABORT only)."

        from pymavlink import mavutil
        M = mavutil.mavlink
        try:
            route, fence = up.rows(plan)
        except Exception as e:
            return False, f"FAILED: invalid plan ({e})"

        conn = self.conns.get(did)
        drone = self.drones[did]
        cst = self.check_states[did]
        if conn is None or not drone.is_link_ok():
            return False, f"FAILED: no link to Drone {did} on {self.ports[did]}."
        with drone.lock:
            if drone.sysid != did:
                return False, f"FAILED: wrong system ID (got {drone.sysid}, expected {did})."
            if drone.armed:
                return False, "FAILED: drone is armed. Disarm it first."

        # Rally items: D1 MUST have 0 rally points; D2 has its single ABORT rally point
        rally_items = []
        if rally_point is not None:
            rlat, rlon, ralt = rally_point
            rally_items = [(M.MAV_FRAME_GLOBAL_RELATIVE_ALT, 5100, [0, 0, 0, 0], rlat, rlon, float(ralt))]

        try:
            self._upload_kind(conn, did, fence, 1, progress_cb, 5, 18, M, timeout)
            self._verify_kind(conn, did, fence, 1, progress_cb, 23, 18, timeout)
            self._upload_kind(conn, did, route, 0, progress_cb, 41, 22, M, timeout)
            self._verify_kind(conn, did, route, 0, progress_cb, 63, 22, timeout)
            self._upload_kind(conn, did, rally_items, 2, progress_cb, 85, 8, M, timeout)
            self._verify_kind(conn, did, rally_items, 2, progress_cb, 93, 7, timeout)
        except Exception as e:
            with cst.lock:
                cst.rally_uploaded = False
                cst.rally_info = f"upload failed: {e}"
            return False, f"FAILED: {e}"

        with cst.lock:
            cst.rally_uploaded = True
            cst.rally_point = rally_point
            if rally_items:
                cst.rally_info = f"OK ({rally_point[2]:.0f} m rally read back)"
            else:
                cst.rally_info = "None (D1 uses pad)"
        # Round 3 Item 5: Send pre-planned pad wait point to onboard computer (comp 191)
        if wait_point is not None:
            wlat, wlon = wait_point
            ok_w = False
            for _ in range(3):
                self.clear_acks(did, CMD_SET_PAD_WAIT)
                self.send_command_int(
                    did, CMD_SET_PAD_WAIT, x=round(wlat * 1e7), y=round(wlon * 1e7),
                    target_comp=cc.MAV_COMP_ONBOARD_COMPUTER,
                )
                if self.wait_ack(did, CMD_SET_PAD_WAIT, 1.5) == 0:
                    ok_w = True
                    break
            with cst.lock:
                cst.pad_wait_point = wait_point
                cst.pad_wait_sent_ok = ok_w
                cst.pad_wait_info = "OK (ACK from onboard)" if ok_w else "wait pt NOT ACKed (will retry)"
        if progress_cb:
            progress_cb(100, "OK")
        self.logger.log_command("UPLOAD_PLAN", did, "OK",
                                f"{len(route) - 1} items, {len(fence)} fence corners, {len(rally_items)} rally")
        return True, (f"OK: {len(route) - 1} mission items, {len(fence)} fence corners, "
                      f"{len(rally_items)} rally stored.")

    def _upload_kind(self, conn, did, items, kind, progress_cb, base_pct, span_pct, M, timeout):
        label = {0: "mission", 1: "fence", 2: "rally"}.get(kind, f"type{kind}")
        with self._mission_cond[did]:
            for q in self._mission_boxes[did].values():
                q.clear()
        with self.send_locks[did]:
            conn.mav.mission_count_send(did, 1, len(items), kind)
        sent_max = 0
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            r = self._wait_mission_msg(
                did, ("MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"),
                min(2.0, max(0.2, deadline - time.monotonic())),
                lambda m: getattr(m, "mission_type", -1) == kind,
            )
            if r is None:
                raise RuntimeError(f"Pixhawk stopped answering during {label} upload.")
            if r.get_type() == "MISSION_ACK":
                if r.type != M.MAV_MISSION_ACCEPTED:
                    raise RuntimeError(f"Pixhawk refused {label} (code {r.type}).")
                if progress_cb:
                    progress_cb(int(base_pct + span_pct), f"{label} ACK OK")
                return
            frame, cmd, p, lat, lon, alt = items[r.seq]
            with self.send_locks[did]:
                conn.mav.mission_item_int_send(
                    did, 1, r.seq, frame, cmd, 0, 1, *p,
                    round(lat * 1e7), round(lon * 1e7), alt, kind,
                )
            sent_max = max(sent_max, r.seq + 1)
            if progress_cb:
                progress_cb(int(base_pct + span_pct * sent_max / max(1, len(items))),
                            f"Sending {label} {r.seq + 1}/{len(items)}")
        raise RuntimeError(f"{label} upload timed out.")

    def _verify_kind(self, conn, did, items, kind, progress_cb, base_pct, span_pct, timeout):
        label = {0: "mission", 1: "fence", 2: "rally"}.get(kind, f"type{kind}")
        with self.send_locks[did]:
            conn.mav.mission_request_list_send(did, 1, kind)
        c = self._wait_mission_msg(
            did, ("MISSION_COUNT",), 5.0,
            lambda m: getattr(m, "mission_type", -1) == kind,
        )
        if c is None or c.count != len(items):
            raise RuntimeError(f"Stored {label} count mismatch (got {c.count if c else 'none'}, expected {len(items)}).")
        for n, (frame, cmd, p, lat, lon, alt) in enumerate(items):
            got = None
            for _ in range(4):
                with self.send_locks[did]:
                    conn.mav.mission_request_int_send(did, 1, n, kind)
                got = self._wait_mission_msg(
                    did, ("MISSION_ITEM_INT",), 1.0,
                    lambda m, seq=n: m.mission_type == kind and m.seq == seq,
                )
                if got is not None:
                    break
            if n == 0 and kind == 0:
                continue
            if (got is None or got.command != cmd or abs(got.x - lat * 1e7) > 2
                    or abs(got.y - lon * 1e7) > 2 or abs(got.z - alt) > 0.05):
                raise RuntimeError(f"Stored {label} item {n} differs.")
            if progress_cb:
                progress_cb(int(base_pct + span_pct * (n + 1) / max(1, len(items))),
                            f"Checking {label} {n + 1}/{len(items)}")
        with self.send_locks[did]:
            conn.mav.mission_ack_send(did, 1, 0, kind)

    def upload_small_mission(self, did: int, items: list, progress_cb=None) -> tuple:
        """Upload & read-back verify a single-drone small mission [(frame, cmd, p, lat, lon, alt), ...]."""
        conn = self.conns.get(did)
        if conn is None or not self.drones[did].is_link_ok():
            return False, f"FAILED: Drone {did} not connected."
        with self.drones[did].lock:
            if self.drones[did].armed:
                return False, f"FAILED: Drone {did} is armed. Disarm first."
        from pymavlink import mavutil
        M = mavutil.mavlink
        try:
            self._upload_kind(conn, did, items, 0, progress_cb, 0, 50, M, 20.0)
            self._verify_kind(conn, did, items, 0, progress_cb, 50, 50, 20.0)
            return True, f"OK: {len(items) - 1} mission items uploaded & verified"
        except Exception as e:
            return False, f"FAILED: {e}"

    def fetch_drone_fence(self, did: int, timeout: float = 4.0) -> list:
        """Read stored polygon fence vertices [(lat, lon), ...] from the drone (mission_type=1)."""
        conn = self.conns.get(did)
        if conn is None or not self.drones[did].is_link_ok():
            return []
        with self._mission_cond[did]:
            for q in self._mission_boxes[did].values():
                q.clear()
        with self.send_locks[did]:
            conn.mav.mission_request_list_send(did, 1, 1)
        c = self._wait_mission_msg(
            did, ("MISSION_COUNT",), timeout,
            lambda m: getattr(m, "mission_type", -1) == 1,
        )
        if c is None or c.count <= 0:
            return []
        pts = []
        for n in range(int(c.count)):
            got = None
            for _ in range(3):
                with self.send_locks[did]:
                    conn.mav.mission_request_int_send(did, 1, n, 1)
                got = self._wait_mission_msg(
                    did, ("MISSION_ITEM_INT",), 1.0,
                    lambda m, seq=n: m.mission_type == 1 and m.seq == seq,
                )
                if got is not None:
                    break
            if got is not None and got.command in (5001, 5003):  # FENCE_POLYGON_VERTEX_INCLUSION / RETURN
                if got.command == 5001:
                    pts.append((got.x / 1e7, got.y / 1e7))
        with self.send_locks[did]:
            conn.mav.mission_ack_send(did, 1, 0, 1)
        return pts

    # ------------------------------------------------------------------ Abort (always works + cancels launch)
    def trigger_abort_rtl(self):
        if self._cancel_launch_cb is not None:
            self._cancel_launch_cb()
        with self._abort_lock:
            if self._abort_active:
                return
            self._abort_active = True
        for did in (1, 2):
            with self.drones[did].lock:
                self.drones[did].abort_triggered = True
        self.event_cb("ABORT", "ABORT ALL / RETURN HOME confirmed — cancelling launch & sending RTL")
        self.logger.log_command("ABORT_RTL", 0, "CONFIRMED", "Operator confirmed ABORT ALL")
        for did in (1, 2):
            threading.Thread(target=self._abort_drone_worker, args=(did,), daemon=True,
                             name=f"AbortD{did}").start()

    def _d2_low_near_pad(self) -> bool:
        """Decision 2: True if D2 is armed, <= 15 m alt, and within 10 m of its pad."""
        d2 = self.drones[2]
        with d2.lock:
            if not d2.armed or not d2.is_link_ok():
                return False
            if d2.rel_alt_m is None or d2.rel_alt_m > ABORT_D2_LOW_ALT_M:
                return False
            if None in (d2.lat, d2.lon, d2.home_lat, d2.home_lon):
                return False
            return cc.geo_dist_m((d2.lat, d2.lon), (d2.home_lat, d2.home_lon)) <= ABORT_D2_NEAR_PAD_M

    def _armed_on_ground(self, did: int) -> bool:
        """Round 3 Item 1: True if drone is armed on the ground (< 1.0 m alt) -> DISARM, not RTL."""
        d = self.drones[did]
        with d.lock:
            return bool(d.armed is True and (d.rel_alt_m is None or d.rel_alt_m < 1.0))

    def _abort_drone_worker(self, did: int):
        drone = self.drones[did]
        accepted = False
        try:
            # Round 3 Item 1: If armed on the ground (< 1 m), DISARM — never send RTL!
            if self._armed_on_ground(did):
                for attempt in range(1, cc.ABORT_MAX_RETRIES + 1):
                    self.clear_acks(did, MAV_CMD_ARM_DISARM)
                    with drone.lock:
                        drone.abort_status = "DISARMING"
                        drone.abort_detail = f"armed on ground ({attempt}/{cc.ABORT_MAX_RETRIES})"
                    self.send_command_long(did, MAV_CMD_ARM_DISARM, p1=0, confirmation=attempt - 1)
                    self.logger.log_command("ABORT_DISARM", did, "SENT", f"attempt {attempt}")
                    res = self.wait_ack(did, MAV_CMD_ARM_DISARM, cc.ABORT_RETRY_INTERVAL_S)
                    with drone.lock:
                        is_disarmed = (drone.armed is False)
                    if res == 0 or is_disarmed:
                        with drone.lock:
                            drone.abort_status = "ACCEPTED"
                            drone.abort_detail = "DISARMED ON GROUND"
                        self.event_cb(f"D{did} ABORT", "DISARMED on ground (no RTL sent)")
                        self.logger.log_command("ABORT_DISARM", did, "ACCEPTED", "disarmed on ground")
                        return
                return

            # Decision 2: When D2 is <= 15 m and <= 10 m from its pad, send LAND FIRST!
            # If LAND is not accepted, immediately fall back to RTL with retries.
            if did == 2 and self._d2_low_near_pad():
                self.clear_acks(did, MAV_CMD_NAV_LAND)
                with drone.lock:
                    drone.abort_status = "SENDING LAND"
                    drone.abort_detail = "D2 low near pad"
                self.send_command_long(did, MAV_CMD_NAV_LAND)
                self.logger.log_command("ABORT_LAND", did, "SENT", "D2 <=15m & <=10m from pad")
                res = self.wait_ack(did, MAV_CMD_NAV_LAND, cc.ABORT_RETRY_INTERVAL_S)
                with drone.lock:
                    in_land = (drone.mode == "LAND")
                if res == 0 or in_land:
                    detail = "LAND ACK ACCEPTED" if res == 0 else "MODE LAND"
                    with drone.lock:
                        drone.abort_status = "ACCEPTED"
                        drone.abort_detail = detail
                    self.event_cb("D2 ABORT", f"LAND ACCEPTED (staying down near pad)")
                    self.logger.log_command("ABORT_LAND", did, "ACCEPTED", detail)
                    return
                reason = cc.MAV_RESULT_NAMES.get(res, "NO ACK") if isinstance(res, int) else "NO ACK"
                self.event_cb("D2 ABORT", f"LAND not accepted ({reason}) — falling back to RTL")
                self.logger.log_command("ABORT_LAND", did, "NOT_ACCEPTED", f"{reason}; fallback RTL")

            for attempt in range(1, cc.ABORT_MAX_RETRIES + 1):
                if not self.running:
                    break
                if did not in self.conns:
                    with drone.lock:
                        drone.abort_status = "NO LINK"
                        drone.abort_detail = f"no connection ({attempt}/{cc.ABORT_MAX_RETRIES})"
                    self.logger.log_command("ABORT_RTL", did, "NO_CONN",
                                            f"attempt {attempt}/{cc.ABORT_MAX_RETRIES}")
                    time.sleep(cc.ABORT_RETRY_INTERVAL_S)
                    continue

                self.clear_acks(did, cc.MAV_CMD_RTL)
                with drone.lock:
                    drone.abort_status = "SENDING" if attempt == 1 else f"RETRY {attempt}/{cc.ABORT_MAX_RETRIES}"
                    drone.abort_detail = f"attempt {attempt}/{cc.ABORT_MAX_RETRIES}"
                self.send_command_long(did, cc.MAV_CMD_RTL, confirmation=attempt - 1)
                self.logger.log_command("ABORT_RTL", did, "SENT",
                                        f"attempt {attempt}/{cc.ABORT_MAX_RETRIES}")

                res = self.wait_ack(did, cc.MAV_CMD_RTL, cc.ABORT_RETRY_INTERVAL_S)
                with drone.lock:
                    in_rtl = (drone.mode == "RTL")
                if res == 0 or in_rtl:
                    detail = "ACK ACCEPTED" if res == 0 else "MODE RTL"
                    with drone.lock:
                        drone.abort_status = "ACCEPTED"
                        drone.abort_detail = detail
                        # G4: DO NOT set finished_at on ABORT accept; wait for actual landing/disarm!
                    self.event_cb(f"D{did} ABORT", f"RTL ACCEPTED ({detail})")
                    self.logger.log_command("ABORT_RTL", did, "ACCEPTED", detail)
                    accepted = True
                    break
                reason = cc.MAV_RESULT_NAMES.get(res, "NO ACK") if isinstance(res, int) else "NO ACK"
                self.event_cb(f"D{did} ABORT", f"RTL not accepted ({reason}), retrying...")
                self.logger.log_command("ABORT_RTL", did, "NOT_ACCEPTED",
                                        f"attempt {attempt}/{cc.ABORT_MAX_RETRIES}: {reason}")

            if not accepted:
                with drone.lock:
                    if drone.mode == "RTL":
                        drone.abort_status, drone.abort_detail = "ACCEPTED", "MODE RTL"
                    else:
                        drone.abort_status, drone.abort_detail = "FAILED", f"no ACK after {cc.ABORT_MAX_RETRIES} tries"
                if drone.abort_status == "FAILED":
                    self.event_cb(f"D{did}_ERR", f"ABORT FAILED after {cc.ABORT_MAX_RETRIES} attempts")
                    self.logger.log_command("ABORT_RTL", did, "FAILED",
                                            f"no ACK after {cc.ABORT_MAX_RETRIES} attempts")
        finally:
            if did == 2:
                with self._abort_lock:
                    self._abort_active = False
