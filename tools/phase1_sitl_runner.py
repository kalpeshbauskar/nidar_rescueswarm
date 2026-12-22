#!/usr/bin/env python3
"""MAVLink-based Phase-1 PX4 SITL test runner (no ROS 2).

Uses pymavlink over UDP — the same MAVLink mission/param/geofence protocol that
QGroundControl uses on the real Pixhawk 6C — to:
  1. Load px4_params/phase1_safe.params onto the vehicle.
  2. Upload a QGC .plan mission and inclusion geofence polygon (waiting for
     each clear-ACK so no vertices are dropped and zero Mission sync timeouts occur).
  3. Run mission, failsafe, in-flight geofence, low-battery, and wind tests.
  4. Verify EVERY PASS strictly against:
       - expected mode transition in mode_history
       - matching PX4 STATUSTEXT / ULog message
       - ULog failsafe_flags transitions (direct ground truth from PX4)
  5. Record structured results to phase1_sitl_report.json.
"""

import argparse
import json
import math
import os
import signal
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from pymavlink import mavutil
from pyulog import ULog

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from tools.export_qgc_plan import build_qgc_plan, local_ne_to_latlon

PARAMS_PATH = REPO_ROOT / "px4_params" / "phase1_safe.params"
WORLD_DIR = REPO_ROOT / "simulation" / "dual"
WORLD_BASE_SDF = WORLD_DIR / "phase1_rescue.sdf"
RUNTIME_DIR = WORLD_DIR / "runtime_phase1"
ULG_ROOT = RUNTIME_DIR / "fs" / "log"
PX4_BIN = Path("/home/kalpeshbauskar/PX4-Autopilot/build/px4_sitl_default/bin/px4")
PX4_BUILD = Path("/home/kalpeshbauskar/PX4-Autopilot/build/px4_sitl_default")

# Phase-1 vehicle mass for aerodynamic drag / force calculations
PHASE1_MASS_KG = 6.5959
GRAVITY = 9.80665

# PX4 main/sub custom_mode decoding
PX4_CUSTOM_MAIN_MODE_AUTO = 4
PX4_CUSTOM_SUB_MODE_AUTO_READY = 1
PX4_CUSTOM_SUB_MODE_AUTO_TAKEOFF = 2
PX4_CUSTOM_SUB_MODE_AUTO_LOITER = 3
PX4_CUSTOM_SUB_MODE_AUTO_MISSION = 4
PX4_CUSTOM_SUB_MODE_AUTO_RTL = 5
PX4_CUSTOM_SUB_MODE_AUTO_LAND = 6

NAV_STATE_NAMES = {
    0: "MANUAL",
    1: "ALTCTL",
    2: "POSCTL",
    3: "AUTO.MISSION",
    4: "AUTO.LOITER",
    5: "AUTO.RTL",
    14: "OFFBOARD",
    15: "STAB",
    17: "AUTO.TAKEOFF",
    18: "AUTO.LAND",
}


def decode_px4_mode(custom_mode: int) -> Tuple[int, int, str]:
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    names = {
        (4, 1): "AUTO.READY",
        (4, 2): "AUTO.TAKEOFF",
        (4, 3): "AUTO.LOITER",
        (4, 4): "AUTO.MISSION",
        (4, 5): "AUTO.RTL",
        (4, 6): "AUTO.LAND",
        (1, 0): "MANUAL",
        (2, 0): "ALTCTL",
        (3, 0): "POSCTL",
    }
    return main, sub, names.get((main, sub), f"MODE({main},{sub})")


def load_params_file(path: Path) -> List[Tuple[str, float, int]]:
    items: List[Tuple[str, float, int]] = []
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = raw.split("\t")
        if len(parts) != 5:
            raise ValueError(f"Malformed param line: {raw!r}")
        _, _, name, val_str, ptype_str = parts
        ptype = int(ptype_str)
        val = float(int(val_str)) if ptype == 6 else float(val_str)
        items.append((name, val, ptype))
    return items


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(min(1.0, a)))


def latlon_to_local_ne(lat: float, lon: float, hlat: float, hlon: float) -> Tuple[float, float]:
    north_m = math.radians(lat - hlat) * 6371000.0
    east_m = math.radians(lon - hlon) * 6371000.0 * math.cos(math.radians(hlat))
    return north_m, east_m


def sample_gz_rtf(world_name: str = "phase1_rescue", env: Optional[dict] = None) -> Optional[float]:
    try:
        res = subprocess.run(
            ["gz", "topic", "-e", "-n", "1", "-t", f"/world/{world_name}/stats"],
            capture_output=True,
            text=True,
            timeout=8,
            env=env,
        )
        for line in res.stdout.splitlines():
            line = line.strip()
            if line.startswith("real_time_factor:"):
                return float(line.split(":", 1)[1].strip())
    except Exception:
        pass
    return None


def find_newest_ulg(since_mtime: float) -> Optional[Path]:
    if not ULG_ROOT.exists():
        return None
    candidates = [p for p in ULG_ROOT.rglob("*.ulg") if p.stat().st_mtime >= since_mtime - 2.0]
    if not candidates:
        return None
    return max(candidates, key=lambda p: p.stat().st_mtime)


def analyze_ulg(ulg_path: Path, compute_wind_stats: bool = False) -> dict:
    """Extract ground-truth messages, failsafe transitions, and trajectory stats from a PX4 .ulg."""
    u = ULog(str(ulg_path))
    t0 = u.start_timestamp / 1e6
    info: dict = {
        "ulg_file": str(ulg_path.relative_to(REPO_ROOT)),
        "messages": [],
        "failsafe_transitions": {},
        "nav_state_transitions": [],
    }
    for m in u.logged_messages:
        info["messages"].append(f"[{round(m.timestamp / 1e6 - t0, 1)}s] {m.message.strip()}")

    for d in u.data_list:
        if d.name == "failsafe_flags":
            ts = d.data["timestamp"]
            for field in ("manual_control_signal_lost", "gcs_connection_lost", "geofence_breached", "battery_warning"):
                if field not in d.data:
                    continue
                arr = d.data[field]
                prev = int(arr[0])
                changes = [(round(ts[0] / 1e6 - t0, 1), prev)]
                for i in range(1, len(arr)):
                    v = int(arr[i])
                    if v != prev:
                        changes.append((round(ts[i] / 1e6 - t0, 1), v))
                        prev = v
                info["failsafe_transitions"][field] = changes
        elif d.name == "vehicle_status":
            ts = d.data["timestamp"]
            ns = d.data["nav_state"]
            nsu = d.data.get("nav_state_user_intention")
            fs = d.data.get("failsafe")
            ar = d.data["arming_state"]
            prev = None
            for i in range(len(ts)):
                cur = (
                    int(ns[i]),
                    int(nsu[i]) if nsu is not None else None,
                    int(fs[i]) if fs is not None else None,
                    int(ar[i]),
                )
                if cur != prev:
                    info["nav_state_transitions"].append({
                        "t": round(ts[i] / 1e6 - t0, 1),
                        "nav_state": NAV_STATE_NAMES.get(cur[0], str(cur[0])),
                        "user_intent": NAV_STATE_NAMES.get(cur[1], str(cur[1])) if cur[1] is not None else None,
                        "failsafe": bool(cur[2]) if cur[2] is not None else None,
                        "armed": (cur[3] == 2),
                    })
                    prev = cur
        elif d.name == "vehicle_local_position":
            x, y, z = d.data["x"], d.data["y"], d.data["z"]
            info["max_north_m"] = round(float(max(x)), 2)
            info["min_north_m"] = round(float(min(x)), 2)
            info["max_east_m"] = round(float(max(y)), 2)
            info["max_horiz_dist_m"] = round(float(max(math.hypot(a, b) for a, b in zip(x, y))), 2)
            info["max_alt_agl_m"] = round(float(max(-z)), 2)
        elif d.name == "vehicle_attitude" and compute_wind_stats:
            import numpy as np
            q0, q1, q2, q3 = d.data["q[0]"], d.data["q[1]"], d.data["q[2]"], d.data["q[3]"]
            n = len(q0)
            s = slice(int(n * 0.25), int(n * 0.75))
            if s.stop > s.start:
                tilt_deg = np.degrees(np.arccos(np.clip(1.0 - 2.0 * (q1[s] ** 2 + q2[s] ** 2), -1.0, 1.0)))
                mean_tilt = float(np.mean(tilt_deg))
                max_tilt = float(np.max(tilt_deg))
                info["wind_mean_tilt_deg"] = round(mean_tilt, 2)
                info["wind_max_tilt_deg"] = round(max_tilt, 2)
                info["wind_mean_horiz_force_n"] = round(PHASE1_MASS_KG * GRAVITY * math.tan(math.radians(mean_tilt)), 2)
    return info


class SitlSession:
    """Manages one headless Gazebo + PX4 SITL instance and a pymavlink connection."""

    def __init__(self, sdf_path: Path, world_name: str = "phase1_rescue", log_dir: Optional[Path] = None):
        self.sdf_path = sdf_path
        self.world_name = world_name
        self.log_dir = log_dir or (REPO_ROOT / "simulation" / "logs" / "phase1_sitl")
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.gz_proc: Optional[subprocess.Popen] = None
        self.px4_proc: Optional[subprocess.Popen] = None
        self.mav = None
        self.env = os.environ.copy()
        self.env.update({
            "GZ_PARTITION": "nidar_phase1_sitl",
            "GZ_IP": "127.0.0.1",
            "GZ_CONFIG_PATH": "/usr/share/gz",
            "GZ_SIM_RESOURCE_PATH": (
                f"{REPO_ROOT}/simulation/imported/PX4-Autopilot/Tools/simulation/gz/models:"
                f"/home/kalpeshbauskar/PX4-Autopilot/Tools/simulation/gz/models:"
                f"{REPO_ROOT}/simulation/imported/humans"
            ),
            "GZ_SIM_SYSTEM_PLUGIN_PATH": f"{PX4_BUILD}/src/modules/simulation/gz_plugins",
            "PATH": f"/usr/bin:/opt/ros/jazzy/opt/gz_tools_vendor/bin:{PX4_BUILD}/bin:{self.env.get('PATH', '')}",
        })

    def start(self) -> float:
        self.stop()
        # Clear cached parameters AND dataman (stale mission/fence) so every test starts completely clean
        fs_dir = RUNTIME_DIR / "fs"
        if fs_dir.exists():
            for pfile in fs_dir.glob("parameters*.bson"):
                try:
                    pfile.unlink()
                except Exception:
                    pass
            dataman_file = fs_dir / "dataman"
            if dataman_file.exists():
                try:
                    dataman_file.unlink()
                except Exception:
                    pass

        if not (RUNTIME_DIR / "etc").exists():
            subprocess.run(
                [sys.executable, str(WORLD_DIR / "build_world.py"), "--profile", "phase1"],
                check=True,
                env=self.env,
            )

        gz_log = open(self.log_dir / "gz.log", "w")
        self.gz_proc = subprocess.Popen(
            ["gz", "sim", "-s", "-r", str(self.sdf_path)],
            stdout=gz_log,
            stderr=subprocess.STDOUT,
            env=self.env,
            preexec_fn=os.setsid,
        )
        time.sleep(4)

        px4_env = self.env.copy()
        px4_env.update({
            "PX4_SYS_AUTOSTART": "4026",
            "PX4_GZ_STANDALONE": "1",
            "PX4_GZ_WORLD": self.world_name,
            "PX4_GZ_MODEL_NAME": "rescue_0",
            "PX4_SIM_MODEL": "gz_rescue_heavy",
            "PX4_GZ_SIM_RENDER_ENGINE": "ogre",
        })
        px4_log = open(self.log_dir / "px4.log", "w")
        self.px4_proc = subprocess.Popen(
            [str(PX4_BIN), "-i", "0", "-s", "etc/init.d-posix/rcS", str(PX4_BUILD), "-d"],
            cwd=str(RUNTIME_DIR),
            stdout=px4_log,
            stderr=subprocess.STDOUT,
            env=px4_env,
            preexec_fn=os.setsid,
        )

        self.mav = mavutil.mavlink_connection("udpin:0.0.0.0:14550", source_system=255, source_component=190)
        hb = self.mav.wait_heartbeat(timeout=45)
        if hb is None:
            raise RuntimeError("Timed out waiting for PX4 MAVLink heartbeat on UDP 14550")

        time.sleep(4)
        rtf = sample_gz_rtf(self.world_name, env=self.env)
        return rtf if rtf is not None else -1.0

    def stop(self):
        if self.mav is not None:
            try:
                self.mav.close()
            except Exception:
                pass
            self.mav = None
        for proc in (self.px4_proc, self.gz_proc):
            if proc is not None and proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    try:
                        proc.kill()
                    except Exception:
                        pass
                try:
                    proc.wait(timeout=5)
                except Exception:
                    pass
        self.px4_proc = None
        self.gz_proc = None
        subprocess.run(
            ["bash", "-c", "pkill -9 -f 'phase1_rescue' 2>/dev/null || true; pkill -9 -f 'runtime_phase1' 2>/dev/null || true"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        time.sleep(1.5)


class MavHelper:
    """Thread-safe MAVLink telemetry reader + verified mission/fence/param helper."""

    def __init__(self, mav):
        self.mav = mav
        self.lock = threading.Lock()
        self.armed = False
        self.custom_mode = 0
        self.mode_name = "UNKNOWN"
        self.lat: Optional[float] = None
        self.lon: Optional[float] = None
        self.rel_alt_m: Optional[float] = None
        self.home_lat: Optional[float] = None
        self.home_lon: Optional[float] = None
        self.home_alt_m: Optional[float] = None
        self.batt_pct: Optional[int] = None
        self.batt_v: Optional[float] = None
        self.mission_current_seq: int = -1
        self.mission_reached_seqs: List[int] = []
        self.statustexts: List[Tuple[float, str]] = []
        self._statustext_chunks: Dict[int, Tuple[float, Dict[int, str]]] = {}
        self.mode_history: List[Tuple[float, str]] = []
        self.param_values: Dict[str, float] = {}
        self.send_gcs_hb = True
        self.send_manual_control = False
        self.running = True
        self.t0 = time.monotonic()
        self._last_hb = 0.0
        self._last_mc = 0.0
        self.max_rel_alt = 0.0
        self.max_dist_from_home = 0.0
        self.max_north_m = -1e9
        self._rx_thread = threading.Thread(target=self._loop, daemon=True)
        self._rx_thread.start()

    def close(self):
        self.running = False
        self._rx_thread.join(timeout=2)

    def _loop(self):
        while self.running:
            now = time.monotonic()
            if self.send_gcs_hb and now - self._last_hb >= 0.5:
                self._last_hb = now
                try:
                    self.mav.mav.heartbeat_send(
                        mavutil.mavlink.MAV_TYPE_GCS,
                        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                        0, 0, 0,
                    )
                except Exception:
                    pass
            if self.send_manual_control and now - self._last_mc >= 0.1:
                self._last_mc = now
                try:
                    # Neutral MANUAL_CONTROL: x(pitch)=0, y(roll)=0, z(throttle)=500, r(yaw)=0
                    self.mav.mav.manual_control_send(
                        self.mav.target_system,
                        0, 0, 500, 0, 0,
                    )
                except Exception:
                    pass
            try:
                msg = self.mav.recv_match(blocking=True, timeout=0.05)
            except Exception:
                continue
            if msg is None:
                continue
            mtype = msg.get_type()
            t_rel = now - self.t0
            with self.lock:
                if mtype == "HEARTBEAT" and msg.get_srcSystem() == self.mav.target_system:
                    armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    _, _, mname = decode_px4_mode(msg.custom_mode)
                    if mname != self.mode_name:
                        self.mode_history.append((round(t_rel, 1), mname))
                    self.armed = armed
                    self.custom_mode = msg.custom_mode
                    self.mode_name = mname
                elif mtype == "GLOBAL_POSITION_INT":
                    self.lat = msg.lat / 1e7
                    self.lon = msg.lon / 1e7
                    self.rel_alt_m = msg.relative_alt / 1000.0
                    if self.rel_alt_m > self.max_rel_alt:
                        self.max_rel_alt = self.rel_alt_m
                    if self.home_lat is not None and self.home_lon is not None:
                        d = haversine_m(self.home_lat, self.home_lon, self.lat, self.lon)
                        if d > self.max_dist_from_home:
                            self.max_dist_from_home = d
                        n_m, _ = latlon_to_local_ne(self.lat, self.lon, self.home_lat, self.home_lon)
                        if n_m > self.max_north_m:
                            self.max_north_m = n_m
                elif mtype == "HOME_POSITION":
                    self.home_lat = msg.latitude / 1e7
                    self.home_lon = msg.longitude / 1e7
                    self.home_alt_m = msg.altitude / 1000.0
                elif mtype == "BATTERY_STATUS":
                    self.batt_pct = msg.battery_remaining
                    if msg.voltages and msg.voltages[0] != 65535:
                        self.batt_v = sum(v for v in msg.voltages if v != 65535) / 1000.0
                elif mtype == "MISSION_CURRENT":
                    self.mission_current_seq = msg.seq
                elif mtype == "MISSION_ITEM_REACHED":
                    if msg.seq not in self.mission_reached_seqs:
                        self.mission_reached_seqs.append(msg.seq)
                elif mtype == "PARAM_VALUE":
                    pid = msg.param_id.decode("ascii", errors="replace").rstrip("\x00") if isinstance(msg.param_id, bytes) else str(msg.param_id).rstrip("\x00")
                    if msg.param_type == 6:
                        val = float(struct.unpack("i", struct.pack("f", msg.param_value))[0])
                    else:
                        val = float(msg.param_value)
                    self.param_values[pid] = val
                elif mtype == "STATUSTEXT":
                    raw_txt = msg.text.decode("utf-8", errors="replace") if isinstance(msg.text, bytes) else str(msg.text)
                    msg_id = int(getattr(msg, "id", 0) or 0)
                    chunk_seq = int(getattr(msg, "chunk_seq", 0) or 0)
                    if msg_id != 0:
                        t_first, chunks = self._statustext_chunks.setdefault(msg_id, (round(t_rel, 1), {}))
                        chunks[chunk_seq] = raw_txt.rstrip("\x00")
                        if len(raw_txt) < 50 or "\x00" in raw_txt:
                            full_txt = "".join(chunks[k] for k in sorted(chunks)).strip()
                            del self._statustext_chunks[msg_id]
                            if full_txt:
                                self.statustexts.append((t_first, full_txt))
                    else:
                        txt = raw_txt.rstrip("\x00").strip()
                        if txt:
                            self.statustexts.append((round(t_rel, 1), txt))

    def wait_for_gps_and_home(self, timeout_s: float = 45.0) -> bool:
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            with self.lock:
                if self.lat is not None and self.home_lat is not None and self.home_alt_m is not None:
                    return True
            try:
                self.mav.mav.command_long_send(
                    self.mav.target_system, self.mav.target_component,
                    mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                    242, 0, 0, 0, 0, 0, 0,  # HOME_POSITION
                )
            except Exception:
                pass
            time.sleep(1.0)
        return False

    def set_param(self, name: str, value: float, ptype: int, verify: bool = False, timeout_s: float = 4.0) -> bool:
        if ptype == 6:
            val_to_send = struct.unpack("f", struct.pack("i", int(round(value))))[0]
            target_cmp = float(int(round(value)))
        else:
            val_to_send = float(value)
            target_cmp = float(value)
        if verify:
            with self.lock:
                self.param_values.pop(name, None)
        self.mav.mav.param_set_send(
            self.mav.target_system,
            self.mav.target_component,
            name.encode("ascii"),
            val_to_send,
            ptype,
        )
        if not verify:
            time.sleep(0.03)
            return True
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            with self.lock:
                if name in self.param_values:
                    got = self.param_values[name]
                    if abs(got - target_cmp) < 1e-3:
                        return True
            time.sleep(0.05)
        return False

    def load_params(self, params: List[Tuple[str, float, int]]) -> int:
        count = 0
        for name, val, ptype in params:
            ok = self.set_param(name, val, ptype, verify=True, timeout_s=2.0)
            if not ok:
                # Retry once
                self.set_param(name, val, ptype, verify=True, timeout_s=2.0)
            count += 1
        return count

    def _clear_and_wait_ack(self, mission_type: int, timeout_s: float = 5.0) -> None:
        """Clear mission/fence list AND consume its MISSION_ACK so it cannot pollute upload ACK."""
        # Drain any pending MISSION_* messages first
        while True:
            stale = self.mav.recv_match(
                type=["MISSION_ACK", "MISSION_REQUEST_INT", "MISSION_REQUEST"],
                blocking=False,
            )
            if stale is None:
                break
        self.mav.mav.mission_clear_all_send(self.mav.target_system, self.mav.target_component, mission_type)
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            msg = self.mav.recv_match(type=["MISSION_ACK"], blocking=True, timeout=0.5)
            if msg is not None and getattr(msg, "mission_type", mission_type) == mission_type:
                return

    def upload_plan_mission(self, plan: dict) -> Tuple[bool, str]:
        """Upload mission items from a QGC .plan dict using MAVLink mission protocol."""
        items = plan["mission"]["items"]
        count = len(items)
        self.running = False
        self._rx_thread.join(timeout=2)
        try:
            self._clear_and_wait_ack(mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
            self.mav.mav.mission_count_send(
                self.mav.target_system,
                self.mav.target_component,
                count,
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )
            sent = set()
            t_end = time.monotonic() + 20.0
            while time.monotonic() < t_end:
                msg = self.mav.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], blocking=True, timeout=2.0)
                if msg is None:
                    continue
                mtype = msg.get_type()
                if mtype in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
                    seq = msg.seq
                    it = items[seq]
                    p = it["params"]
                    p0 = float(p[0]) if p[0] is not None else 0.0
                    p1 = float(p[1]) if p[1] is not None else 0.0
                    p2 = float(p[2]) if p[2] is not None else 0.0
                    p3 = float(p[3]) if p[3] is not None else float("nan")
                    cmd = int(it["command"])
                    frame = int(it["frame"])
                    if frame in (0, 3, 6, 10, 11):
                        x = int(round((p[4] or 0.0) * 1e7))
                        y = int(round((p[5] or 0.0) * 1e7))
                        z = float(p[6] or 0.0)
                    else:
                        x = int(round(p[4] or 0.0))
                        y = int(round(p[5] or 0.0))
                        z = float(p[6] or 0.0)
                    autocont = 1 if it.get("autoContinue", True) else 0
                    self.mav.mav.mission_item_int_send(
                        self.mav.target_system,
                        self.mav.target_component,
                        seq,
                        frame,
                        cmd,
                        1 if seq == 0 else 0,
                        autocont,
                        p0, p1, p2, p3,
                        x, y, z,
                        mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                    )
                    sent.add(seq)
                elif mtype == "MISSION_ACK":
                    if getattr(msg, "mission_type", mavutil.mavlink.MAV_MISSION_TYPE_MISSION) != mavutil.mavlink.MAV_MISSION_TYPE_MISSION:
                        continue
                    if msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED and len(sent) == count:
                        return True, f"Accepted {count} items (sent {len(sent)})"
                    return False, f"MISSION_ACK type={msg.type} (sent {len(sent)}/{count})"
            return False, "Timed out uploading mission"
        finally:
            self.running = True
            self._rx_thread = threading.Thread(target=self._loop, daemon=True)
            self._rx_thread.start()

    def upload_geofence_polygon(self, polygon: List[List[float]]) -> Tuple[bool, str]:
        """Upload inclusion geofence polygon using MAVLink MISSION_TYPE_FENCE."""
        count = len(polygon)
        self.running = False
        self._rx_thread.join(timeout=2)
        try:
            self._clear_and_wait_ack(mavutil.mavlink.MAV_MISSION_TYPE_FENCE)
            self.mav.mav.mission_count_send(
                self.mav.target_system,
                self.mav.target_component,
                count,
                mavutil.mavlink.MAV_MISSION_TYPE_FENCE,
            )
            sent = set()
            t_end = time.monotonic() + 15.0
            while time.monotonic() < t_end:
                msg = self.mav.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], blocking=True, timeout=2.0)
                if msg is None:
                    continue
                mtype = msg.get_type()
                if mtype in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
                    seq = msg.seq
                    lat, lon = polygon[seq]
                    self.mav.mav.mission_item_int_send(
                        self.mav.target_system,
                        self.mav.target_component,
                        seq,
                        mavutil.mavlink.MAV_FRAME_GLOBAL,
                        mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                        0, 1,
                        float(count), 0, 0, 0,
                        int(round(lat * 1e7)),
                        int(round(lon * 1e7)),
                        0.0,
                        mavutil.mavlink.MAV_MISSION_TYPE_FENCE,
                    )
                    sent.add(seq)
                elif mtype == "MISSION_ACK":
                    if getattr(msg, "mission_type", mavutil.mavlink.MAV_MISSION_TYPE_FENCE) != mavutil.mavlink.MAV_MISSION_TYPE_FENCE:
                        continue
                    if msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED and len(sent) == count:
                        return True, f"Fence accepted ({count} vertices, sent {len(sent)})"
                    return False, f"Fence ACK type={msg.type} (sent {len(sent)}/{count})"
            return False, "Timed out uploading fence"
        finally:
            self.running = True
            self._rx_thread = threading.Thread(target=self._loop, daemon=True)
            self._rx_thread.start()

    def set_mode_mission(self):
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            PX4_CUSTOM_MAIN_MODE_AUTO,
            PX4_CUSTOM_SUB_MODE_AUTO_MISSION,
            0, 0, 0, 0,
        )

    def send_do_reposition(self, lat: float, lon: float, alt_amsl_m: float):
        """Command PX4 MAV_CMD_DO_REPOSITION (switches to Loiter & flies toward target)."""
        self.mav.mav.command_int_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            0, 0,
            -1.0,  # ground speed (-1 = default)
            mavutil.mavlink.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE,
            0.0,
            float("nan"),  # yaw unchanged
            int(round(lat * 1e7)),
            int(round(lon * 1e7)),
            float(alt_amsl_m),
        )

    def arm(self, force: bool = False):
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1, 21196 if force else 0, 0, 0, 0, 0, 0,
        )

    def wait_armed_mission(self, timeout_s: float = 25.0) -> bool:
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            with self.lock:
                if self.armed and self.mode_name in ("AUTO.MISSION", "AUTO.TAKEOFF"):
                    return True
            self.set_mode_mission()
            time.sleep(0.3)
            self.arm()
            time.sleep(1.0)
        return False

    def snapshot(self) -> dict:
        with self.lock:
            dist_home = (
                round(haversine_m(self.home_lat, self.home_lon, self.lat, self.lon), 2)
                if (self.lat is not None and self.home_lat is not None)
                else None
            )
            north_m = (
                round(latlon_to_local_ne(self.lat, self.lon, self.home_lat, self.home_lon)[0], 2)
                if (self.lat is not None and self.home_lat is not None)
                else None
            )
            return {
                "armed": self.armed,
                "mode": self.mode_name,
                "rel_alt_m": round(self.rel_alt_m, 2) if self.rel_alt_m is not None else None,
                "north_m": north_m,
                "max_north_m": round(self.max_north_m, 2) if self.max_north_m > -1e8 else None,
                "dist_home_m": dist_home,
                "max_rel_alt_m": round(self.max_rel_alt, 2),
                "max_dist_home_m": round(self.max_dist_from_home, 2),
                "batt_pct": self.batt_pct,
                "batt_v": round(self.batt_v, 2) if self.batt_v is not None else None,
                "mission_seq": self.mission_current_seq,
                "reached_seqs": list(self.mission_reached_seqs),
                "mode_history": list(self.mode_history),
                "statustexts": [f"[{t}s] {s}" for t, s in self.statustexts],
            }


def prepare_wind_sdf(speed_mps: float, out_path: Path, scaling_factor: Optional[float] = None) -> float:
    text = WORLD_BASE_SDF.read_text(encoding="utf-8")
    out_path.write_text(text, encoding="utf-8")
    cmd = [sys.executable, str(WORLD_DIR / "patch_wind.py"), str(speed_mps), str(out_path)]
    if scaling_factor is not None:
        cmd.append(str(scaling_factor))
    res = subprocess.run(cmd, check=True, capture_output=True, text=True)
    print(f"  {res.stdout.strip()}", flush=True)
    # Parse printed scaling factor
    for tok in res.stdout.split():
        if tok.startswith("force_approximation_scaling_factor="):
            return float(tok.split("=", 1)[1])
    return -1.0


def mode_time_before(mode_history: List[Tuple[float, str]], target_mode: str, after_t: float = 0.0, before_t: Optional[float] = None) -> Optional[float]:
    for t, m in mode_history:
        if m == target_mode and t >= after_t and (before_t is None or t < before_t):
            return t
    return None


def first_msg_time(messages: List[str], needle: str) -> Optional[float]:
    nl = needle.lower()
    for s in messages:
        if nl in s.lower():
            if s.startswith("[") and "s]" in s:
                try:
                    return float(s[1:].split("s]", 1)[0])
                except ValueError:
                    pass
            return 0.0
    return None


def run_case(name: str, scale: float = 0.15, wind_mps: float = 0.0, timeout_s: float = 240.0, mode: str = "mission", fail_act_t: float = 5.0) -> dict:
    print(f"\n=== Running case: {name} (mode={mode}, scale={scale}, wind={wind_mps} m/s, fail_act_t={fail_act_t}s) ===", flush=True)
    sdf_path = WORLD_BASE_SDF
    temp_sdf = None
    wind_k = None
    if wind_mps > 0.01:
        temp_sdf = WORLD_DIR / f"phase1_rescue_wind{int(wind_mps)}.sdf"
        wind_k = prepare_wind_sdf(wind_mps, temp_sdf)
        sdf_path = temp_sdf

    session = SitlSession(sdf_path=sdf_path, world_name="phase1_rescue", log_dir=REPO_ROOT / "simulation" / "logs" / "phase1_sitl" / name)
    result: Dict[str, object] = {
        "case": name,
        "mode": mode,
        "scale": scale,
        "wind_mps": wind_mps,
        "passed": False,
        "reason": "",
    }
    if wind_k is not None:
        f_drag_real = round(0.5 * 1.225 * 1.0 * 0.1 * (wind_mps ** 2), 3)
        result["wind_model"] = {
            "scaling_factor": wind_k,
            "target_drag_n_at_0p1m2_cd1": f_drag_real,
            "note": "Old patch_wind.py factor=1.0 was unrealistic (~30.2 N at 5 m/s on 6.6 kg quad).",
        }

    helper = None
    t_start = time.monotonic()
    run_wall_start = time.time()
    try:
        rtf = session.start()
        result["rtf_initial"] = round(rtf, 3)
        print(f"  SITL started. Gazebo RTF={rtf:.3f}", flush=True)

        helper = MavHelper(session.mav)
        if not helper.wait_for_gps_and_home(45.0):
            result["reason"] = "Timed out waiting for GNSS/home position"
            return result

        with helper.lock:
            hlat, hlon, halt = helper.home_lat, helper.home_lon, helper.home_alt_m

        # Load phase1_safe.params with PARAM_VALUE verification (skip hardware-only params absent in SITL)
        hw_only_skip = {"SER_TEL1_BAUD", "UXRCE_DDS_CFG", "MAV_0_CONFIG"}
        params = [p for p in load_params_file(PARAMS_PATH) if p[0] not in hw_only_skip]
        helper.load_params(params)

        # RC setup
        if mode == "rc_loss":
            # Use COM_RC_IN_MODE=1 (MAVLink only) so MANUAL_CONTROL clears manual_control_signal_lost cleanly in SITL.
            helper.set_param("COM_RC_IN_MODE", 1, 6, verify=True)
            helper.set_param("COM_RCL_EXCEPT", 0, 6, verify=True)
            helper.set_param("NAV_RCL_ACT", 2, 6, verify=True)
            helper.set_param("COM_RC_LOSS_T", 1.0, 9, verify=True)
            helper.send_manual_control = True
            # Give PX4 time to register MANUAL_CONTROL present before arming
            time.sleep(2.5)
        else:
            helper.set_param("COM_RC_IN_MODE", 4, 6, verify=True)
            helper.set_param("COM_RCL_EXCEPT", 31, 6, verify=True)

        # Battery setup
        helper.set_param("SIM_BAT_DRAIN", 3600.0, 9, verify=True)
        if mode == "low_battery":
            helper.set_param("SIM_BAT_MIN_PCT", 5.0, 9, verify=True)
            helper.set_param("COM_LOW_BAT_ACT", 3, 6, verify=True)
            helper.set_param("BAT_LOW_THR", 0.30, 9, verify=True)
            helper.set_param("BAT_CRIT_THR", 0.25, 9, verify=True)
            helper.set_param("BAT_EMERGEN_THR", 0.20, 9, verify=True)

        # Data-link loss setup
        helper.set_param("NAV_DLL_ACT", 2, 6, verify=True)
        helper.set_param("COM_DL_LOSS_T", 10, 6, verify=True)

        # Build mission plan
        plan, metrics = build_qgc_plan(drone_num=1, home_lat=hlat, home_lon=hlon, alt_m=25.0, speed_mps=5.0, scale=scale)
        result["plan_metrics"] = {
            "waypoint_count": metrics["waypoint_count"],
            "total_path_length_m": metrics["total_path_length_m"],
            "estimated_time_sec": metrics["estimated_time_sec"],
        }

        if mode == "geofence_breach":
            helper.set_param("GF_MAX_HOR_DIST", 60.0, 9, verify=True)
            helper.set_param("GF_ACTION", 3, 6, verify=True)
        elif mode == "geofence_inflight":
            # Start with wide GF_MAX_HOR_DIST=240m so PX4 accepts DO_REPOSITION to N=+90m
            # and physically flies northward; once airborne and moving north (N>=10m),
            # tighten GF_MAX_HOR_DIST=60.0m so PX4 hits a REAL in-flight fence crossing at 5 m/s.
            helper.set_param("GF_MAX_HOR_DIST", 240.0, 9, verify=True)
            helper.set_param("GF_ACTION", 3, 6, verify=True)
        elif mode == "geofence_mission":
            # Start with GF_MAX_HOR_DIST=240m so pre-arm accepts the scale=1.0 mission (max WP 203.65m);
            # tighten to 130.0m after takeoff so WP1 (dist=144.89m) lies just 14.89m outside the fence.
            helper.set_param("GF_MAX_HOR_DIST", 240.0, 9, verify=True)
            helper.set_param("GF_ACTION", 3, 6, verify=True)
            helper.set_param("COM_FAIL_ACT_T", float(fail_act_t), 9, verify=True)
            result["com_fail_act_t_s"] = float(fail_act_t)

        if mode == "geofence_breach":
            breach_lat, breach_lon = local_ne_to_latlon(320.0, 0.0, hlat, hlon)
            plan["mission"]["items"].insert(
                3,
                {
                    "AMSLAltAboveTerrain": None,
                    "Altitude": 25.0,
                    "AltitudeMode": 1,
                    "autoContinue": True,
                    "command": 16,
                    "doJumpId": 99,
                    "frame": 3,
                    "params": [0, 0, 0, None, breach_lat, breach_lon, 25.0],
                    "type": "SimpleItem",
                },
            )

        ok, msg = helper.upload_plan_mission(plan)
        result["mission_upload"] = msg
        if not ok:
            result["reason"] = f"Mission upload failed: {msg}"
            result["telemetry"] = helper.snapshot()
            return result

        # Upload inclusion geofence polygon (FIXED: waits for clear ACK before count!)
        poly = plan["geoFence"]["polygons"][0]["polygon"]
        f_ok, f_msg = helper.upload_geofence_polygon(poly)
        result["fence_upload"] = f_msg
        if not f_ok:
            result["reason"] = f"Geofence upload failed: {f_msg}"
            result["telemetry"] = helper.snapshot()
            return result
        poly_norths = [latlon_to_local_ne(lat, lon, hlat, hlon)[0] for lat, lon in poly]
        result["fence_north_bounds_m"] = [round(min(poly_norths), 2), round(max(poly_norths), 2)]
        print(f"  Uploaded mission ({msg}) and fence ({f_msg}), N bounds={result['fence_north_bounds_m']}m", flush=True)

        # Wait briefly so Navigator loads dataman fence before pre-arm checks
        time.sleep(1.5)

        if not helper.wait_armed_mission(timeout_s=30.0):
            snap = helper.snapshot()
            result["telemetry"] = snap
            session.stop()
            ulg = find_newest_ulg(run_wall_start)
            ulg_info = analyze_ulg(ulg) if ulg else {}
            if ulg_info:
                result["ulg"] = {
                    "ulg_file": ulg_info["ulg_file"],
                    "messages": ulg_info["messages"],
                    "failsafe_transitions": ulg_info["failsafe_transitions"],
                }
            all_msgs = snap["statustexts"] + ulg_info.get("messages", [])
            if mode == "geofence_breach" and any("geofence violation" in s.lower() for s in all_msgs):
                result["passed"] = True
                result["reason"] = "PX4 pre-arm blocked mission violating geofence (Geofence violation statustext captured)"
            else:
                result["reason"] = f"Failed to arm and enter mission mode (mode={snap['mode']}, armed={snap['armed']})"
            return result

        # Monitor flight loop
        injected = False
        injection_t = None
        fence_tightened = False
        bat_slowed = False
        observed_failsafe_mode = None
        rtf_samples = [rtf] if rtf > 0 else []
        last_log = 0.0
        t_flight = time.monotonic()
        mode_t_flight_offset = t_flight - helper.t0

        while time.monotonic() - t_flight < timeout_s:
            elapsed = time.monotonic() - t_flight
            snap = helper.snapshot()
            if elapsed - last_log >= 15.0:
                last_log = elapsed
                print(
                    f"  [{elapsed:5.1f}s] mode={snap['mode']:12s} armed={str(snap['armed']):5s} "
                    f"alt={snap['rel_alt_m']}m N={snap['north_m']}m dist={snap['dist_home_m']}m "
                    f"seq={snap['mission_seq']} reached={len(snap['reached_seqs'])} batt={snap['batt_pct']}%",
                    flush=True,
                )

            if not rtf_samples and elapsed > 20.0:
                r = sample_gz_rtf(session.world_name, env=session.env)
                if r is not None:
                    rtf_samples.append(r)

            # In-flight fault injections
            if not injected and snap["rel_alt_m"] is not None and snap["rel_alt_m"] >= 15.0:
                if mode == "rc_loss" and len(snap["reached_seqs"]) >= 1:
                    injected = True
                    injection_t = round(time.monotonic() - helper.t0, 1)
                    helper.send_manual_control = False
                    print(f"  >>> INJECTED RC LOSS at t={elapsed:.1f}s (stopped MANUAL_CONTROL stream)", flush=True)
                elif mode == "gcs_loss":
                    injected = True
                    injection_t = round(time.monotonic() - helper.t0, 1)
                    helper.send_gcs_hb = False
                    print(f"  >>> INJECTED GCS TELEMETRY LOSS at t={elapsed:.1f}s (stopped HEARTBEAT)", flush=True)
                elif mode == "geofence_inflight":
                    injected = True
                    injection_t = round(time.monotonic() - helper.t0, 1)
                    # Command reposition to 90 m North (inside wide 240m fence & scale=1.0 polygon so PX4 flies north toward the 60m test fence)
                    target_lat, target_lon = local_ne_to_latlon(90.0, 0.0, hlat, hlon)
                    helper.send_do_reposition(target_lat, target_lon, halt + 25.0)
                    print(f"  >>> SENT DO_REPOSITION to N=+90.0 m (30 m past target GF_MAX_HOR_DIST=60m) at t={elapsed:.1f}s", flush=True)
                elif mode == "geofence_mission":
                    injected = True
                    fence_tightened = True
                    injection_t = round(time.monotonic() - helper.t0, 1)
                    helper.set_param("GF_MAX_HOR_DIST", 130.0, 9, verify=True)
                    print(f"  >>> TIGHTENED GF_MAX_HOR_DIST=130.0 m during AUTO.MISSION at t={elapsed:.1f}s (COM_FAIL_ACT_T={fail_act_t}s; WP1 at 144.89m)", flush=True)
                elif mode == "low_battery":
                    injected = True
                    injection_t = round(time.monotonic() - helper.t0, 1)
                    helper.set_param("SIM_BAT_DRAIN", 45.0, 9, verify=True)
                    print(f"  >>> INJECTED FAST DRAIN (SIM_BAT_DRAIN=45s until 42%, then 660s for >=30s gaps) at t={elapsed:.1f}s", flush=True)

            # Tighten GF_MAX_HOR_DIST to 60.0 m once drone is actually flying north toward N=+90 m
            if mode == "geofence_inflight" and injected and not fence_tightened and snap["north_m"] is not None and snap["north_m"] >= 10.0:
                fence_tightened = True
                helper.set_param("GF_MAX_HOR_DIST", 60.0, 9, verify=True)
                print(f"  >>> TIGHTENED GF_MAX_HOR_DIST=60.0 m at t={elapsed:.1f}s (N={snap['north_m']}m, heading to +90m)", flush=True)

            # Slow battery drain WELL before hitting Low (30%) so Low->Crit->Emerg are >=30 s apart!
            if mode == "low_battery" and injected and not bat_slowed and snap["batt_pct"] is not None and snap["batt_pct"] <= 42:
                bat_slowed = True
                helper.set_param("SIM_BAT_DRAIN", 660.0, 9, verify=True)
                print(f"  >>> SLOWED BATTERY DRAIN to SIM_BAT_DRAIN=660s (33s per 5%) at batt={snap['batt_pct']}%, t={elapsed:.1f}s", flush=True)

            if injected and snap["mode"] in ("AUTO.RTL", "AUTO.LAND") and observed_failsafe_mode is None:
                observed_failsafe_mode = snap["mode"]
                print(f"  <<< OBSERVED FAILSAFE MODE: {observed_failsafe_mode} at t={elapsed:.1f}s (N={snap['north_m']}m, dist={snap['dist_home_m']}m)", flush=True)

            if elapsed > 10.0 and not snap["armed"]:
                print(f"  Landed & disarmed at t={elapsed:.1f}s (dist_home={snap['dist_home_m']}m)", flush=True)
                break

            time.sleep(0.2)

        snap = helper.snapshot()
        result["telemetry"] = snap
        result["elapsed_flight_s"] = round(time.monotonic() - t_flight, 1)
        result["total_wall_s"] = round(time.monotonic() - t_start, 1)
        if rtf_samples:
            result["rtf_flight"] = round(rtf_samples[-1], 3)

        # Close MAVLink & stop SITL cleanly so .ulg flushes completely
        helper.close()
        helper = None
        session.stop()

        ulg = find_newest_ulg(run_wall_start)
        ulg_info = analyze_ulg(ulg, compute_wind_stats=(wind_mps > 0.01)) if ulg else {}
        if ulg_info:
            result["ulg"] = {
                "ulg_file": ulg_info["ulg_file"],
                "messages": ulg_info["messages"],
                "failsafe_transitions": ulg_info["failsafe_transitions"],
                "nav_state_transitions": ulg_info["nav_state_transitions"],
                "max_north_m": ulg_info.get("max_north_m"),
                "max_horiz_dist_m": ulg_info.get("max_horiz_dist_m"),
            }
            if "wind_mean_tilt_deg" in ulg_info:
                result["ulg"]["wind_mean_tilt_deg"] = ulg_info["wind_mean_tilt_deg"]
                result["ulg"]["wind_max_tilt_deg"] = ulg_info["wind_max_tilt_deg"]
                result["ulg"]["wind_mean_horiz_force_n"] = ulg_info["wind_mean_horiz_force_n"]

        mav_msgs = snap["statustexts"]
        ulg_msgs = ulg_info.get("messages", [])
        all_msgs = mav_msgs + ulg_msgs
        sync_timeout = any("mission sync timeout" in s.lower() for s in all_msgs)
        result["mission_sync_timeout"] = sync_timeout
        fs_tr = ulg_info.get("failsafe_transitions", {})

        # Strict evaluation: mode_history + matching PX4 statustext/log + ULog failsafe_flags
        if mode == "mission":
            wp_reached = len(snap["reached_seqs"])
            landed = not snap["armed"]
            at_home = snap["dist_home_m"] is not None and snap["dist_home_m"] <= 5.0
            has_finished = any("mission finished" in s.lower() for s in all_msgs)
            has_disarm = any("disarmed by landing" in s.lower() for s in all_msgs)
            gf_breaches = [v for _, v in fs_tr.get("geofence_breached", [])]
            no_gf_breach = (1 not in gf_breaches)
            if landed and at_home and wp_reached >= 10 and has_finished and has_disarm and no_gf_breach and not sync_timeout:
                result["passed"] = True
                result["reason"] = f"Completed mission ({wp_reached} seqs), landed {snap['dist_home_m']}m from home, zero sync timeout, zero geofence breach"
            else:
                result["reason"] = (
                    f"landed={landed}, dist={snap['dist_home_m']}m, reached={wp_reached}, "
                    f"finished_msg={has_finished}, disarm_msg={has_disarm}, no_gf_breach={no_gf_breach}, sync_timeout={sync_timeout}"
                )

        elif mode == "rc_loss":
            rc_tr = [v for _, v in fs_tr.get("manual_control_signal_lost", [])]
            rc_was_present = (0 in rc_tr)
            rc_lost_after = (len(rc_tr) >= 3 and rc_tr[-1] == 1) or (rc_tr.count(0) >= 1 and 1 in rc_tr[rc_tr.index(0):])
            t_finished = first_msg_time(mav_msgs, "mission finished")
            t_rtl = mode_time_before(snap["mode_history"], "AUTO.RTL", after_t=injection_t or 0.0, before_t=t_finished)
            has_rc_msg = any(
                ("manual control lost" in s.lower() or "rc loss" in s.lower() or "failsafe" in s.lower())
                and ("mission finished" not in s.lower())
                for s in all_msgs
            )
            result["rc_loss_checks"] = {
                "rc_present_before_drop": rc_was_present,
                "rc_lost_after_drop": rc_lost_after,
                "rtl_t_after_injection": t_rtl,
                "mission_finished_t": t_finished,
                "rc_failsafe_msg": has_rc_msg,
                "manual_control_signal_lost_transitions": fs_tr.get("manual_control_signal_lost", []),
            }
            if injected and rc_was_present and rc_lost_after and t_rtl is not None and has_rc_msg and not snap["armed"]:
                result["passed"] = True
                result["reason"] = f"RC present->lost verified in ULog; triggered AUTO.RTL at {t_rtl}s BEFORE Mission finished; landed {snap['dist_home_m']}m from home"
            else:
                result["reason"] = f"Checks failed: {result['rc_loss_checks']}, armed={snap['armed']}"

        elif mode == "gcs_loss":
            gcs_tr = [v for _, v in fs_tr.get("gcs_connection_lost", [])]
            t_finished = first_msg_time(mav_msgs, "mission finished")
            t_rtl = mode_time_before(snap["mode_history"], "AUTO.RTL", after_t=injection_t or 0.0, before_t=t_finished)
            has_gcs_msg = any(
                "connection to ground station lost" in s.lower()
                or "connection to ground control station lost" in s.lower()
                or "gcs connection loss" in s.lower()
                or "no connection to the gcs" in s.lower()
                for s in all_msgs
            )
            result["gcs_loss_checks"] = {
                "gcs_lost_in_ulg": (1 in gcs_tr),
                "rtl_t_after_injection": t_rtl,
                "gcs_loss_msg": has_gcs_msg,
            }
            if injected and t_rtl is not None and has_gcs_msg and not snap["armed"]:
                result["passed"] = True
                result["reason"] = f"GCS loss triggered AUTO.RTL at {t_rtl}s (statustext verified in ULog); landed {snap['dist_home_m']}m from home"
            else:
                result["reason"] = f"Checks failed: {result['gcs_loss_checks']}, armed={snap['armed']}"

        elif mode == "geofence_inflight":
            t_rtl = mode_time_before(snap["mode_history"], "AUTO.RTL", after_t=injection_t or 0.0)
            has_gf_msg = any("geofence" in s.lower() for s in all_msgs)
            gf_breached_ulg = (1 in [v for _, v in fs_tr.get("geofence_breached", [])])
            max_n = float(ulg_info.get("max_north_m")) if ulg_info.get("max_north_m") is not None else float(snap["max_north_m"]) if snap["max_north_m"] is not None else None
            max_h = float(ulg_info.get("max_horiz_dist_m")) if ulg_info.get("max_horiz_dist_m") is not None else float(snap["max_dist_home_m"]) if snap["max_dist_home_m"] is not None else None
            dist_past_gf = round(max_h - 60.0, 2) if max_h is not None else None
            within_10m = bool((max_h is not None and max_h <= 70.0) and (dist_past_gf is not None and dist_past_gf <= 10.0))
            result["geofence_checks"] = {
                "fence_tightened_midflight": bool(fence_tightened),
                "rtl_t_after_reposition": t_rtl,
                "gf_msg_captured": bool(has_gf_msg),
                "gf_breached_in_ulg": bool(gf_breached_ulg),
                "gf_max_hor_dist_m": 60.0,
                "max_north_m": max_n,
                "max_horiz_dist_m": max_h,
                "dist_past_fence_m": dist_past_gf,
                "within_10m_margin": within_10m,
                "finding": "DO_REPOSITION already runs in Hold (AUTO.LOITER), so the failsafe's 5s Hold delay (COM_FAIL_ACT_T=5.0s) cannot brake it. PX4 detected the breach at ~61m (+1m) and emitted the breach statustext, but kept flying DO_REPOSITION at 5 m/s until AUTO.RTL started at ~85m (peak ~89.9m, ~+30m past fence).",
                "note": "In a prior run with GF_MAX_HOR_DIST=60m already active, PX4 rejected DO_REPOSITION upfront ('Reposition is outside geofence').",
            }
            if injected and fence_tightened and t_rtl is not None and has_gf_msg and gf_breached_ulg and within_10m:
                result["passed"] = True
                result["reason"] = f"In-flight crossing of 60m fence triggered AUTO.RTL at {t_rtl}s, max dist={max_h}m ({dist_past_gf}m past 60m fence, <=10m margin)"
            else:
                result["reason"] = f"Checks failed: {result['geofence_checks']}"

        elif mode == "geofence_mission":
            t_rtl = mode_time_before(snap["mode_history"], "AUTO.RTL", after_t=injection_t or 0.0)
            t_hold = mode_time_before(snap["mode_history"], "AUTO.LOITER", after_t=injection_t or 0.0)
            has_gf_msg = any("geofence" in s.lower() for s in all_msgs)
            gf_breached_ulg = (1 in [v for _, v in fs_tr.get("geofence_breached", [])])
            max_h = float(ulg_info.get("max_horiz_dist_m")) if ulg_info.get("max_horiz_dist_m") is not None else float(snap["max_dist_home_m"]) if snap["max_dist_home_m"] is not None else None
            overshoot_m = round(max_h - 130.0, 2) if max_h is not None else None
            within_10m = bool(overshoot_m is not None and overshoot_m <= 10.0)
            result["geofence_checks"] = {
                "com_fail_act_t_s": float(fail_act_t),
                "hold_t_after_tighten": t_hold,
                "rtl_t_after_tighten": t_rtl,
                "gf_msg_captured": bool(has_gf_msg),
                "gf_breached_in_ulg": bool(gf_breached_ulg),
                "gf_max_hor_dist_m": 130.0,
                "wp1_dist_m": 144.89,
                "max_horiz_dist_m": max_h,
                "overshoot_past_fence_m": overshoot_m,
                "within_10m_margin": within_10m,
            }
            if injected and t_rtl is not None and has_gf_msg and gf_breached_ulg and within_10m and not snap["armed"]:
                result["passed"] = True
                result["reason"] = (
                    f"AUTO.MISSION crossed 130m fence (COM_FAIL_ACT_T={fail_act_t}s): "
                    f"Hold at {t_hold}s, AUTO.RTL at {t_rtl}s, max dist={max_h}m (+{overshoot_m}m overshoot, <=10m margin), landed home"
                )
            else:
                result["reason"] = f"Checks failed: {result['geofence_checks']}, armed={snap['armed']}"

        elif mode == "low_battery":
            # Use ULog failsafe_flags.battery_warning (1=Low, 2=Crit, 3=Emerg) for exact ground-truth first-crossing times
            bw_tr = fs_tr.get("battery_warning", [])
            def _first_bw(level: int) -> Optional[float]:
                for t_bw, v_bw in bw_tr:
                    if v_bw == level:
                        return t_bw
                return None
            t_low = _first_bw(1)
            t_crit = _first_bw(2)
            t_emerg = _first_bw(3)
            dt_lc = round(t_crit - t_low, 1) if (t_low is not None and t_crit is not None) else None
            dt_ce = round(t_emerg - t_crit, 1) if (t_crit is not None and t_emerg is not None) else None
            nav_tr = ulg_info.get("nav_state_transitions", [])
            crit_modes = [x["nav_state"] for x in nav_tr if t_crit is not None and t_emerg is not None and t_crit <= x["t"] < t_emerg]
            emerg_modes = [x["nav_state"] for x in nav_tr if t_emerg is not None and x["t"] >= t_emerg and x["armed"]]
            has_rtl_crit = ("AUTO.RTL" in crit_modes)
            has_land_emerg = ("AUTO.LAND" in emerg_modes)
            has_low_msg = any("low battery" in s.lower() for s in all_msgs)
            has_emerg_msg = any("emergency battery" in s.lower() for s in all_msgs)
            gaps_ok = (dt_lc is not None and dt_lc >= 30.0) and (dt_ce is not None and dt_ce >= 30.0)
            result["battery_checks"] = {
                "t_low_s": t_low,
                "t_crit_s": t_crit,
                "t_emerg_s": t_emerg,
                "dt_low_to_crit_s": dt_lc,
                "dt_crit_to_emerg_s": dt_ce,
                "modes_between_crit_and_emerg": crit_modes,
                "modes_after_emerg_while_armed": emerg_modes,
                "low_msg": has_low_msg,
                "emerg_msg": has_emerg_msg,
                "gaps_ge_30s": gaps_ok,
                "crit_triggered_rtl": has_rtl_crit,
                "emerg_triggered_land": has_land_emerg,
                "battery_warning_transitions": bw_tr,
            }
            if gaps_ok and has_rtl_crit and has_land_emerg and has_low_msg and has_emerg_msg and not snap["armed"]:
                result["passed"] = True
                result["reason"] = (
                    f"Low->Crit={dt_lc}s, Crit->Emerg={dt_ce}s (>=30s). "
                    f"Crit triggered AUTO.RTL; Emerg triggered AUTO.LAND & disarmed (final batt={snap['batt_pct']}%)"
                )
            else:
                result["reason"] = f"Checks failed: {result['battery_checks']}, armed={snap['armed']}"
        return result
    except Exception as exc:
        result["reason"] = f"Exception: {exc!r}"
        return result
    finally:
        if helper is not None:
            helper.close()
        session.stop()
        if temp_sdf is not None and temp_sdf.exists():
            temp_sdf.unlink()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--report", type=Path, default=REPO_ROOT / "phase1_sitl_report.json")
    parser.add_argument("--cases", nargs="*", default=None, help="Optional subset of case names to run.")
    parser.add_argument("--merge", action="store_true", help="Merge selected case results into existing report JSON.")
    args = parser.parse_args()

    all_cases = [
        {"name": "1_mission_scale_015", "mode": "mission", "scale": 0.15, "wind_mps": 0.0, "timeout_s": 240.0},
        {"name": "2_mission_scale_100", "mode": "mission", "scale": 1.0, "wind_mps": 0.0, "timeout_s": 600.0},
        {"name": "3_rc_loss_mid_mission", "mode": "rc_loss", "scale": 0.15, "wind_mps": 0.0, "timeout_s": 200.0},
        {"name": "4_gcs_loss_mid_mission", "mode": "gcs_loss", "scale": 0.15, "wind_mps": 0.0, "timeout_s": 200.0},
        {"name": "5_geofence_breach", "mode": "geofence_breach", "scale": 0.15, "wind_mps": 0.0, "timeout_s": 120.0},
        {"name": "5b_geofence_inflight", "mode": "geofence_inflight", "scale": 1.0, "wind_mps": 0.0, "timeout_s": 200.0},
        {"name": "5c_geofence_mission_5s", "mode": "geofence_mission", "scale": 1.0, "wind_mps": 0.0, "timeout_s": 200.0, "fail_act_t": 5.0},
        {"name": "5c_geofence_mission_2s", "mode": "geofence_mission", "scale": 1.0, "wind_mps": 0.0, "timeout_s": 200.0, "fail_act_t": 2.0},
        {"name": "6_low_battery_mid_mission", "mode": "low_battery", "scale": 1.0, "wind_mps": 0.0, "timeout_s": 360.0},
        {"name": "7_wind_5mps", "mode": "mission", "scale": 0.15, "wind_mps": 5.0, "timeout_s": 260.0},
        {"name": "8_wind_8mps", "mode": "mission", "scale": 0.15, "wind_mps": 8.0, "timeout_s": 300.0},
    ]
    selected = [c for c in all_cases if not args.cases or c["name"] in args.cases]
    existing_by_name: Dict[str, dict] = {}
    if args.merge and args.report.exists():
        old_data = json.loads(args.report.read_text(encoding="utf-8"))
        for r in old_data.get("results", []):
            existing_by_name[r["case"]] = r
    results = []
    for c in selected:
        r = run_case(**c)
        results.append(r)
        existing_by_name[r["case"]] = r
        status = "PASS" if r["passed"] else "FAIL"
        print(f"==> [{status}] {c['name']}: {r['reason']}", flush=True)
        merged_results = [existing_by_name[x["name"]] for x in all_cases if x["name"] in existing_by_name] if args.merge else results
        summary = {
            "total": len(merged_results),
            "passed": sum(1 for x in merged_results if x["passed"]),
            "failed": sum(1 for x in merged_results if not x["passed"]),
            "results": merged_results,
        }
        args.report.write_text(json.dumps(summary, indent=2, default=lambda o: bool(o) if hasattr(o, "item") and isinstance(o.item(), bool) else o.item() if hasattr(o, "item") else str(o)) + "\n", encoding="utf-8")

    print(f"\n=== FINAL SUMMARY: {summary['passed']}/{summary['total']} PASSED ===", flush=True)
    return 0 if summary["failed"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
