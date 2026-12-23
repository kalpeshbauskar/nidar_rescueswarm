#!/usr/bin/env python3
"""
NIDAR RescueSwarm // Mission Control Centre (Dual-Drone ArduCopter & ROS/Gazebo)
================================================================================
Single-screen ground monitoring station for two autonomous rescue drones.
Displays live telemetry, search plans, map with numbered survivors, unified
survivor list (with duplicate flagging), UDP H.264 video feeds, mission timer
from first take-off (15 / 30 min marks), and ONE flight command only:
ABORT ALL / RETURN HOME.

Never displays a value that was not received (shows "--" until data arrives,
red NO LINK after 2 s without a heartbeat, greyed-out stale values).

Usage (Ubuntu 22.04 WSL, no ROS required):
    python3 control_centre.py --source mavlink \\
        --drone1 udpin:127.0.0.1:14600 \\
        --drone2 udpin:127.0.0.1:14610 \\
        --plan1 ~/sim_test/search_d1_drone1.plan \\
        --plan2 ~/sim_test/search_d2_drone2.plan

Usage (legacy Gazebo/PX4 ROS2 source):
    python3 control_centre.py --source ros
"""

import argparse
import collections
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import select
import socket
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")

# Configure Qt cleanly for both WSLg/desktop and headless offscreen testing
if os.environ.get("QT_QPA_PLATFORM") is None and os.environ.get("DISPLAY"):
    os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
_QT_PLUGIN_DIR = "/usr/lib/x86_64-linux-gnu/qt5/plugins"
if os.path.isdir(_QT_PLUGIN_DIR):
    os.environ.setdefault("QT_QPA_PLATFORM_PLUGIN_PATH", _QT_PLUGIN_DIR)
os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
os.environ.setdefault("LIBGL_DRI3_DISABLE", "1")

import cv2
import numpy as np

if os.path.isdir(_QT_PLUGIN_DIR):
    os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = _QT_PLUGIN_DIR

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF, QBrush
from PyQt5.QtCore import QPointF
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMainWindow,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QSizePolicy,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)


# ---------------------------------------------------------------------------
# Constants & Protocol Mappings
# ---------------------------------------------------------------------------
EARTH_R = 6378137.0
LINK_TIMEOUT_S = 2.0
DUP_RADIUS_M = 5.0
VIDEO_STALE_S = 2.0
ABORT_MAX_RETRIES = 5
ABORT_RETRY_INTERVAL_S = 1.0

ARDUPILOT_MODES = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    7: "CIRCLE",
    9: "LAND",
    11: "DRIFT",
    13: "SPORT",
    14: "FLIP",
    15: "AUTOTUNE",
    16: "POSHOLD",
    17: "BRAKE",
    18: "THROW",
    19: "AVOID_ADSB",
    20: "GUIDED_NOGPS",
    21: "SMART_RTL",
    22: "FLOWHOLD",
    23: "FOLLOW",
    24: "ZIGZAG",
    25: "SYSTEMID",
    26: "AUTOROTATE",
    27: "AUTO_RTL",
}

GPS_FIX_TYPES = {
    0: "NO GPS",
    1: "NO FIX",
    2: "2D FIX",
    3: "3D FIX",
    4: "3D DGPS",
    5: "RTK FLOAT",
    6: "RTK FIXED",
    7: "STATIC",
    8: "PPP",
}

MAV_RESULT_NAMES = {
    0: "ACCEPTED",
    1: "TEMP_REJECTED",
    2: "DENIED",
    3: "UNSUPPORTED",
    4: "FAILED",
    5: "IN_PROGRESS",
    6: "CANCELLED",
}

MAV_CMD_WAYPOINT = 16
MAV_CMD_RTL = 20
MAV_CMD_TAKEOFF = 22
MAV_COMP_ONBOARD_COMPUTER = 191

# Fallback origin used only by the legacy ROS local-NED source
ROS_ORIGIN_LAT = 47.397971057728974
ROS_ORIGIN_LON = 8.546163739800146


class LocalFrame:
    """Flat-earth lat/lon <-> north/east metres conversion."""

    def __init__(self, lat0: float, lon0: float):
        self.lat0 = lat0
        self.lon0 = lon0
        self.kn = math.radians(1.0) * EARTH_R
        self.ke = self.kn * math.cos(math.radians(lat0))

    def ne(self, lat: float, lon: float):
        return ((lat - self.lat0) * self.kn, (lon - self.lon0) * self.ke)

    def ll(self, n: float, e: float):
        return (self.lat0 + n / self.kn, self.lon0 + e / self.ke)


def geo_dist_m(a, b) -> float:
    fr = LocalFrame(a[0], a[1])
    dn, de = fr.ne(b[0], b[1])
    return math.hypot(dn, de)


def fmt_num(val, spec: str = ".1f", suffix: str = "") -> str:
    if val is None:
        return "--"
    try:
        return f"{val:{spec}}{suffix}"
    except Exception:
        return "--"


def fmt_hms(seconds: float) -> str:
    s = max(0, int(seconds))
    return f"{s // 3600:02d}:{(s % 3600) // 60:02d}:{s % 60:02d}"


def utc_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


# ---------------------------------------------------------------------------
# Search Plan Loader (.plan JSON from make_search_plan.py)
# ---------------------------------------------------------------------------
class SearchPlan:
    """Holds boundary polygon, search route waypoints, home and coverage info."""

    def __init__(self, path: str, drone_id: int):
        self.path = os.path.expanduser(path)
        self.drone_id = drone_id
        self.boundary = []          # [(lat, lon), ...]
        self.home = None            # (lat, lon)
        self.waypoints = []         # [(lat, lon), ...] (search WAYPOINT items only)
        self.wp_seqs = []           # [1-based ArduPilot seq, ...] matching waypoints
        self.total_items = 0        # mission item count (excl. home item 0)
        self.search_alt = None
        self.area_poly = []         # bounding hull polygon of search waypoints

        with open(self.path, encoding="utf-8") as fh:
            data = json.load(fh)

        polys = data.get("geoFence", {}).get("polygons", [])
        if polys:
            raw = polys[0].get("polygon", [])
            self.boundary = [(float(p[0]), float(p[1])) for p in raw]

        mission = data.get("mission", {})
        hp = mission.get("plannedHomePosition")
        if hp and len(hp) >= 2:
            self.home = (float(hp[0]), float(hp[1]))

        items = mission.get("items", [])
        self.total_items = len(items)
        for idx, it in enumerate(items):
            cmd = it.get("command")
            params = it.get("params", [])
            seq = idx + 1  # ArduPilot keeps home as seq 0
            if cmd == MAV_CMD_WAYPOINT and len(params) >= 6:
                lat, lon = float(params[4]), float(params[5])
                self.waypoints.append((lat, lon))
                self.wp_seqs.append(seq)
                if self.search_alt is None and len(params) >= 7:
                    self.search_alt = float(params[6])
            elif cmd == MAV_CMD_TAKEOFF and self.search_alt is None and len(params) >= 7:
                self.search_alt = float(params[6])

        if self.waypoints:
            self.area_poly = self._convex_hull_ll(self.waypoints)

    @staticmethod
    def _convex_hull_ll(pts):
        """Monotonic chain convex hull on (lat, lon) tuples for shading each drone area."""
        uniq = sorted(set(pts))
        if len(uniq) <= 2:
            return uniq

        def cross(o, a, b):
            return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

        lower = []
        for p in uniq:
            while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
                lower.pop()
            lower.append(p)
        upper = []
        for p in reversed(uniq):
            while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
                upper.pop()
            upper.append(p)
        return lower[:-1] + upper[:-1]

    def progress_pct(self, current_seq, onboard_state=None):
        """Returns 0..100 search completion estimate, or None if unknown."""
        if not self.wp_seqs or current_seq is None:
            return None
        if onboard_state in ("SEARCH DONE (NO DELIV)", "DELIVER", "RETURNING", "LANDED"):
            return 100.0
        first_seq = self.wp_seqs[0]
        last_seq = self.wp_seqs[-1]
        if current_seq < first_seq:
            return 0.0
        if current_seq >= last_seq:
            return 100.0
        span = max(1, last_seq - first_seq)
        return max(0.0, min(100.0, (current_seq - first_seq) * 100.0 / span))


# ---------------------------------------------------------------------------
# Session Logger (saves all telemetry, messages, commands in logs/<date_time>/)
# ---------------------------------------------------------------------------
class SessionLogger:
    """Thread-safe JSONL session logger."""

    def __init__(self, base_dir: str, meta: dict):
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.dir = Path(os.path.expanduser(base_dir)) / ts
        self.dir.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()
        self._last_tel_write = {}

        with open(self.dir / "session.json", "w", encoding="utf-8") as fh:
            json.dump({"started_utc": utc_iso(), **meta}, fh, indent=2)

        self._f_tel = open(self.dir / "telemetry.jsonl", "a", encoding="utf-8")
        self._f_msg = open(self.dir / "messages.jsonl", "a", encoding="utf-8")
        self._f_cmd = open(self.dir / "commands.jsonl", "a", encoding="utf-8")
        self._tel_count = 0

    def log_telemetry(self, drone_id: int, snapshot: dict, force: bool = False):
        now = time.monotonic()
        with self.lock:
            if not force and (now - self._last_tel_write.get(drone_id, 0.0)) < 0.2:
                return
            self._last_tel_write[drone_id] = now
            rec = {"ts_utc": utc_iso(), "drone_id": drone_id, **snapshot}
            self._f_tel.write(json.dumps(rec) + "\n")
            self._tel_count += 1
            if self._tel_count % 10 == 0:
                self._f_tel.flush()

    def log_message(self, source: str, text: str, drone_id=None, severity=None, raw_type=None):
        with self.lock:
            rec = {
                "ts_utc": utc_iso(),
                "source": source,
                "drone_id": drone_id,
                "severity": severity,
                "raw_type": raw_type,
                "text": text,
            }
            self._f_msg.write(json.dumps(rec) + "\n")
            self._f_msg.flush()

    def log_command(self, action: str, drone_id: int, status: str, detail: str = ""):
        with self.lock:
            rec = {
                "ts_utc": utc_iso(),
                "action": action,
                "drone_id": drone_id,
                "status": status,
                "detail": detail,
            }
            self._f_cmd.write(json.dumps(rec) + "\n")
            self._f_cmd.flush()

    def save_survivors(self, rows: list):
        with self.lock:
            with open(self.dir / "survivors.json", "w", encoding="utf-8") as fh:
                json.dump(rows, fh, indent=2)

    def close(self):
        with self.lock:
            for fh in (self._f_tel, self._f_msg, self._f_cmd):
                try:
                    fh.flush()
                    fh.close()
                except Exception:
                    pass


# ---------------------------------------------------------------------------
# Unified Survivor Registry (never hides duplicates; marks them clearly)
# ---------------------------------------------------------------------------
class SurvivorRegistry:
    """Thread-safe list of survivors reported by NIDAR STATUSTEXT messages."""

    def __init__(self, dup_radius_m: float = DUP_RADIUS_M):
        self.dup_radius_m = dup_radius_m
        self.lock = threading.Lock()
        self.items = []

    def add(self, drone_id: int, lat: float, lon: float, source_msg: str = ""):
        with self.lock:
            sid = len(self.items) + 1
            dup_of = []
            for existing in self.items:
                if geo_dist_m((existing["lat"], existing["lon"]), (lat, lon)) <= self.dup_radius_m:
                    dup_of.append(existing["id"])
                    if sid not in existing["dup_with"]:
                        existing["dup_with"].append(sid)
            rec = {
                "id": sid,
                "label": f"S{sid}",
                "lat": lat,
                "lon": lon,
                "drone_id": drone_id,
                "drone": f"D{drone_id}",
                "ts_utc": utc_iso(),
                "dup_with": dup_of,
                "status": (
                    f"POSSIBLE DUP ({', '.join(f'S{i}' for i in dup_of)})"
                    if dup_of else "FOUND"
                ),
                "source_msg": source_msg,
            }
            self.items.append(rec)
            # Re-label any earlier item that just gained a duplicate link
            for existing in self.items[:-1]:
                if existing["dup_with"]:
                    existing["status"] = (
                        f"POSSIBLE DUP ({', '.join(f'S{i}' for i in existing['dup_with'])})"
                    )
            return dict(rec), [dict(x) for x in self.items]

    def snapshot(self):
        with self.lock:
            return [dict(x) for x in self.items]


# ---------------------------------------------------------------------------
# Drone Telemetry Container (strictly None until actually received)
# ---------------------------------------------------------------------------
class DroneTelemetry:
    """Thread-safe telemetry state for one drone. Nothing is pre-filled or faked."""

    def __init__(self, drone_id: int, expected_sysid: int = None):
        self.drone_id = drone_id
        self.expected_sysid = expected_sysid if expected_sysid is not None else drone_id
        self.lock = threading.Lock()

        # Connectivity
        self.last_heartbeat = None     # monotonic time of last autopilot heartbeat
        self.sysid = None
        self.wrong_sysid_seen = None

        # Avionics (all None until received)
        self.mode = None
        self.mode_num = None
        self.armed = None
        self.lat = None
        self.lon = None
        self.rel_alt_m = None
        self.vx = None
        self.vy = None
        self.vz = None
        self.speed_h = None
        self.climb_rate = None
        self.heading_deg = None
        self.roll_deg = None
        self.pitch_deg = None
        self.battery_pct = None
        self.battery_v = None
        self.battery_a = None
        self.gps_fix = None
        self.gps_fix_num = None
        self.satellites = None
        self.current_wp = None
        self.home_lat = None
        self.home_lon = None
        self.hover_throttle = None     # Fixed crash: explicitly present, None unless sent

        # Flight timing
        self.took_off_at = None        # monotonic timestamp when armed & rel_alt > 1.0

        # NIDAR onboard mission messages (exact strings from onboard_mission.py)
        self.plan_ok = None            # True / False / None
        self.plan_info = None
        self.bays_closed = None        # True / False / None
        self.onboard_state = None
        self.kits_dropped = None
        self.kits_planned = None
        self.survivors_count = 0
        self.camera_alert = False
        self.last_nidar_msg = None

        # Abort / RTL command tracking
        self.abort_status = None       # e.g. "SENDING", "ACCEPTED", "RETRYING", "FAILED"
        self.abort_detail = None

        # Live position trail [(lat, lon), ...]
        self.trail = collections.deque(maxlen=600)

    def link_age(self, now: float = None):
        if self.last_heartbeat is None:
            return None
        if now is None:
            now = time.monotonic()
        return now - self.last_heartbeat

    def is_link_ok(self, now: float = None) -> bool:
        age = self.link_age(now)
        return age is not None and age <= LINK_TIMEOUT_S

    def snapshot(self) -> dict:
        with self.lock:
            now = time.monotonic()
            age = self.link_age(now)
            return {
                "sysid": self.sysid,
                "link_ok": (age is not None and age <= LINK_TIMEOUT_S),
                "link_age_s": round(age, 2) if age is not None else None,
                "mode": self.mode,
                "armed": self.armed,
                "lat": self.lat,
                "lon": self.lon,
                "rel_alt_m": self.rel_alt_m,
                "speed_h": self.speed_h,
                "climb_rate": self.climb_rate,
                "heading_deg": self.heading_deg,
                "battery_pct": self.battery_pct,
                "battery_v": self.battery_v,
                "battery_a": self.battery_a,
                "gps_fix": self.gps_fix,
                "satellites": self.satellites,
                "current_wp": self.current_wp,
                "home_lat": self.home_lat,
                "home_lon": self.home_lon,
                "hover_throttle": self.hover_throttle,
                "took_off_at": self.took_off_at,
                "plan_ok": self.plan_ok,
                "plan_info": self.plan_info,
                "bays_closed": self.bays_closed,
                "onboard_state": self.onboard_state,
                "kits_dropped": self.kits_dropped,
                "kits_planned": self.kits_planned,
                "survivors_count": self.survivors_count,
                "camera_alert": self.camera_alert,
                "last_nidar_msg": self.last_nidar_msg,
                "abort_status": self.abort_status,
                "abort_detail": self.abort_detail,
                "trail": list(self.trail),
            }


# ---------------------------------------------------------------------------
# NIDAR STATUSTEXT Parser (exact messages from nidar_ardupilot/onboard_mission.py)
# ---------------------------------------------------------------------------
_RE_SURVIVOR = re.compile(r"^SURVIVOR\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)$")
_RE_KIT = re.compile(r"^KIT\s+(\d+)\s+of\s+(\d+)\s+dropped$")
_RE_DELIVERING = re.compile(r"^delivering\s+(\d+)\s+kits$")
_RE_PLAN_OK = re.compile(r"^plan ok:\s*(.+)$")


def handle_nidar_statustext(drone: DroneTelemetry, survivors: SurvivorRegistry,
                            logger: SessionLogger, event_cb, raw_text: str, severity=None):
    """Parses STATUSTEXT sent by onboard_mission.py (prefixed with 'NIDAR ')."""
    text = raw_text.strip("\x00 ").strip()
    if not text:
        return
    logger.log_message(f"D{drone.drone_id}_MSG", text, drone_id=drone.drone_id,
                       severity=severity, raw_type="STATUSTEXT")
    if not text.startswith("NIDAR "):
        event_cb(f"D{drone.drone_id}", text)
        return

    body = text[6:].strip()
    event_cb(f"D{drone.drone_id} NIDAR", body)

    with drone.lock:
        drone.last_nidar_msg = body
        m_plan = _RE_PLAN_OK.match(body)
        if m_plan:
            drone.plan_ok = True
            drone.plan_info = m_plan.group(1)
        elif body in (
            "plan is not a NIDAR search plan",
            "no fence on the Pixhawk",
            "fence is switched off",
            "could not read the fence settings",
            "plan could not be read again",
        ) or body.startswith(("FENCE_ALT_MAX is too low", "FENCE_RADIUS is too small")):
            drone.plan_ok = False
            drone.plan_info = body
        elif body == "bays closed":
            drone.bays_closed = True
        elif body in (
            "servo outputs refused, no delivery",
            "servo outputs not ready, no delivery",
        ):
            drone.bays_closed = False
        elif body == "search started":
            drone.onboard_state = "SEARCH"
        elif body == "search done, delivery is switched off":
            drone.onboard_state = "SEARCH DONE (NO DELIV)"
        elif body == "all kits dropped, returning home":
            drone.onboard_state = "RETURNING"
        elif body == "landed":
            drone.onboard_state = "LANDED"
        elif body in ("mode changed, standing down", "flight mode changed, standing down"):
            drone.onboard_state = "STOPPED"
        elif body == "NO CAMERA PICTURES":
            drone.camera_alert = True
        elif body == "no plan was loaded, watching only":
            drone.plan_ok = False
            drone.onboard_state = "WATCHING ONLY"

        m_del = _RE_DELIVERING.match(body)
        if m_del:
            drone.kits_planned = int(m_del.group(1))
            drone.onboard_state = "DELIVER"

        m_kit = _RE_KIT.match(body)
        if m_kit:
            drone.kits_dropped = int(m_kit.group(1))
            drone.kits_planned = int(m_kit.group(2))

    m_srv = _RE_SURVIVOR.match(body)
    if m_srv:
        lat, lon = float(m_srv.group(1)), float(m_srv.group(2))
        rec, all_rows = survivors.add(drone.drone_id, lat, lon, source_msg=body)
        with drone.lock:
            drone.survivors_count += 1
        logger.save_survivors(all_rows)
        if rec["dup_with"]:
            event_cb(
                f"D{drone.drone_id} DUP?",
                f"{rec['label']} at {lat:.6f}, {lon:.6f} ({rec['status']})",
            )


# ---------------------------------------------------------------------------
# UDP H.264 Video Receiver (non-blocking to GUI; cleanly shows NO VIDEO)
# ---------------------------------------------------------------------------
class UdpVideoReader:
    """Listens on a UDP port for H.264 video without stalling or spamming logs."""

    def __init__(self, drone_id: int, port: int):
        self.drone_id = drone_id
        self.port = int(port)
        self.lock = threading.Lock()
        self.frame = None
        self.frame_ts = None
        self.running = False
        self._thread = None

    def start(self):
        if self.port <= 0:
            return
        self.running = True
        self._thread = threading.Thread(target=self._run, daemon=True, name=f"VideoD{self.drone_id}")
        self._thread.start()

    def _wait_for_udp_packets(self) -> bool:
        """Waits silently until UDP traffic arrives on self.port before opening FFmpeg."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("0.0.0.0", self.port))
            sock.setblocking(False)
            while self.running:
                readable, _, _ = select.select([sock], [], [], 0.5)
                if readable:
                    return True
        except OSError:
            time.sleep(1.0)
        finally:
            try:
                sock.close()
            except Exception:
                pass
        return False

    def _run(self):
        while self.running:
            if not self._wait_for_udp_packets():
                break
            url = f"udp://0.0.0.0:{self.port}?overrun_nonfatal=1&fifo_size=50000000"
            cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                cap.release()
                time.sleep(1.0)
                continue
            try:
                empty_reads = 0
                while self.running:
                    ok, img = cap.read()
                    if ok and img is not None:
                        empty_reads = 0
                        with self.lock:
                            self.frame = img
                            self.frame_ts = time.monotonic()
                    else:
                        empty_reads += 1
                        if empty_reads > 10:
                            break
                        time.sleep(0.05)
            finally:
                cap.release()

    def get_frame(self):
        """Returns (frame_bgr, status_text) — None if absent or stale (> 2 s)."""
        if self.port <= 0:
            return None, "NO VIDEO (DISABLED)"
        with self.lock:
            if self.frame is None or self.frame_ts is None:
                return None, f"NO VIDEO (UDP {self.port})"
            if (time.monotonic() - self.frame_ts) > VIDEO_STALE_S:
                return None, f"NO VIDEO (UDP {self.port})"
            return self.frame.copy(), f"LIVE (UDP {self.port})"

    def stop(self):
        self.running = False


# ---------------------------------------------------------------------------
# MAVLink Backend (pymavlink, no ROS required)
# ---------------------------------------------------------------------------
class MavlinkBackend:
    """Connects independently to Drone 1 (sysid 1) and Drone 2 (sysid 2)."""

    def __init__(self, drones: dict, conn_strings: dict, survivors: SurvivorRegistry,
                 logger: SessionLogger, event_cb, on_first_takeoff):
        self.drones = drones
        self.conn_strings = conn_strings
        self.survivors = survivors
        self.logger = logger
        self.event_cb = event_cb
        self.on_first_takeoff = on_first_takeoff
        self.running = False
        self.conns = {}
        self.locks = {1: threading.Lock(), 2: threading.Lock()}
        self.ack_events = {1: threading.Event(), 2: threading.Event()}
        self.ack_results = {1: None, 2: None}
        self._abort_lock = threading.Lock()
        self._abort_active = False

    def start(self):
        self.running = True
        for did in (1, 2):
            t = threading.Thread(target=self._run_drone, args=(did,), daemon=True,
                                 name=f"MavlinkD{did}")
            t.start()

    def _run_drone(self, did: int):
        from pymavlink import mavutil

        M = mavutil.mavlink
        drone = self.drones[did]
        expected_sysid = drone.expected_sysid
        port = self.conn_strings[did]
        self.event_cb(f"D{did}", f"Listening on {port} (expecting sysid {expected_sysid})")
        self.logger.log_message(f"D{did}_LINK", f"Opening {port} expecting sysid {expected_sysid}",
                                drone_id=did)

        try:
            conn = mavutil.mavlink_connection(port, source_system=254,
                                              source_component=M.MAV_COMP_ID_MISSIONPLANNER)
        except Exception as e:
            self.event_cb(f"D{did}_ERR", f"Cannot open {port}: {e}")
            self.logger.log_message(f"D{did}_ERR", f"Cannot open {port}: {e}", drone_id=did)
            return

        self.conns[did] = conn
        asked_streams = False
        was_link_ok = False
        last_hb_out = 0.0

        while self.running:
            now = time.monotonic()
            # Keep GCS heartbeat alive gently for MAVProxy/autopilot routing
            if now - last_hb_out >= 1.0:
                last_hb_out = now
                try:
                    with self.locks[did]:
                        conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                except Exception:
                    pass

            # Detect link-loss transition (> 2 s without autopilot heartbeat)
            link_ok = drone.is_link_ok(now)
            if was_link_ok and not link_ok:
                was_link_ok = False
                self.event_cb(f"D{did}_ALERT", "NO LINK (heartbeat timeout > 2 s)")
                self.logger.log_message(f"D{did}_LINK", "NO LINK (> 2 s without heartbeat)",
                                        drone_id=did)

            try:
                msg = conn.recv_match(blocking=True, timeout=0.1)
            except Exception as e:
                self.event_cb(f"D{did}_ERR", f"MAVLink read error: {e}")
                time.sleep(0.2)
                continue

            if msg is None:
                continue

            msg_type = msg.get_type()
            if msg_type == "BAD_DATA":
                continue

            src_sys = msg.get_srcSystem()
            src_comp = msg.get_srcComponent()

            if src_sys != expected_sysid:
                with drone.lock:
                    if drone.wrong_sysid_seen != src_sys:
                        drone.wrong_sysid_seen = src_sys
                        self.event_cb(
                            f"D{did}_ERR",
                            f"Ignoring unexpected sysid {src_sys} on {port} (expected {expected_sysid})",
                        )
                        self.logger.log_message(
                            f"D{did}_ERR",
                            f"Unexpected sysid {src_sys} (expected {expected_sysid})",
                            drone_id=did,
                        )
                continue

            # Accept STATUSTEXT from both autopilot (comp 1) and Jetson onboard computer (comp 191)
            if msg_type == "STATUSTEXT":
                if src_comp in (1, MAV_COMP_ONBOARD_COMPUTER):
                    raw_text = msg.text if isinstance(msg.text, str) else msg.text.decode("utf-8", "replace")
                    handle_nidar_statustext(
                        drone, self.survivors, self.logger, self.event_cb,
                        raw_text, severity=getattr(msg, "severity", None),
                    )
                continue

            # All flight telemetry & ACKs strictly from autopilot (component 1)
            if src_comp != 1:
                continue

            now = time.monotonic()
            changed = False
            if msg_type == "HEARTBEAT":
                if msg.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                    continue
                was_ok = drone.is_link_ok(now)
                with drone.lock:
                    drone.last_heartbeat = now
                    drone.sysid = src_sys
                    drone.mode_num = int(msg.custom_mode)
                    drone.mode = ARDUPILOT_MODES.get(drone.mode_num, f"MODE_{drone.mode_num}")
                    drone.armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                    conn.target_system = src_sys
                    conn.target_component = 1
                if not was_ok:
                    was_link_ok = True
                    self.event_cb(f"D{did}", f"LINK OK (sysid {src_sys})")
                    self.logger.log_message(f"D{did}_LINK", f"LINK OK (sysid {src_sys})", drone_id=did)
                if not asked_streams:
                    asked_streams = True
                    self._request_streams(conn, did, src_sys, M)
                changed = True

            elif msg_type == "GLOBAL_POSITION_INT":
                lat = msg.lat / 1e7
                lon = msg.lon / 1e7
                rel_alt = msg.relative_alt / 1000.0
                vx, vy, vz = msg.vx / 100.0, msg.vy / 100.0, msg.vz / 100.0
                spd_h = math.hypot(vx, vy)
                took_off_now = False
                with drone.lock:
                    drone.lat = lat
                    drone.lon = lon
                    drone.rel_alt_m = rel_alt
                    drone.vx, drone.vy, drone.vz = vx, vy, vz
                    drone.speed_h = spd_h
                    drone.climb_rate = -vz
                    if not drone.trail or geo_dist_m(drone.trail[-1], (lat, lon)) >= 0.5:
                        drone.trail.append((lat, lon))
                    if drone.armed and rel_alt > 1.0 and drone.took_off_at is None:
                        drone.took_off_at = now
                        took_off_now = True
                if took_off_now:
                    self.on_first_takeoff(now, did)
                changed = True

            elif msg_type == "VFR_HUD":
                with drone.lock:
                    drone.speed_h = float(msg.groundspeed)
                    drone.climb_rate = float(msg.climb)
                    drone.heading_deg = float(msg.heading)
                changed = True

            elif msg_type == "ATTITUDE":
                with drone.lock:
                    drone.roll_deg = math.degrees(msg.roll)
                    drone.pitch_deg = math.degrees(msg.pitch)
                    drone.heading_deg = (math.degrees(msg.yaw) + 360.0) % 360.0
                changed = True

            elif msg_type == "SYS_STATUS":
                with drone.lock:
                    if msg.battery_remaining >= 0:
                        drone.battery_pct = int(msg.battery_remaining)
                    if msg.voltage_battery != 65535:
                        drone.battery_v = msg.voltage_battery / 1000.0
                    if msg.current_battery != -1:
                        drone.battery_a = msg.current_battery / 100.0
                changed = True

            elif msg_type == "BATTERY_STATUS":
                with drone.lock:
                    if msg.battery_remaining >= 0:
                        drone.battery_pct = int(msg.battery_remaining)
                    if msg.current_battery != -1:
                        drone.battery_a = msg.current_battery / 100.0
                changed = True

            elif msg_type == "GPS_RAW_INT":
                fix_num = int(msg.fix_type)
                sats = int(msg.satellites_visible)
                with drone.lock:
                    drone.gps_fix_num = fix_num
                    drone.gps_fix = GPS_FIX_TYPES.get(fix_num, f"FIX_{fix_num}")
                    if sats != 255:
                        drone.satellites = sats
                changed = True

            elif msg_type == "MISSION_CURRENT":
                with drone.lock:
                    drone.current_wp = int(msg.seq)
                changed = True

            elif msg_type == "HOME_POSITION":
                with drone.lock:
                    drone.home_lat = msg.latitude / 1e7
                    drone.home_lon = msg.longitude / 1e7
                changed = True

            elif msg_type == "COMMAND_ACK":
                cmd_id = int(msg.command)
                result = int(msg.result)
                rname = MAV_RESULT_NAMES.get(result, f"CODE_{result}")
                self.logger.log_message(
                    f"D{did}_ACK", f"cmd={cmd_id} result={rname}",
                    drone_id=did, raw_type="COMMAND_ACK",
                )
                if cmd_id == MAV_CMD_RTL:
                    self.ack_results[did] = result
                    self.ack_events[did].set()

            if changed:
                self.logger.log_telemetry(did, drone.snapshot())

        try:
            conn.close()
        except Exception:
            pass

    def _request_streams(self, conn, did: int, sysid: int, M):
        # ATTITUDE(30), GLOBAL_POSITION_INT(33), GPS_RAW_INT(24), SYS_STATUS(1),
        # MISSION_CURRENT(42), VFR_HUD(74), HOME_POSITION(242)
        intervals = ((30, 5), (33, 5), (24, 2), (1, 1), (42, 2), (74, 2), (242, 0.5))
        for msg_id, hz in intervals:
            try:
                with self.locks[did]:
                    conn.mav.command_long_send(
                        sysid, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                        msg_id, 1e6 / hz, 0, 0, 0, 0, 0,
                    )
            except Exception:
                pass

    def trigger_abort_rtl(self):
        """Sends MAV_CMD_NAV_RETURN_TO_LAUNCH to both drones with retry until accepted."""
        with self._abort_lock:
            if self._abort_active:
                return
            self._abort_active = True
        self.event_cb("ABORT", "ABORT ALL / RETURN HOME confirmed — sending RTL to both drones")
        self.logger.log_command("ABORT_RTL", 0, "CONFIRMED", "Operator confirmed ABORT ALL")
        for did in (1, 2):
            t = threading.Thread(target=self._abort_drone_worker, args=(did,), daemon=True,
                                 name=f"AbortD{did}")
            t.start()

    def _abort_drone_worker(self, did: int):
        from pymavlink import mavutil

        M = mavutil.mavlink
        drone = self.drones[did]
        accepted = False
        try:
            for attempt in range(1, ABORT_MAX_RETRIES + 1):
                if not self.running:
                    break
                conn = self.conns.get(did)
                if conn is None:
                    with drone.lock:
                        drone.abort_status = "NO LINK"
                        drone.abort_detail = f"no connection ({attempt}/{ABORT_MAX_RETRIES})"
                    self.logger.log_command("ABORT_RTL", did, "NO_CONN",
                                            f"attempt {attempt}/{ABORT_MAX_RETRIES}")
                    time.sleep(ABORT_RETRY_INTERVAL_S)
                    continue

                self.ack_events[did].clear()
                self.ack_results[did] = None
                with drone.lock:
                    drone.abort_status = "SENDING" if attempt == 1 else f"RETRY {attempt}/{ABORT_MAX_RETRIES}"
                    drone.abort_detail = f"attempt {attempt}/{ABORT_MAX_RETRIES}"
                try:
                    with self.locks[did]:
                        conn.mav.command_long_send(
                            drone.expected_sysid, 1,
                            M.MAV_CMD_NAV_RETURN_TO_LAUNCH, attempt - 1,
                            0, 0, 0, 0, 0, 0, 0,
                        )
                    self.logger.log_command("ABORT_RTL", did, "SENT",
                                            f"attempt {attempt}/{ABORT_MAX_RETRIES}")
                except Exception as e:
                    self.logger.log_command("ABORT_RTL", did, "SEND_ERR", str(e))
                    time.sleep(ABORT_RETRY_INTERVAL_S)
                    continue

                got_ack = self.ack_events[did].wait(timeout=ABORT_RETRY_INTERVAL_S)
                res = self.ack_results[did]
                with drone.lock:
                    in_rtl = (drone.mode == "RTL")

                if (got_ack and res == M.MAV_RESULT_ACCEPTED) or in_rtl:
                    detail = "ACK ACCEPTED" if (got_ack and res == M.MAV_RESULT_ACCEPTED) else "MODE RTL"
                    with drone.lock:
                        drone.abort_status = "ACCEPTED"
                        drone.abort_detail = detail
                    self.event_cb(f"D{did} ABORT", f"RTL ACCEPTED ({detail})")
                    self.logger.log_command("ABORT_RTL", did, "ACCEPTED", detail)
                    accepted = True
                    break

                reason = MAV_RESULT_NAMES.get(res, "NO ACK") if got_ack else "NO ACK"
                with drone.lock:
                    drone.abort_status = f"RETRY {attempt}/{ABORT_MAX_RETRIES}"
                    drone.abort_detail = reason
                self.event_cb(f"D{did} ABORT", f"RTL not accepted ({reason}), retrying...")
                self.logger.log_command("ABORT_RTL", did, "NOT_ACCEPTED",
                                        f"attempt {attempt}/{ABORT_MAX_RETRIES}: {reason}")

            if not accepted:
                with drone.lock:
                    if drone.mode == "RTL":
                        drone.abort_status = "ACCEPTED"
                        drone.abort_detail = "MODE RTL"
                    else:
                        drone.abort_status = "FAILED"
                        drone.abort_detail = f"no ACK after {ABORT_MAX_RETRIES} tries"
                if drone.abort_status == "FAILED":
                    self.event_cb(f"D{did}_ERR", f"ABORT FAILED: RTL not accepted after {ABORT_MAX_RETRIES} attempts")
                    self.logger.log_command("ABORT_RTL", did, "FAILED",
                                            f"no ACK after {ABORT_MAX_RETRIES} attempts")
        finally:
            if did == 2:
                with self._abort_lock:
                    self._abort_active = False

    def stop(self):
        self.running = False
        for conn in self.conns.values():
            try:
                conn.close()
            except Exception:
                pass


# ---------------------------------------------------------------------------
# Optional Legacy ROS2 Backend (Gazebo / PX4 only; lazy-imported on --source ros)
# ---------------------------------------------------------------------------
class RosBackend:
    """Preserves ROS2/Gazebo telemetry source for --source ros."""

    def __init__(self, drones: dict, survivors: SurvivorRegistry,
                 logger: SessionLogger, event_cb, on_first_takeoff):
        self.drones = drones
        self.survivors = survivors
        self.logger = logger
        self.event_cb = event_cb
        self.on_first_takeoff = on_first_takeoff
        self.running = False
        self.frames = {1: (None, None), 2: (None, None)}
        self.frame_lock = threading.Lock()
        self.ros_node = None

    def start(self):
        self.running = True
        threading.Thread(target=self._run, daemon=True, name="RosSpinThread").start()

    def _run(self):
        try:
            import rclpy
            from rclpy.node import Node as RosNode
            from std_msgs.msg import String as RosString
            from sensor_msgs.msg import Image as RosImage
            from rclpy.qos import qos_profile_sensor_data as QOS_SENSOR
        except ImportError as e:
            self.event_cb("ROS_ERR", f"ROS2 not available: {e}")
            self.logger.log_message("ROS_ERR", f"ROS2 import failed: {e}")
            return

        if not rclpy.ok():
            rclpy.init(args=None)
        node = RosNode("nidar_control_centre")
        self.ros_node = node
        self.event_cb("ROS2", "ROS2 backend initialized")

        for did, ns, model in ((1, "drone1", "rescue_0"), (2, "drone2", "rescue_1")):
            node.create_subscription(
                RosString, f"/swarm/{ns}/state",
                lambda m, d=did: self._on_swarm_json(d, m), 10,
            )
            node.create_subscription(
                RosImage, f"/{model}/camera/image_raw",
                lambda m, d=did: self._on_ros_image(d, m), QOS_SENSOR,
            )

        try:
            while self.running and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.destroy_node()

    def _on_swarm_json(self, did: int, msg):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        drone = self.drones[did]
        now = time.monotonic()
        fr = LocalFrame(ROS_ORIGIN_LAT, ROS_ORIGIN_LON)
        pos = data.get("position", {})
        spd = data.get("speed", {})
        hw = data.get("hardware", {})
        bat = hw.get("battery", {})
        msn = data.get("mission", {})
        took_off_now = False
        with drone.lock:
            drone.last_heartbeat = now
            drone.sysid = did
            if pos.get("north_m") is not None and pos.get("east_m") is not None:
                lat, lon = fr.ll(float(pos["north_m"]), float(pos["east_m"]))
                drone.lat, drone.lon = lat, lon
                drone.rel_alt_m = float(pos.get("altitude_m", -pos.get("down_m", 0.0)))
                if not drone.trail or geo_dist_m(drone.trail[-1], (lat, lon)) >= 0.5:
                    drone.trail.append((lat, lon))
            if spd.get("horizontal_mps") is not None:
                drone.speed_h = float(spd["horizontal_mps"])
            if spd.get("vertical_mps") is not None:
                drone.climb_rate = float(spd["vertical_mps"])
            if data.get("armed") is not None:
                drone.armed = (data["armed"] == 2)
            if data.get("nav_state") is not None:
                drone.mode = "OFFBOARD" if data["nav_state"] == 14 else f"MODE_{data['nav_state']}"
            if bat.get("soc_pct") is not None:
                drone.battery_pct = int(round(float(bat["soc_pct"])))
            if bat.get("voltage_v") is not None:
                drone.battery_v = float(bat["voltage_v"])
            if bat.get("current_a") is not None:
                drone.battery_a = float(bat["current_a"])
            if msn.get("route_index") is not None:
                drone.current_wp = int(msn["route_index"])
            if msn.get("deliveries") is not None:
                drone.kits_dropped = int(msn["deliveries"])
            if msn.get("phase"):
                drone.onboard_state = str(msn["phase"])
            if drone.armed and (drone.rel_alt_m or 0.0) > 1.0 and drone.took_off_at is None:
                drone.took_off_at = now
                took_off_now = True
        if took_off_now:
            self.on_first_takeoff(now, did)
        self.logger.log_telemetry(did, drone.snapshot())

    def _on_ros_image(self, did: int, msg):
        try:
            h, w = msg.height, msg.width
            enc = getattr(msg, "encoding", "bgr8")
            if enc not in ("bgr8", "rgb8"):
                return
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, 3))
            if enc == "rgb8":
                arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            with self.frame_lock:
                self.frames[did] = (arr.copy(), time.monotonic())
        except Exception:
            pass

    def get_frame(self, did: int):
        with self.frame_lock:
            img, ts = self.frames[did]
            if img is None or ts is None or (time.monotonic() - ts) > VIDEO_STALE_S:
                return None, "NO VIDEO (ROS)"
            return img.copy(), "LIVE (ROS)"

    def trigger_abort_rtl(self):
        self.event_cb("ABORT", "ABORT ALL is only wired to MAVLink RTL in --source mavlink mode")
        self.logger.log_command("ABORT_RTL", 0, "UNSUPPORTED_IN_ROS", "Use --source mavlink")

    def stop(self):
        self.running = False


# ---------------------------------------------------------------------------
# Widgets: Video Display & Large Tactical Plan Map
# ---------------------------------------------------------------------------
class VideoDisplayWidget(QWidget):
    """Renders live UDP H.264 video or a crisp dark NO VIDEO placeholder."""

    def __init__(self, drone_id: int, parent=None):
        super().__init__(parent)
        self.drone_id = drone_id
        self.frame_qimg = None
        self.status_text = "NO VIDEO"
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.setMinimumSize(220, 140)

    def set_frame(self, bgr, status_text: str):
        self.status_text = status_text
        if bgr is not None:
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            h, w = rgb.shape[:2]
            self.frame_qimg = QImage(rgb.data, w, h, w * 3, QImage.Format_RGB888).copy()
        else:
            self.frame_qimg = None
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(8, 12, 20))
        if self.frame_qimg is not None and not self.frame_qimg.isNull():
            scaled = self.frame_qimg.scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            x = (self.width() - scaled.width()) // 2
            y = (self.height() - scaled.height()) // 2
            p.drawImage(x, y, scaled)
        else:
            p.setPen(QColor("#94a3b8"))
            font = QFont("DejaVu Sans", 14, QFont.Bold)
            p.setFont(font)
            p.drawText(self.rect(), Qt.AlignCenter, "NO VIDEO")
            p.setPen(QColor("#475569"))
            p.setFont(QFont("DejaVu Sans Mono", 8))
            sub_rect = self.rect().adjusted(0, 36, 0, 0)
            p.drawText(sub_rect, Qt.AlignCenter, f"DRONE {self.drone_id}  |  {self.status_text}")


class TacticalMapWidget(QWidget):
    """Large north-up map showing boundary, both areas, search routes,
    home, live drones (greyed if NO LINK), trails, and numbered survivors."""

    def __init__(self, drones: dict, plans: dict, survivors: SurvivorRegistry, parent=None):
        super().__init__(parent)
        self.drones = drones
        self.plans = plans
        self.survivors = survivors
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumSize(420, 360)

    def _collect_bounds(self):
        pts = []
        for plan in self.plans.values():
            if plan is None:
                continue
            pts.extend(plan.boundary)
            pts.extend(plan.waypoints)
            if plan.home:
                pts.append(plan.home)
        for d in self.drones.values():
            snap = d.snapshot()
            if snap["lat"] is not None and snap["lon"] is not None:
                pts.append((snap["lat"], snap["lon"]))
            if snap["home_lat"] is not None and snap["home_lon"] is not None:
                pts.append((snap["home_lat"], snap["home_lon"]))
        for s in self.survivors.snapshot():
            pts.append((s["lat"], s["lon"]))
        return pts

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QColor(9, 13, 22))

        # Subtle grid background
        p.setPen(QPen(QColor(22, 32, 48), 1))
        for gx in range(0, w, 48):
            p.drawLine(gx, 0, gx, h)
        for gy in range(0, h, 48):
            p.drawLine(0, gy, w, gy)

        pts = self._collect_bounds()
        if not pts:
            p.setPen(QColor("#64748b"))
            p.setFont(QFont("DejaVu Sans", 12, QFont.Bold))
            p.drawText(self.rect(), Qt.AlignCenter, "NO PLAN OR GPS POSITION RECEIVED")
            return

        ref_lat = sum(pt[0] for pt in pts) / len(pts)
        ref_lon = sum(pt[1] for pt in pts) / len(pts)
        fr = LocalFrame(ref_lat, ref_lon)
        ne_pts = [fr.ne(lat, lon) for lat, lon in pts]

        min_n = min(x[0] for x in ne_pts)
        max_n = max(x[0] for x in ne_pts)
        min_e = min(x[1] for x in ne_pts)
        max_e = max(x[1] for x in ne_pts)

        span_n = max(max_n - min_n, 40.0)
        span_e = max(max_e - min_e, 40.0)
        pad = 42.0
        scale = min((w - 2 * pad) / span_e, (h - 2 * pad) / span_n)
        cx_ne = (min_e + max_e) / 2.0
        cy_ne = (min_n + max_n) / 2.0

        def to_px(lat, lon):
            n, e = fr.ne(lat, lon)
            sx = w / 2.0 + (e - cx_ne) * scale
            sy = h / 2.0 - (n - cy_ne) * scale
            return QPointF(sx, sy)

        # 1. Draw both drone search areas (shaded convex hulls from plans)
        area_colors = {
            1: (QColor(14, 165, 233, 36), QColor(56, 189, 248, 120)),
            2: (QColor(16, 185, 129, 36), QColor(52, 211, 153, 120)),
        }
        for did in (1, 2):
            plan = self.plans.get(did)
            if plan and len(plan.area_poly) >= 3:
                fill_c, edge_c = area_colors[did]
                poly = QPolygonF([to_px(lat, lon) for lat, lon in plan.area_poly])
                p.setBrush(QBrush(fill_c))
                p.setPen(QPen(edge_c, 1, Qt.DashLine))
                p.drawPolygon(poly)

        # 2. Draw outer boundary polygon
        boundary_drawn = False
        for did in (1, 2):
            plan = self.plans.get(did)
            if plan and len(plan.boundary) >= 3 and not boundary_drawn:
                boundary_drawn = True
                poly = QPolygonF([to_px(lat, lon) for lat, lon in plan.boundary])
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor("#f59e0b"), 2))
                p.drawPolygon(poly)

        # 3. Draw planned search routes
        route_colors = {1: QColor(56, 189, 248, 190), 2: QColor(52, 211, 153, 190)}
        for did in (1, 2):
            plan = self.plans.get(did)
            if plan and len(plan.waypoints) >= 2:
                p.setPen(QPen(route_colors[did], 1.5))
                for a, b in zip(plan.waypoints, plan.waypoints[1:]):
                    p.drawLine(to_px(a[0], a[1]), to_px(b[0], b[1]))

        # 4. Draw home marker(s)
        homes = []
        for did in (1, 2):
            snap = self.drones[did].snapshot()
            plan = self.plans.get(did)
            if snap["home_lat"] is not None and snap["home_lon"] is not None:
                homes.append((did, snap["home_lat"], snap["home_lon"]))
            elif plan and plan.home:
                homes.append((did, plan.home[0], plan.home[1]))
        for did, hlat, hlon in homes:
            hp = to_px(hlat, hlon)
            p.setBrush(QBrush(QColor("#22c55e")))
            p.setPen(QPen(QColor("#052e16"), 1))
            p.drawRect(int(hp.x() - 5), int(hp.y() - 5), 10, 10)
            p.setPen(QColor("#86efac"))
            p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Bold))
            if did == 1:
                p.drawText(int(hp.x() - 22), int(hp.y() + 4), f"H{did}")
            else:
                p.drawText(int(hp.x() + 7), int(hp.y() + 4), f"H{did}")

        # 5. Draw numbered survivors (duplicates highlighted red/amber, never hidden)
        for s in self.survivors.snapshot():
            sp = to_px(s["lat"], s["lon"])
            is_dup = bool(s["dup_with"])
            col = QColor("#ef4444") if is_dup else QColor("#f59e0b")
            p.setBrush(QBrush(col))
            p.setPen(QPen(QColor("#0f172a"), 1))
            p.drawEllipse(sp, 5.5, 5.5)
            if is_dup:
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor("#ef4444"), 1.5, Qt.DashLine))
                p.drawEllipse(sp, 9.0, 9.0)
            p.setPen(col)
            p.setFont(QFont("DejaVu Sans Mono", 8, QFont.Bold))
            lbl = s["label"] + ("?" if is_dup else "")
            p.drawText(int(sp.x() + 8), int(sp.y() - 4), lbl)

        # 6. Draw drone trails & live icons
        drone_colors = {1: QColor("#38bdf8"), 2: QColor("#34d399")}
        for did in (1, 2):
            snap = self.drones[did].snapshot()
            ok = snap["link_ok"]
            col = drone_colors[did] if ok else QColor("#64748b")
            trail = snap["trail"]
            if len(trail) >= 2:
                p.setPen(QPen(col, 2))
                for a, b in zip(trail, trail[1:]):
                    p.drawLine(to_px(a[0], a[1]), to_px(b[0], b[1]))
            if snap["lat"] is not None and snap["lon"] is not None:
                dp = to_px(snap["lat"], snap["lon"])
                hdg = snap["heading_deg"]
                if hdg is not None:
                    rad = math.radians(hdg)
                    ax = dp.x() + 18 * math.sin(rad)
                    ay = dp.y() - 18 * math.cos(rad)
                    p.setPen(QPen(col, 2.5))
                    p.drawLine(dp, QPointF(ax, ay))
                p.setBrush(QBrush(col if snap["armed"] else QColor("#1e293b")))
                p.setPen(QPen(col, 2))
                p.drawEllipse(dp, 7.0, 7.0)
                p.setFont(QFont("DejaVu Sans Mono", 9, QFont.Bold))
                p.setPen(col)
                tag = f"D{did}" if ok else f"D{did} (NO LINK)"
                p.drawText(int(dp.x() + 10), int(dp.y() + 4), tag)

        # 7. Scale bar (bottom left) & North arrow (top right) & Legend (top left)
        target_px = 90.0
        raw_m = target_px / max(scale, 1e-6)
        nice_m = 10
        for cand in (10, 20, 25, 50, 100, 200, 500, 1000):
            if cand >= raw_m * 0.6:
                nice_m = cand
                break
        bar_px = nice_m * scale
        bx, by = 18, h - 18
        p.setPen(QPen(QColor("#e2e8f0"), 2))
        p.drawLine(bx, by, int(bx + bar_px), by)
        p.drawLine(bx, by - 4, bx, by + 4)
        p.drawLine(int(bx + bar_px), by - 4, int(bx + bar_px), by + 4)
        p.setFont(QFont("DejaVu Sans Mono", 8))
        p.drawText(bx, by - 7, f"{nice_m} m")

        # North arrow
        nx, ny = w - 26, 44
        p.setPen(QPen(QColor("#38bdf8"), 2))
        p.drawLine(nx, ny, nx, ny - 22)
        p.drawLine(nx, ny - 22, nx - 5, ny - 14)
        p.drawLine(nx, ny - 22, nx + 5, ny - 14)
        p.setFont(QFont("DejaVu Sans Mono", 9, QFont.Bold))
        p.drawText(nx - 4, ny - 26, "N")

        # Legend
        p.setFont(QFont("DejaVu Sans Mono", 8))
        p.setPen(QColor("#f59e0b"))
        p.drawText(14, 18, "■ Boundary")
        p.setPen(QColor("#38bdf8"))
        p.drawText(98, 18, "━ D1 Area/Route")
        p.setPen(QColor("#34d399"))
        p.drawText(214, 18, "━ D2 Area/Route")
        p.setPen(QColor("#f59e0b"))
        p.drawText(330, 18, "● Survivor")
        p.setPen(QColor("#ef4444"))
        p.drawText(412, 18, "◌ Dup?")


# ---------------------------------------------------------------------------
# Compact Telemetry Panel for One Drone
# ---------------------------------------------------------------------------
class TimerBarWidget(QWidget):
    """30-minute mission progress bar with visible 15m bonus and 30m limit ticks."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(10)
        self.elapsed_s = 0.0
        self.color = QColor("#10b981")

    def set_progress(self, elapsed_s: float, color_hex: str):
        self.elapsed_s = max(0.0, elapsed_s)
        self.color = QColor(color_hex)
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor("#1e293b"))
        frac = min(1.0, self.elapsed_s / (30.0 * 60.0))
        if frac > 0:
            p.fillRect(0, 0, int(w * frac), h, self.color)
        # 15-minute bonus tick mark at 50%
        mid = w // 2
        p.setPen(QPen(QColor("#f59e0b"), 2))
        p.drawLine(mid, 0, mid, h)
        # 30-minute limit border mark
        p.setPen(QPen(QColor("#ef4444"), 2))
        p.drawLine(w - 1, 0, w - 1, h)
        p.setPen(QPen(QColor("#334155"), 1))
        p.drawRect(0, 0, w - 1, h - 1)


class DroneTelemetryPanel(QFrame):
    """Shows all required telemetry for one drone; never invents missing values."""

    def __init__(self, drone_id: int, accent_hex: str, parent=None):
        super().__init__(parent)
        self.drone_id = drone_id
        self.accent_hex = accent_hex
        self.setStyleSheet("""
            QFrame#DronePanel {
                background-color: #111827;
                border: 1px solid #1f2937;
                border-radius: 6px;
            }
        """)
        self.setObjectName("DronePanel")

        vbox = QVBoxLayout(self)
        vbox.setContentsMargins(10, 8, 10, 8)
        vbox.setSpacing(4)

        # Header row: Drone title + LINK badge
        hdr = QHBoxLayout()
        self.lbl_title = QLabel(f"DRONE {drone_id}")
        self.lbl_title.setStyleSheet(f"color: {accent_hex}; font-weight: bold; font-size: 13px;")
        hdr.addWidget(self.lbl_title)
        hdr.addStretch(1)
        self.lbl_link = QLabel("NO LINK")
        self.lbl_link.setStyleSheet(
            "background-color: #7f1d1d; color: #fecaca; font-weight: bold; "
            "font-size: 11px; padding: 2px 8px; border-radius: 4px;"
        )
        hdr.addWidget(self.lbl_link)
        vbox.addLayout(hdr)

        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(2)

        self.fields = {}
        rows = [
            ("mode", "Mode:"),
            ("armed", "Armed:"),
            ("pos", "Position:"),
            ("height", "Height:"),
            ("speed", "Speed:"),
            ("battery", "Battery:"),
            ("gps_fix", "GPS / RTK:"),
            ("sats", "Satellites:"),
            ("wp", "Waypoint:"),
            ("plan_ok", "Plan OK:"),
            ("bays", "Bays Closed:"),
            ("nidar", "Mission:"),
            ("kits", "Kits Dropped:"),
            ("hover", "Hover Thr:"),
        ]
        for r, (key, label_text) in enumerate(rows):
            k_lbl = QLabel(label_text)
            k_lbl.setStyleSheet("color: #64748b; font-size: 10px; font-weight: bold;")
            v_lbl = QLabel("--")
            v_lbl.setStyleSheet("color: #94a3b8; font-size: 11px; font-family: 'DejaVu Sans Mono', monospace;")
            grid.addWidget(k_lbl, r, 0)
            grid.addWidget(v_lbl, r, 1)
            self.fields[key] = v_lbl
        grid.setColumnStretch(1, 1)
        vbox.addLayout(grid)
        vbox.addStretch(1)

    def _set_val(self, key: str, text: str, color: str):
        lbl = self.fields[key]
        lbl.setText(text)
        lbl.setStyleSheet(
            f"color: {color}; font-size: 11px; font-family: 'DejaVu Sans Mono', monospace; font-weight: bold;"
        )

    def update_from_snapshot(self, snap: dict, plan: SearchPlan = None):
        link_ok = snap["link_ok"]
        never_seen = snap["link_age_s"] is None

        if link_ok:
            self.lbl_link.setText(f"LINK OK (ID {snap['sysid']})")
            self.lbl_link.setStyleSheet(
                "background-color: #064e3b; color: #6ee7b7; font-weight: bold; "
                "font-size: 11px; padding: 2px 8px; border-radius: 4px;"
            )
            val_col = "#e2e8f0"
            hi_col = self.accent_hex
        elif never_seen:
            self.lbl_link.setText("NO LINK")
            self.lbl_link.setStyleSheet(
                "background-color: #7f1d1d; color: #fecaca; font-weight: bold; "
                "font-size: 11px; padding: 2px 8px; border-radius: 4px;"
            )
            val_col = "#64748b"
            hi_col = "#64748b"
        else:
            self.lbl_link.setText(f"NO LINK ({snap['link_age_s']:.0f}s)")
            self.lbl_link.setStyleSheet(
                "background-color: #b91c1c; color: #ffffff; font-weight: bold; "
                "font-size: 11px; padding: 2px 8px; border-radius: 4px;"
            )
            val_col = "#64748b"
            hi_col = "#64748b"

        self._set_val("mode", snap["mode"] if snap["mode"] is not None else "--", hi_col)

        if snap["armed"] is None:
            self._set_val("armed", "--", val_col)
        elif snap["armed"]:
            self._set_val("armed", "ARMED", "#f59e0b" if link_ok else "#64748b")
        else:
            self._set_val("armed", "DISARMED", "#10b981" if link_ok else "#64748b")

        if snap["lat"] is not None and snap["lon"] is not None:
            self._set_val("pos", f"{snap['lat']:.6f}, {snap['lon']:.6f}", val_col)
        else:
            self._set_val("pos", "--", val_col)

        self._set_val("height", fmt_num(snap["rel_alt_m"], ".1f", " m"), val_col)

        if snap["speed_h"] is not None:
            climb = fmt_num(snap["climb_rate"], "+.1f", " m/s") if snap["climb_rate"] is not None else "--"
            self._set_val("speed", f"{snap['speed_h']:.1f} m/s ({climb})", val_col)
        else:
            self._set_val("speed", "--", val_col)

        bat_parts = []
        if snap["battery_pct"] is not None:
            bat_parts.append(f"{snap['battery_pct']}%")
        if snap["battery_v"] is not None:
            bat_parts.append(f"{snap['battery_v']:.1f}V")
        if snap["battery_a"] is not None:
            bat_parts.append(f"{snap['battery_a']:.1f}A")
        bat_col = val_col
        if link_ok and snap["battery_pct"] is not None:
            if snap["battery_pct"] < 25:
                bat_col = "#ef4444"
            elif snap["battery_pct"] < 45:
                bat_col = "#f59e0b"
            else:
                bat_col = "#10b981"
        self._set_val("battery", " | ".join(bat_parts) if bat_parts else "--", bat_col)

        self._set_val("gps_fix", snap["gps_fix"] if snap["gps_fix"] is not None else "--", val_col)
        self._set_val("sats", str(snap["satellites"]) if snap["satellites"] is not None else "--", val_col)

        if snap["current_wp"] is not None:
            tot = plan.total_items if plan else None
            wp_txt = f"{snap['current_wp']} / {tot}" if tot else str(snap["current_wp"])
            self._set_val("wp", wp_txt, val_col)
        else:
            self._set_val("wp", "--", val_col)

        if snap["plan_ok"] is True:
            self._set_val("plan_ok", "OK", "#10b981" if link_ok else "#64748b")
        elif snap["plan_ok"] is False:
            self._set_val("plan_ok", "FAIL", "#ef4444" if link_ok else "#64748b")
        else:
            self._set_val("plan_ok", "--", val_col)

        if snap["bays_closed"] is True:
            self._set_val("bays", "YES", "#10b981" if link_ok else "#64748b")
        elif snap["bays_closed"] is False:
            self._set_val("bays", "REFUSED", "#ef4444" if link_ok else "#64748b")
        else:
            self._set_val("bays", "--", val_col)

        mission_txt = snap["onboard_state"] if snap["onboard_state"] is not None else "--"
        if snap["camera_alert"] and link_ok:
            mission_txt = f"{mission_txt} [NO CAM]"
            self._set_val("nidar", mission_txt, "#ef4444")
        else:
            self._set_val("nidar", mission_txt, val_col)

        if snap["kits_dropped"] is not None:
            kp = f" / {snap['kits_planned']}" if snap["kits_planned"] is not None else ""
            self._set_val("kits", f"{snap['kits_dropped']}{kp}", hi_col)
        else:
            self._set_val("kits", "--", val_col)

        # Safe display for hover_throttle (fixes original crash on line 1915)
        if snap["hover_throttle"] is not None:
            self._set_val("hover", f"{snap['hover_throttle'] * 100:.0f}%", val_col)
        else:
            self._set_val("hover", "--", val_col)


# ---------------------------------------------------------------------------
# Main Control Centre Window
# ---------------------------------------------------------------------------
class ControlCentreWindow(QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.setWindowTitle("NIDAR RescueSwarm // Control Centre")
        self.resize(1440, 880)
        self.setMinimumSize(1024, 680)

        self.drones = {
            1: DroneTelemetry(1, expected_sysid=1),
            2: DroneTelemetry(2, expected_sysid=2),
        }
        self.survivors = SurvivorRegistry(DUP_RADIUS_M)
        self.plans = {1: None, 2: None}
        self.first_takeoff_monotonic = None
        self._event_queue = collections.deque(maxlen=500)
        self._event_lock = threading.Lock()

        self.logger = SessionLogger(
            args.log_dir,
            {
                "source": args.source,
                "drone1": args.drone1,
                "drone2": args.drone2,
                "plan1": args.plan1,
                "plan2": args.plan2,
                "video1": args.video1,
                "video2": args.video2,
            },
        )

        self._load_plans()
        self._init_ui()

        # Video readers (UDP H.264 ports)
        self.video_readers = {}
        if args.source == "mavlink":
            for did, port in ((1, args.video1), (2, args.video2)):
                reader = UdpVideoReader(did, port)
                reader.start()
                self.video_readers[did] = reader

        # Telemetry backend
        if args.source == "mavlink":
            self.backend = MavlinkBackend(
                self.drones,
                {1: args.drone1, 2: args.drone2},
                self.survivors,
                self.logger,
                self._post_event,
                self._on_first_takeoff,
            )
        else:
            self.backend = RosBackend(
                self.drones,
                self.survivors,
                self.logger,
                self._post_event,
                self._on_first_takeoff,
            )
        self.backend.start()

        self._post_event("SYSTEM", f"Source: {args.source} | Logs: {self.logger.dir}")
        self.logger.log_message("SYSTEM", f"Control Centre started (source={args.source})")

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh_gui)
        self.timer.start(100)  # 10 Hz clean refresh

        if args.fullscreen:
            self.showFullScreen()

    def _post_event(self, source: str, message: str):
        with self._event_lock:
            self._event_queue.append((datetime.now().strftime("%H:%M:%S"), source, message))

    def _on_first_takeoff(self, mono_t: float, drone_id: int):
        if self.first_takeoff_monotonic is None:
            self.first_takeoff_monotonic = mono_t
            self._post_event("TIMER", f"Mission timer started (first take-off: D{drone_id})")
            self.logger.log_message("TIMER", f"First take-off by D{drone_id}", drone_id=drone_id)

    def _load_plans(self):
        for did, raw_path in ((1, self.args.plan1), (2, self.args.plan2)):
            if not raw_path:
                continue
            p = os.path.expanduser(raw_path)
            if not os.path.isfile(p):
                self._post_event(f"PLAN_D{did}", f"Plan file not found: {p}")
                self.logger.log_message(f"PLAN_D{did}", f"Missing plan file: {p}", drone_id=did)
                continue
            try:
                plan = SearchPlan(p, did)
                self.plans[did] = plan
                self._post_event(
                    f"PLAN_D{did}",
                    f"Loaded {os.path.basename(p)} ({len(plan.waypoints)} waypoints, "
                    f"{len(plan.boundary)} fence corners)",
                )
                self.logger.log_message(f"PLAN_D{did}", f"Loaded {p}", drone_id=did)
            except Exception as e:
                self._post_event(f"PLAN_D{did}_ERR", f"Failed to load {p}: {e}")
                self.logger.log_message(f"PLAN_D{did}_ERR", f"Load error {p}: {e}", drone_id=did)

    def _init_ui(self):
        self.setStyleSheet("""
            QMainWindow { background-color: #0b101b; }
            QLabel { color: #e2e8f0; font-family: 'DejaVu Sans', 'Ubuntu', sans-serif; }
            QTableWidget {
                background-color: #090d16;
                color: #e2e8f0;
                gridline-color: #1f2937;
                border: 1px solid #1f2937;
                font-family: 'DejaVu Sans Mono', monospace;
                font-size: 11px;
            }
            QHeaderView::section {
                background-color: #151c28;
                color: #38bdf8;
                padding: 4px 6px;
                font-weight: bold;
                font-size: 10px;
                border: 1px solid #1f2937;
            }
            QTextEdit {
                background-color: #090d16;
                color: #cbd5e1;
                border: 1px solid #1f2937;
                font-family: 'DejaVu Sans Mono', monospace;
                font-size: 10px;
            }
            QProgressBar {
                background-color: #1e293b;
                border: 1px solid #334155;
                border-radius: 3px;
                text-align: center;
                color: #f8fafc;
                font-size: 9px;
            }
            QProgressBar::chunk {
                background-color: #10b981;
            }
        """)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(6)

        # ---- 1. TOP HEADER BAR (Mission summary + ONE command: ABORT ALL / RETURN HOME)
        hdr = QFrame()
        hdr.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        h_lay = QHBoxLayout(hdr)
        h_lay.setContentsMargins(10, 6, 10, 6)
        h_lay.setSpacing(12)

        lbl_app = QLabel("NIDAR CONTROL CENTRE")
        lbl_app.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 14px;")
        h_lay.addWidget(lbl_app)

        self.lbl_search_pct = self._make_kpi_pill("SEARCH: --")
        self.lbl_surv_cnt = self._make_kpi_pill("SURVIVORS: --")
        self.lbl_kits_cnt = self._make_kpi_pill("KITS: --")
        h_lay.addWidget(self.lbl_search_pct)
        h_lay.addWidget(self.lbl_surv_cnt)
        h_lay.addWidget(self.lbl_kits_cnt)

        # Mission timer with 15 min & 30 min marks
        timer_box = QVBoxLayout()
        timer_box.setSpacing(2)
        self.lbl_timer = QLabel("TIMER: --:--:--  (15m bonus | 30m limit)")
        self.lbl_timer.setStyleSheet(
            "color: #f8fafc; font-family: 'DejaVu Sans Mono', monospace; font-weight: bold; font-size: 11px;"
        )
        self.prog_timer = TimerBarWidget()
        timer_box.addWidget(self.lbl_timer)
        timer_box.addWidget(self.prog_timer)
        h_lay.addLayout(timer_box)

        h_lay.addStretch(1)

        # Abort status readout
        self.lbl_abort_status = QLabel("ABORT: READY")
        self.lbl_abort_status.setStyleSheet(
            "color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;"
        )
        h_lay.addWidget(self.lbl_abort_status)

        # THE ONLY FLIGHT COMMAND BUTTON: ABORT ALL / RETURN HOME
        self.btn_abort = QPushButton("ABORT ALL / RETURN HOME")
        self.btn_abort.setStyleSheet("""
            QPushButton {
                background-color: #b91c1c;
                color: #ffffff;
                border: 2px solid #ef4444;
                border-radius: 5px;
                padding: 7px 16px;
                font-weight: bold;
                font-size: 12px;
            }
            QPushButton:hover { background-color: #dc2626; }
            QPushButton:pressed { background-color: #7f1d1d; }
        """)
        self.btn_abort.clicked.connect(self._on_abort_clicked)
        h_lay.addWidget(self.btn_abort)

        root.addWidget(hdr)

        # ---- 2. MIDDLE SPLIT: Large Map (left) | Videos + Dual Telemetry (right)
        mid_split = QSplitter(Qt.Horizontal)

        map_box = QFrame()
        map_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        map_vbox = QVBoxLayout(map_box)
        map_vbox.setContentsMargins(6, 6, 6, 6)
        map_vbox.setSpacing(4)
        lbl_map = QLabel("SEARCH MAP (BOUNDARY, AREAS, ROUTES, DRONES, HOME, SURVIVORS)")
        lbl_map.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 10px;")
        map_vbox.addWidget(lbl_map)
        self.map_widget = TacticalMapWidget(self.drones, self.plans, self.survivors)
        map_vbox.addWidget(self.map_widget)
        mid_split.addWidget(map_box)

        right_split = QSplitter(Qt.Vertical)

        # Videos row
        vid_box = QFrame()
        vid_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        vid_lay = QHBoxLayout(vid_box)
        vid_lay.setContentsMargins(6, 6, 6, 6)
        vid_lay.setSpacing(6)
        self.video_widgets = {}
        self.video_badges = {}
        for did in (1, 2):
            panel = QVBoxLayout()
            panel.setSpacing(2)
            badge = QLabel(f"D{did} VIDEO: NO VIDEO")
            badge.setStyleSheet("color: #94a3b8; font-size: 10px; font-weight: bold;")
            vw = VideoDisplayWidget(did)
            panel.addWidget(badge)
            panel.addWidget(vw, stretch=1)
            vid_lay.addLayout(panel)
            self.video_widgets[did] = vw
            self.video_badges[did] = badge
        right_split.addWidget(vid_box)

        # Dual telemetry panels side by side
        tel_container = QWidget()
        tel_lay = QHBoxLayout(tel_container)
        tel_lay.setContentsMargins(0, 0, 0, 0)
        tel_lay.setSpacing(6)
        self.tel_panels = {
            1: DroneTelemetryPanel(1, "#38bdf8"),
            2: DroneTelemetryPanel(2, "#34d399"),
        }
        tel_lay.addWidget(self.tel_panels[1])
        tel_lay.addWidget(self.tel_panels[2])
        right_split.addWidget(tel_container)
        right_split.setStretchFactor(0, 42)
        right_split.setStretchFactor(1, 58)

        mid_split.addWidget(right_split)
        mid_split.setStretchFactor(0, 56)
        mid_split.setStretchFactor(1, 44)
        root.addWidget(mid_split, stretch=7)

        # ---- 3. BOTTOM SPLIT: Unified Survivor List | Event Log
        bot_split = QSplitter(Qt.Horizontal)

        surv_box = QFrame()
        surv_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        surv_vbox = QVBoxLayout(surv_box)
        surv_vbox.setContentsMargins(6, 6, 6, 6)
        lbl_surv = QLabel("SURVIVOR LIST (FULL COORDINATES — POSSIBLE DUPLICATES MARKED, NEVER HIDDEN)")
        lbl_surv.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 10px;")
        surv_vbox.addWidget(lbl_surv)
        self.tbl_survivors = QTableWidget(0, 5)
        self.tbl_survivors.setHorizontalHeaderLabels(["ID", "LATITUDE", "LONGITUDE", "DRONE", "STATUS"])
        self.tbl_survivors.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_survivors.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.tbl_survivors.horizontalHeader().setSectionResizeMode(3, QHeaderView.ResizeToContents)
        self.tbl_survivors.verticalHeader().setVisible(False)
        self.tbl_survivors.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl_survivors.setSelectionBehavior(QTableWidget.SelectRows)
        surv_vbox.addWidget(self.tbl_survivors)
        bot_split.addWidget(surv_box)

        log_box = QFrame()
        log_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        log_vbox = QVBoxLayout(log_box)
        log_vbox.setContentsMargins(6, 6, 6, 6)
        lbl_log = QLabel("MESSAGES & EVENTS LOG")
        lbl_log.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 10px;")
        log_vbox.addWidget(lbl_log)
        self.txt_log = QTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.document().setMaximumBlockCount(400)
        log_vbox.addWidget(self.txt_log)
        bot_split.addWidget(log_box)
        bot_split.setStretchFactor(0, 52)
        bot_split.setStretchFactor(1, 48)
        root.addWidget(bot_split, stretch=3)

        # ---- 4. STATUS BAR
        self.lbl_status = QLabel(
            f"Source: {self.args.source.upper()} | D1: {self.args.drone1} | D2: {self.args.drone2} | "
            f"Logs: {self.logger.dir}"
        )
        self.lbl_status.setStyleSheet("color: #64748b; font-size: 10px; font-family: 'DejaVu Sans Mono', monospace;")
        root.addWidget(self.lbl_status)

    @staticmethod
    def _make_kpi_pill(text: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setStyleSheet(
            "background-color: #1e293b; color: #e2e8f0; border: 1px solid #334155; "
            "border-radius: 4px; padding: 4px 10px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 11px; font-weight: bold;"
        )
        return lbl

    def _on_abort_clicked(self):
        reply = QMessageBox.warning(
            self,
            "Confirm ABORT ALL / RETURN HOME",
            "Send RETURN HOME (RTL) to BOTH Drone 1 and Drone 2 now?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply == QMessageBox.Yes:
            self.backend.trigger_abort_rtl()
        else:
            self.logger.log_command("ABORT_RTL", 0, "CANCELLED", "Operator cancelled dialog")

    def _refresh_gui(self):
        # 1. Drain event queue into UI log
        with self._event_lock:
            pending = list(self._event_queue)
            self._event_queue.clear()
        for ts, src, msg in pending:
            col = "#cbd5e1"
            if "ERR" in src or "ALERT" in src or "ABORT" in src:
                col = "#f87171"
            elif "DUP" in src:
                col = "#fbbf24"
            elif "NIDAR" in src:
                col = "#34d399"
            elif "PLAN" in src or "TIMER" in src:
                col = "#38bdf8"
            self.txt_log.append(
                f"<span style='color:#64748b;'>[{ts}]</span> "
                f"<span style='color:{col}; font-weight:bold;'>[{src}]</span> {msg}"
            )

        # 2. Telemetry snapshots
        s1 = self.drones[1].snapshot()
        s2 = self.drones[2].snapshot()
        self.tel_panels[1].update_from_snapshot(s1, self.plans[1])
        self.tel_panels[2].update_from_snapshot(s2, self.plans[2])

        # 3. Video widgets
        for did in (1, 2):
            if self.args.source == "mavlink":
                img, st = self.video_readers[did].get_frame()
            else:
                img, st = self.backend.get_frame(did)
            self.video_widgets[did].set_frame(img, st)
            self.video_badges[did].setText(f"D{did} VIDEO: {st}")
            self.video_badges[did].setStyleSheet(
                "color: #10b981; font-size: 10px; font-weight: bold;"
                if img is not None
                else "color: #94a3b8; font-size: 10px; font-weight: bold;"
            )

        # 4. Header KPIs (never invent values)
        num_w = 0.0
        den_w = 0.0
        for did, snap in ((1, s1), (2, s2)):
            plan = self.plans[did]
            if plan and plan.wp_seqs:
                pct = plan.progress_pct(snap["current_wp"], snap["onboard_state"])
                if pct is not None:
                    weight = len(plan.wp_seqs)
                    num_w += pct * weight
                    den_w += weight
        if den_w > 0:
            self.lbl_search_pct.setText(f"SEARCH: {num_w / den_w:.0f}%")
        else:
            self.lbl_search_pct.setText("SEARCH: --")

        surv_rows = self.survivors.snapshot()
        any_link_ever = (s1["link_age_s"] is not None) or (s2["link_age_s"] is not None)
        if surv_rows:
            dups = sum(1 for r in surv_rows if r["dup_with"])
            dup_note = f" ({dups} dup?)" if dups else ""
            self.lbl_surv_cnt.setText(f"SURVIVORS: {len(surv_rows)}{dup_note}")
        elif any_link_ever:
            self.lbl_surv_cnt.setText("SURVIVORS: 0")
        else:
            self.lbl_surv_cnt.setText("SURVIVORS: --")

        if s1["kits_dropped"] is not None or s2["kits_dropped"] is not None:
            tot_k = (s1["kits_dropped"] or 0) + (s2["kits_dropped"] or 0)
            self.lbl_kits_cnt.setText(f"KITS: {tot_k}")
        else:
            self.lbl_kits_cnt.setText("KITS: --")

        # 5. Mission timer from first take-off with 15m / 30m marks
        if self.first_takeoff_monotonic is not None:
            elapsed = time.monotonic() - self.first_takeoff_monotonic
            if elapsed <= 15 * 60:
                mark = "within 15m bonus"
                col = "#10b981"
            elif elapsed <= 30 * 60:
                mark = "OVER 15m | within 30m"
                col = "#f59e0b"
            else:
                mark = "OVER 30m LIMIT"
                col = "#ef4444"
            self.prog_timer.set_progress(elapsed, col)
            self.lbl_timer.setText(f"TIMER: {fmt_hms(elapsed)}  ({mark})")
            self.lbl_timer.setStyleSheet(
                f"color: {col}; font-family: 'DejaVu Sans Mono', monospace; font-weight: bold; font-size: 11px;"
            )

        # 6. Abort status indicator
        ab1 = s1["abort_status"]
        ab2 = s2["abort_status"]
        if ab1 or ab2:
            t1 = ab1 if ab1 else "--"
            t2 = ab2 if ab2 else "--"
            self.lbl_abort_status.setText(f"ABORT: D1 {t1} | D2 {t2}")
            self.lbl_abort_status.setToolTip(
                f"D1: {s1['abort_status'] or '--'} ({s1['abort_detail'] or '--'})\n"
                f"D2: {s2['abort_status'] or '--'} ({s2['abort_detail'] or '--'})"
            )
            if ab1 == "FAILED" or ab2 == "FAILED":
                col = "#ef4444"
            elif ab1 == "ACCEPTED" and ab2 == "ACCEPTED":
                col = "#10b981"
            else:
                col = "#f59e0b"
            self.lbl_abort_status.setStyleSheet(
                f"color: {col}; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;"
            )

        # 7. Survivor table (unified, never hides duplicates)
        self.tbl_survivors.setRowCount(len(surv_rows))
        for r_idx, row in enumerate(surv_rows):
            is_dup = bool(row["dup_with"])
            vals = [
                row["label"],
                f"{row['lat']:.6f}",
                f"{row['lon']:.6f}",
                row["drone"],
                row["status"],
            ]
            for c_idx, txt in enumerate(vals):
                item = QTableWidgetItem(txt)
                if is_dup:
                    item.setForeground(QColor("#fbbf24" if c_idx < 4 else "#f87171"))
                elif c_idx == 4:
                    item.setForeground(QColor("#34d399"))
                self.tbl_survivors.setItem(r_idx, c_idx, item)

        # 8. Redraw map
        self.map_widget.update()

    def closeEvent(self, event):
        self.timer.stop()
        for r in self.video_readers.values():
            r.stop()
        self.backend.stop()
        self.logger.close()
        event.accept()


# ---------------------------------------------------------------------------
# CLI Entrypoint
# ---------------------------------------------------------------------------
def parse_args():
    ap = argparse.ArgumentParser(description="NIDAR RescueSwarm Control Centre")
    ap.add_argument("--source", choices=["mavlink", "ros"], default="mavlink",
                    help="telemetry source (default: mavlink, no ROS required)")
    ap.add_argument("--drone1", default="udpin:127.0.0.1:14600",
                    help="Drone 1 MAVLink connection string (sysid 1)")
    ap.add_argument("--drone2", default="udpin:127.0.0.1:14610",
                    help="Drone 2 MAVLink connection string (sysid 2)")
    ap.add_argument("--plan1", default="~/sim_test/search_d1_drone1.plan",
                    help="Drone 1 .plan file")
    ap.add_argument("--plan2", default="~/sim_test/search_d2_drone2.plan",
                    help="Drone 2 .plan file")
    ap.add_argument("--video1", type=int, default=5600,
                    help="Drone 1 UDP H.264 video port (0 disables)")
    ap.add_argument("--video2", type=int, default=5601,
                    help="Drone 2 UDP H.264 video port (0 disables)")
    ap.add_argument("--log-dir", default="logs",
                    help="base directory for logs/<date_time>/")
    ap.add_argument("--fullscreen", action="store_true", help="launch fullscreen")
    return ap.parse_args()


def main():
    args = parse_args()
    app = QApplication(sys.argv)
    win = ControlCentreWindow(args)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
