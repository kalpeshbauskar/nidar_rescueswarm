#!/usr/bin/env python3
"""
NIDAR RescueSwarm // Mission Control Centre (Rule 8.14, ArduCopter & ROS/Gazebo)
================================================================================
Single-screen ground monitoring station for two autonomous rescue drones.
Displays live telemetry, link/camera/detector health, search plans + organiser
KML boundary check, map with colour-coded numbered survivors (FOUND, ASSIGNED,
DELIVERED), unified survivor list (with duplicate flagging), RTP H.264 UDP video
feeds matching run_onboard.sh, mission timer from first take-off (15 / 30 min
marks), automatic final report when both drones land or abort, and ONE flight
command only: ABORT ALL / RETURN HOME.

Never displays a value that was not received (shows "--" until data arrives,
red NO LINK after 2 s without a heartbeat, greyed-out stale values).

Usage (Ubuntu 22.04 WSL, no ROS required):
    python3 control_centre.py --source mavlink \\
        --drone1 udpin:127.0.0.1:14600 \\
        --drone2 udpin:127.0.0.1:14610 \\
        --plan1 ~/sim_test/search_d1_drone1.plan \\
        --plan2 ~/sim_test/search_d2_drone2.plan
"""

import argparse
import collections
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import sys
import threading
import time
import zipfile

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

from PyQt5.QtCore import QPointF, Qt, QTimer
from PyQt5.QtGui import QBrush, QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (
    QApplication,
    QDialog,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMainWindow,
    QMessageBox,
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
DETECTOR_STALE_S = 12.0
DUP_RADIUS_M = 5.0
PROMOTE_RADIUS_M = 3.5
VIDEO_STALE_S = 2.0
ABORT_MAX_RETRIES = 5
ABORT_RETRY_INTERVAL_S = 1.0
BOUNDARY_MATCH_TOL_M = 2.0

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

# Exact Rule 8.14 status words & survivor colours
STATE_LABELS = {
    "WAIT_PLAN": "READY",
    "READY": "READY",
    "SEARCH": "SEARCHING",
    "DELIVER": "DELIVERING",
    "PAD_WAIT": "PAD WAIT",
    "LANDING": "LANDING",
    "RETURNING": "RETURNING",
    "SEARCH DONE (NO DELIV)": "RETURNING",
    "LANDED": "LANDED",
    "STOPPED": "ABORTED",
    "ABORTED": "ABORTED",
}

SURV_COLORS = {
    "FOUND": "#f59e0b",      # Amber
    "ASSIGNED": "#38bdf8",   # Cyan
    "DELIVERED": "#10b981",  # Green
}

SURV_RANK = {"FOUND": 1, "ASSIGNED": 2, "DELIVERED": 3}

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


def geo_dist_m(a, b) -> float:
    fr = LocalFrame(a[0], a[1])
    dn, de = fr.ne(b[0], b[1])
    return math.hypot(dn, de)


def point_in_poly(lat: float, lon: float, poly: list) -> bool:
    hit = False
    n = len(poly)
    for i in range(n):
        (y1, x1), (y2, x2) = poly[i], poly[i - 1]
        if (x1 > lon) != (x2 > lon) and lat < (y2 - y1) * (lon - x1) / (x2 - x1) + y1:
            hit = not hit
    return hit


def read_boundary_file(path: str):
    """Reads an organiser boundary from .kml, .kmz, or lat,lon text file."""
    expanded = os.path.expanduser(path)
    if expanded.lower().endswith(".kmz"):
        with zipfile.ZipFile(expanded) as zf:
            name = next(n for n in zf.namelist() if n.lower().endswith(".kml"))
            text = zf.read(name).decode("utf-8", "replace")
    else:
        with open(expanded, encoding="utf-8-sig", errors="replace") as fh:
            text = fh.read()
    if "<coordinates" in text:
        blocks = re.findall(r"<coordinates[^>]*>(.*?)</coordinates>", text, re.S)
        if not blocks:
            raise ValueError(f"{expanded}: no <coordinates> found")
        block = max(blocks, key=lambda b: len(b.split()))
        pts = [(float(c.split(",")[1]), float(c.split(",")[0])) for c in block.split()]
    else:
        pts = [
            tuple(float(v) for v in re.split(r"[,\s]+", ln.strip())[:2])
            for ln in text.splitlines()
            if re.match(r"\s*-?\d", ln)
        ]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts.pop()
    if len(pts) < 3:
        raise ValueError(f"{expanded}: need at least 3 boundary corners")
    return pts


def check_plan_against_boundary(plan, boundary_pts: list):
    """Compares a loaded SearchPlan against an organiser boundary polygon (read-only)."""
    if plan is None:
        return dict(ok=False, detail="no plan loaded")
    pf = plan.boundary
    if len(pf) < 3:
        return dict(ok=False, detail="plan has no fence")
    outside_wps = sum(1 for (lat, lon) in plan.waypoints if not point_in_poly(lat, lon, boundary_pts))
    if len(pf) != len(boundary_pts):
        return dict(
            ok=False,
            detail=f"corners {len(pf)} vs {len(boundary_pts)}, {outside_wps} wps outside",
        )
    # Match corners ignoring start index and winding direction (CW/CCW)
    n = len(boundary_pts)
    best_max_err = float("inf")
    for rev in (False, True):
        cand = list(reversed(boundary_pts)) if rev else boundary_pts
        for shift in range(n):
            max_err = max(geo_dist_m(pf[i], cand[(i + shift) % n]) for i in range(n))
            if max_err < best_max_err:
                best_max_err = max_err
    ok = (best_max_err <= BOUNDARY_MATCH_TOL_M) and (outside_wps == 0)
    if ok:
        return dict(ok=True, max_err=best_max_err, outside_wps=0,
                    detail=f"MATCH (err {best_max_err:.1f} m)")
    return dict(ok=False, max_err=best_max_err, outside_wps=outside_wps,
                detail=f"MISMATCH (err {best_max_err:.1f} m, {outside_wps} wps out)")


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


def is_hidden_statustext(text: str) -> bool:
    """Rule 8.14 requirement #11: hide noisy 'No ap_message for mavlink id' lines."""
    return "no ap_message for mavlink id" in text.lower()


# ---------------------------------------------------------------------------
# Search Plan Loader (.plan JSON from make_search_plan.py)
# ---------------------------------------------------------------------------
class SearchPlan:
    """Holds boundary polygon, search route waypoints, home and coverage info."""

    def __init__(self, path: str, drone_id: int):
        self.path = os.path.expanduser(path)
        self.drone_id = drone_id
        self.boundary = []
        self.home = None
        self.waypoints = []
        self.wp_seqs = []
        self.total_items = 0
        self.search_alt = None
        self.area_poly = []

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
            seq = idx + 1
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

    def progress_pct(self, current_seq, mission_status=None, max_seq=None):
        """G5: Always reflect the real furthest search waypoint flown (never jump to 100% on abort)."""
        if not self.wp_seqs:
            return None
        seq = max_seq if max_seq is not None else current_seq
        if seq is None:
            return None
        if mission_status == "DELIVERING":
            return 100.0
        first_seq = self.wp_seqs[0]
        last_seq = self.wp_seqs[-1]
        if seq < first_seq:
            return 0.0
        if seq >= last_seq:
            return 100.0
        return max(0.0, min(100.0, (seq - first_seq) * 100.0 / max(1, last_seq - first_seq)))


# ---------------------------------------------------------------------------
# Session Logger (saves telemetry, messages, commands, survivors & final report)
# ---------------------------------------------------------------------------
class SessionLogger:
    """Thread-safe rotating JSONL session logger in logs/<date_time>/ (20 MB x 3 files)."""

    MAX_LOG_BYTES = 20 * 1024 * 1024
    MAX_BACKUPS = 3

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
        self.started_mono = time.monotonic()
        self.bytes_written = 0
        self.last_write_mono = None
        self.write_error = None

    def _rotate_if_needed(self, attr_name: str, fname: str):
        fh = getattr(self, attr_name)
        try:
            if fh.tell() < self.MAX_LOG_BYTES:
                return
            fh.flush()
            fh.close()
        except Exception:
            return
        base = self.dir / fname
        for idx in range(self.MAX_BACKUPS, 0, -1):
            src = self.dir / (fname if idx == 1 else f"{fname}.{idx - 1}")
            dst = self.dir / f"{fname}.{idx}"
            if idx == self.MAX_BACKUPS and dst.exists():
                dst.unlink()
            if src.exists():
                src.replace(dst)
        setattr(self, attr_name, open(base, "a", encoding="utf-8"))

    def _write_line(self, attr_name: str, fname: str, rec: dict, flush_now: bool = True):
        try:
            self._rotate_if_needed(attr_name, fname)
            line = json.dumps(rec) + "\n"
            fh = getattr(self, attr_name)
            fh.write(line)
            if flush_now:
                fh.flush()
            self.bytes_written += len(line)
            if flush_now:       # only now it has left our memory; a full disk is noticed here
                self.last_write_mono = time.monotonic()
                self.write_error = None
        except Exception as e:
            self.write_error = str(e)

    def recording_status(self) -> dict:
        with self.lock:
            now = time.monotonic()
            active = (
                self.write_error is None
                and self.bytes_written > 0
                and self.last_write_mono is not None
                and (now - self.last_write_mono) <= 10.0
            )
            return {
                "active": active,
                "elapsed_s": max(0.0, now - self.started_mono),
                "bytes_written": self.bytes_written,
                "write_error": self.write_error,
                "dir": str(self.dir),
            }

    def log_telemetry(self, drone_id: int, snapshot: dict, force: bool = False):
        now = time.monotonic()
        with self.lock:
            if not force and (now - self._last_tel_write.get(drone_id, 0.0)) < 0.2:
                return
            self._last_tel_write[drone_id] = now
            rec = {"ts_utc": utc_iso(), "drone_id": drone_id, **snapshot}
            rec.pop("trail", None)      # the map trail, repeated in every line, was 86 % of the file
            self._tel_count += 1
            self._write_line("_f_tel", "telemetry.jsonl", rec, flush_now=(self._tel_count % 10 == 0))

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
            self._write_line("_f_msg", "messages.jsonl", rec, flush_now=True)

    def log_command(self, action: str, drone_id: int, status: str, detail: str = ""):
        with self.lock:
            rec = {
                "ts_utc": utc_iso(),
                "action": action,
                "drone_id": drone_id,
                "status": status,
                "detail": detail,
            }
            self._write_line("_f_cmd", "commands.jsonl", rec, flush_now=True)

    def save_survivors(self, rows: list):
        with self.lock:
            with open(self.dir / "survivors.json", "w", encoding="utf-8") as fh:
                json.dump(rows, fh, indent=2)

    def save_final_report(self, report_dict: dict, report_text: str):
        with self.lock:
            self._f_tel.flush()         # the PDF is made from the log files
            with open(self.dir / "final_report.json", "w", encoding="utf-8") as fh:
                json.dump(report_dict, fh, indent=2)
            with open(self.dir / "final_report.txt", "w", encoding="utf-8") as fh:
                fh.write(report_text)
        return self.dir / "final_report.txt"

    def close(self):
        with self.lock:
            for fh in (self._f_tel, self._f_msg, self._f_cmd):
                try:
                    fh.flush()
                    fh.close()
                except Exception:
                    pass


# ---------------------------------------------------------------------------
# Unified Survivor Registry (upserts repeated SR msgs; never hides duplicates)
# ---------------------------------------------------------------------------
class SurvivorRegistry:
    """Thread-safe list supporting repeated SR upserts and FOUND/ASSIGNED/DELIVERED."""

    def __init__(self, dup_radius_m: float = DUP_RADIUS_M):
        self.dup_radius_m = dup_radius_m
        self.lock = threading.Lock()
        self.items = []
        self._last_uid = 0
        self.kit_events = []
        self.active_flight = {1: 0, 2: 0}
        self.active_session = {1: None, 2: None}

    def clear(self, min_flights: dict = None):
        """G6: Clear all survivor and kit records cleanly at START of a new flight.
        If min_flights is given ({1: f1, 2: f2}), messages from older flights in the
        SAME session are rejected (while a restarted onboard with a new session is accepted)."""
        with self.lock:
            self.items.clear()
            self.kit_events.clear()
            if min_flights:
                self.active_flight = {
                    1: max(self.active_flight.get(1, 0), int(min_flights.get(1, 0))),
                    2: max(self.active_flight.get(2, 0), int(min_flights.get(2, 0))),
                }
            else:
                self.active_flight = {1: 0, 2: 0}

    def _recompute_dups(self):
        for r in self.items:
            r["dup_with"] = []
        for i in range(len(self.items)):
            for j in range(i + 1, len(self.items)):
                a, b = self.items[i], self.items[j]
                if geo_dist_m((a["lat"], a["lon"]), (b["lat"], b["lon"])) <= self.dup_radius_m:
                    a["dup_with"].append(b["label"])
                    b["dup_with"].append(a["label"])

    def upsert(self, drone_id: int, lat: float, lon: float, status: str = "FOUND",
               remote_id=None, source_msg: str = "", flight_num=None, session_code=None):
        status = status.upper()
        if status not in SURV_RANK:
            status = "FOUND"
        with self.lock:
            # G6 + Fix 4: Session + flight number filter.
            # New session_code = onboard_mission.py restarted -> accept its fresh flight counter.
            if session_code is not None:
                cur_s = self.active_session.get(drone_id)
                if cur_s != session_code:
                    self.active_session[drone_id] = session_code
                    self.active_flight[drone_id] = int(flight_num or 0)
                elif flight_num is not None:
                    cur_f = self.active_flight.get(drone_id, 0)
                    if flight_num < cur_f:
                        return None, [dict(x) for x in self.items], False
                    if flight_num > cur_f:
                        self.active_flight[drone_id] = flight_num
                        self.items = [it for it in self.items if it["drone_id"] != drone_id]
                        self.kit_events = [ke for ke in self.kit_events if ke["drone_id"] != drone_id]
            elif flight_num is not None:
                cur_f = self.active_flight.get(drone_id, 0)
                if flight_num < cur_f:
                    return None, [dict(x) for x in self.items], False
                if flight_num > cur_f:
                    self.active_flight[drone_id] = flight_num
                    self.items = [it for it in self.items if it["drone_id"] != drone_id]
                    self.kit_events = [ke for ke in self.kit_events if ke["drone_id"] != drone_id]

            target = None
            if remote_id is not None:
                for it in self.items:
                    if it["drone_id"] == drone_id and it["remote_id"] == remote_id:
                        target = it
                        break
                if target is None:
                    # The Jetson first says "SURVIVOR lat lon" (no number), then repeats
                    # "SR <number> ...". The numbered message takes over that row.
                    # Messages with a session code have permanent numbers, so they may only
                    # take a row that has no number yet. Old messages may join any close row.
                    near = [(geo_dist_m((it["lat"], it["lon"]), (lat, lon)), i)
                            for i, it in enumerate(self.items)
                            if it["drone_id"] == drone_id
                            and (it["remote_id"] is None or session_code is None)]
                    if near and min(near)[0] <= self.dup_radius_m:
                        target = self.items[min(near)[1]]
            else:
                # G7: Merge any report within 3 m on the SAME drone (one row, one kit)
                for it in self.items:
                    if (it["drone_id"] == drone_id
                            and geo_dist_m((it["lat"], it["lon"]), (lat, lon)) <= self.dup_radius_m):
                        return dict(it), [dict(x) for x in self.items], False

            created = False
            if target is None:
                self._last_uid += 1      # never reused, even after rows are removed
                idx = self._last_uid
                label = f"D{drone_id}-S{remote_id}" if remote_id is not None else f"S{idx}"
                target = {
                    "uid": idx,
                    "label": label,
                    "remote_id": remote_id,
                    "drone_id": drone_id,
                    "drone": f"D{drone_id}",
                    "lat": lat,
                    "lon": lon,
                    "status": status,
                    "kit_num": None,
                    "flight_num": flight_num,
                    "shared_from": None,
                    "dup_with": [],
                    "ts_utc": utc_iso(),
                    "updated_utc": utc_iso(),
                    "source_msg": source_msg,
                }
                self.items.append(target)
                created = True
            else:
                if remote_id is not None and target["remote_id"] is None:
                    target["remote_id"] = remote_id
                    target["label"] = f"D{drone_id}-S{remote_id}"
                target["lat"] = lat
                target["lon"] = lon
                if SURV_RANK[status] >= SURV_RANK.get(target["status"], 0):
                    target["status"] = status
                if flight_num is not None:
                    target["flight_num"] = flight_num
                target["updated_utc"] = utc_iso()
                if source_msg:
                    target["source_msg"] = source_msg

            self._recompute_dups()
            return dict(target), [dict(x) for x in self.items], created

    def mark_kit_delivered(self, drone_id: int, kit_num: int, remote_id: int):
        with self.lock:
            self.kit_events.append({
                "ts_utc": utc_iso(),
                "drone_id": drone_id,
                "kit_num": kit_num,
                "remote_id": remote_id,
                "label": f"D{drone_id}-S{remote_id}",
            })
            target = None
            for it in self.items:
                if it["drone_id"] == drone_id and it["remote_id"] == remote_id:
                    target = it
                    break
            if target is not None:
                target["status"] = "DELIVERED"
                target["kit_num"] = kit_num
                target["updated_utc"] = utc_iso()
            return (dict(target) if target else None), [dict(x) for x in self.items]

    def set_sure(self, drone_id: int, remote_id: int, sure: float):
        with self.lock:
            for it in self.items:
                if it["drone_id"] == drone_id and it["remote_id"] == remote_id:
                    it["sure"] = sure

    def mark_shared_kit(self, helper: int, kit_num: int, finder: int, remote_id: int):
        """Drone `helper` dropped a kit for a person that drone `finder` found. Repeats change nothing."""
        with self.lock:
            label = f"D{finder}-S{remote_id}"
            new = not any(ev.get("shared") and ev["drone_id"] == helper and ev["label"] == label for ev in self.kit_events)
            if new:
                self.kit_events.append({"ts_utc": utc_iso(), "drone_id": helper, "kit_num": kit_num,
                                        "remote_id": remote_id, "label": label, "shared": True})
            for it in self.items:
                if it["drone_id"] == finder and it["remote_id"] == remote_id and it["status"] != "DELIVERED":
                    it.update(status="DELIVERED", kit_num=kit_num, served_by=helper, updated_utc=utc_iso())
            return new, [dict(x) for x in self.items]

    def snapshot(self):
        with self.lock:
            return [dict(x) for x in self.items]

    def kits_snapshot(self):
        with self.lock:
            return [dict(x) for x in self.kit_events]


def count_people(rows, radius_m: float = DUP_RADIUS_M) -> int:
    """How many different PEOPLE the rows describe. A person on the border between the halves
    is reported by both drones: closest D1/D2 pairs within radius_m count once, each row in
    at most one pair. Rows of the same drone are always different people. Nothing is hidden."""
    a = [r for r in rows if r["drone_id"] == 1]
    b = [r for r in rows if r["drone_id"] == 2]
    pairs = sorted((geo_dist_m((p["lat"], p["lon"]), (q["lat"], q["lon"])), i, j)
                   for i, p in enumerate(a) for j, q in enumerate(b))
    ua, ub = set(), set()
    for d, i, j in pairs:
        if d <= radius_m and i not in ua and j not in ub:
            ua.add(i)
            ub.add(j)
    return len(rows) - len(ua)


def served_text(row) -> str:
    """'D2', or 'D2, kit from D1' when the other drone served the person."""
    return f"{row['drone']}, kit from D{row['served_by']}" if row.get("served_by") else row["drone"]


def people_text(rows) -> str:
    """'10', or '10 (11 reports)' when both drones reported the same person."""
    n = count_people(rows)
    return str(n) if n == len(rows) else f"{n} ({len(rows)} reports)"


# ---------------------------------------------------------------------------
# Drone Telemetry Container (strictly None until actually received)
# ---------------------------------------------------------------------------
class DroneTelemetry:
    """Thread-safe telemetry state for one drone. Nothing is pre-filled or faked."""

    def __init__(self, drone_id: int, expected_sysid: int = None):
        self.drone_id = drone_id
        self.expected_sysid = expected_sysid if expected_sysid is not None else drone_id
        self.lock = threading.Lock()

        # Connectivity & link quality tracking
        self.last_heartbeat = None
        self.hb_times = collections.deque(maxlen=40)
        self.sysid = None
        self.wrong_sysid_seen = None

        # Avionics (all None until received)
        self.mode = None
        self.mode_num = None
        self.armed = None
        self.lat = None
        self.lon = None
        self.rel_alt_m = None
        self.max_alt_m = None
        self.vx = None
        self.vy = None
        self.vz = None
        self.speed_h = None
        self.climb_rate = None
        self.heading_deg = None
        self.roll_deg = None
        self.pitch_deg = None
        self.battery_pct = None
        self.min_battery_pct = None
        self.battery_v = None
        self.battery_a = None
        self.gps_fix = None
        self.gps_fix_num = None
        self.satellites = None
        self.current_wp = None
        self.home_lat = None
        self.home_lon = None

        # Flight timing (wall clock for mission timer/reports; monotonic for timeouts)
        self.had_flight = False
        self.took_off_at = None        # wall-clock epoch (time.time()) for mission timer/reports
        self.finished_at = None        # wall-clock epoch when ACTUALLY landed/disarmed
        self.max_wp_seq = None         # G5: furthest mission waypoint actually reached
        self.session_code = None       # Fix 4: 2-char random onboard session ID
        self.flight_num = 0            # G6: current onboard flight counter
        self.rally_verified = None     # Stage 1: D2 rally readback verified
        self.rally_point = None        # Stage 1: (lat, lon, alt)

        # NIDAR onboard mission messages & health
        self.plan_ok = None
        self.plan_info = None
        self.bays_closed = None
        self.raw_state = None
        self.mission_status = None     # READY, SEARCHING, DELIVERING, RETURNING, LANDED, ABORTED
        self.kits_dropped = None
        self.kits_planned = None
        self.reported_surv_count = None
        self.cam_fps = None
        self.camera_alert = False
        self.last_status_time = None   # monotonic time of last NIDAR ST message
        self.last_nidar_msg = None

        # Abort / RTL command tracking
        self.abort_triggered = False
        self.abort_status = None
        self.abort_detail = None

        # Live position trail [(lat, lon), ...]
        self.trail = collections.deque(maxlen=600)

    def link_age(self, now: float = None):
        if self.last_heartbeat is None:
            return None
        if now is None:
            now = time.monotonic()
        return max(0.0, now - self.last_heartbeat)

    def is_link_ok(self, now: float = None) -> bool:
        age = self.link_age(now)
        return age is not None and age <= LINK_TIMEOUT_S

    def link_quality_pct(self, now: float = None):
        """Measured from actual heartbeat arrival density over last 10 s."""
        if self.last_heartbeat is None:
            return None
        if now is None:
            now = time.monotonic()
        age = now - self.last_heartbeat
        if age > LINK_TIMEOUT_S:
            return 0
        recent = [t for t in self.hb_times if now - t <= 10.0]
        if len(recent) < 2:
            return 100
        # Estimate expected rate from observed median gap (at least 1 Hz for ArduPilot)
        gaps = [recent[i] - recent[i - 1] for i in range(1, len(recent)) if recent[i] > recent[i - 1]]
        if not gaps:
            return 100
        med_gap = sorted(gaps)[len(gaps) // 2]
        expected_hz = max(1.0, min(10.0, 1.0 / med_gap))
        window = min(10.0, max(2.0, now - recent[0]))
        expected = max(1.0, expected_hz * window)
        return max(0, min(100, int(round(100.0 * len(recent) / expected))))

    def compute_mission_status_locked(self):
        if self.abort_triggered and (self.abort_status == "ACCEPTED" or self.mode == "RTL"):
            if self.raw_state == "LANDED" or (self.had_flight and self.armed is False):
                return "ABORTED, LANDED"
            return "ABORTED"
        if self.raw_state in STATE_LABELS:
            mapped = STATE_LABELS[self.raw_state]
            if mapped == "ABORTED" and self.mode == "RTL":
                return "ABORTED"
            return mapped
        if self.mode == "RTL":
            return "ABORTED" if self.abort_triggered else "RETURNING"
        if self.last_heartbeat is not None:
            return "READY"
        return None

    def snapshot(self) -> dict:
        with self.lock:
            now = time.monotonic()
            age = self.link_age(now)
            link_ok = (age is not None and age <= LINK_TIMEOUT_S)
            det_age = (now - self.last_status_time) if self.last_status_time is not None else None
            mission_status = self.compute_mission_status_locked()
            self.mission_status = mission_status
            return {
                "sysid": self.sysid,
                "link_ok": link_ok,
                "link_age_s": round(age, 2) if age is not None else None,
                "link_quality_pct": self.link_quality_pct(now),
                "mode": self.mode,
                "armed": self.armed,
                "lat": self.lat,
                "lon": self.lon,
                "rel_alt_m": self.rel_alt_m,
                "max_alt_m": self.max_alt_m,
                "speed_h": self.speed_h,
                "climb_rate": self.climb_rate,
                "heading_deg": self.heading_deg,
                "battery_pct": self.battery_pct,
                "min_battery_pct": self.min_battery_pct,
                "battery_v": self.battery_v,
                "battery_a": self.battery_a,
                "gps_fix": self.gps_fix,
                "satellites": self.satellites,
                "current_wp": self.current_wp,
                "max_wp_seq": self.max_wp_seq,
                "home_lat": self.home_lat,
                "home_lon": self.home_lon,
                "had_flight": self.had_flight,
                "took_off_at": self.took_off_at,
                "finished_at": self.finished_at,
                "flight_num": self.flight_num,
                "plan_ok": self.plan_ok,
                "plan_info": self.plan_info,
                "bays_closed": self.bays_closed,
                "raw_state": self.raw_state,
                "mission_status": mission_status,
                "kits_dropped": self.kits_dropped,
                "kits_planned": self.kits_planned,
                "reported_surv_count": self.reported_surv_count,
                "cam_fps": self.cam_fps,
                "camera_alert": self.camera_alert,
                "detector_age_s": round(det_age, 1) if det_age is not None else None,
                "last_nidar_msg": self.last_nidar_msg,
                "abort_triggered": self.abort_triggered,
                "abort_status": self.abort_status,
                "abort_detail": self.abort_detail,
                "trail": list(self.trail),
            }


# ---------------------------------------------------------------------------
# NIDAR STATUSTEXT Parser (existing + new Rule 8.14 short messages)
# ---------------------------------------------------------------------------
# Support legacy (no flight), f<N>, and new r<sess>-<fnum> ST/SR formats (<= 50 chars)
_RE_STATUS = re.compile(
    r"^ST\s+(\S+)(?:\s+(?:r([0-9a-zA-Z]+)-(\d+)|f=?(\d+)))?\s+t=(\d+)\s+s=(\d+)\s+k=(\d+)\s+fps=(\d+(?:\.\d+)?)$"
)
_RE_SR = re.compile(
    r"^SR\s+(\d+)(?:\s+(?:r([0-9a-zA-Z]+)-(\d+)|f=?(\d+)))?\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\s+(FOUND|ASSIGNED|DELIVERED)$"
)
_RE_SC = re.compile(r"^SC\s+(\d+)\s+r([0-9a-zA-Z]+)-(\d+)\s+(\d(?:\.\d+)?)$")     # certainty of a person, 0 to 1
_RE_SK = re.compile(r"^SK\s+(\d+)\s+D([12])-S(\d+)\s+r([0-9a-zA-Z]+)-(\d+)$")                               # kit for a person of the other drone
RE_SHARE_NOTE = re.compile(r"^SH\s+(\d+)\s+(OK|FAIL|NO)(?:\s+(\d+))?$")
_RE_SEARCH_STARTED = re.compile(r"^search started(?:\s+(?:r([0-9a-zA-Z]+)-(\d+)|f=?(\d+)))?$")
_RE_SURVIVOR = re.compile(r"^SURVIVOR\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)$")
_RE_KIT_DROP = re.compile(r"^KIT\s+(\d+)\s+of\s+(\d+)\s+dropped$")
_RE_KIT_SID = re.compile(r"^KIT\s+(\d+)\s+S(\d+)$")
_RE_DELIVERING = re.compile(r"^delivering\s+(\d+)\s+kits$")
_RE_PLAN_OK = re.compile(r"^plan ok:\s*(.+)$")


def parse_nidar_status_body(body: str):
    """Public helper returning dict(state, session_code, flight_num, elapsed_s, found, kits, fps) or None."""
    m = _RE_STATUS.match(body)
    if not m:
        return None
    sess = m.group(2)
    fnum = int(m.group(3)) if m.group(3) is not None else (int(m.group(4)) if m.group(4) is not None else None)
    return {
        "state": m.group(1),
        "session_code": sess,
        "flight_num": fnum,
        "elapsed_s": int(m.group(5)),
        "found": int(m.group(6)),
        "kits": int(m.group(7)),
        "fps": float(m.group(8)),
    }


def _accept_session_flight_locked(drone: DroneTelemetry, sess, fnum):
    """Fix 4: Accept new session_code (onboard restarted); reject older flight_num in same session."""
    if sess is not None:
        if drone.session_code != sess:
            drone.session_code = sess
            drone.flight_num = int(fnum or 0)
            return True
    if fnum is not None:
        if fnum < drone.flight_num:
            return False
        if fnum > drone.flight_num:
            drone.flight_num = fnum
    return True


def handle_nidar_statustext(drone: DroneTelemetry, survivors: SurvivorRegistry,
                            logger: SessionLogger, event_cb, on_first_takeoff,
                            raw_text: str, severity=None):
    """Parses STATUSTEXT from onboard_mission.py; hides noisy MAVLink warnings."""
    text = raw_text.strip("\x00 ").strip()
    if not text or is_hidden_statustext(text):
        return
    if not text.startswith("NIDAR "):
        logger.log_message(f"D{drone.drone_id}_MSG", text, drone_id=drone.drone_id,
                           severity=severity, raw_type="STATUSTEXT")
        event_cb(f"D{drone.drone_id}", text)
        return

    body = text[6:].strip()
    now_mono = time.monotonic()
    now_wall = time.time()

    # 1. Repeated 5 s status message: ST <state> [r<sess>-<f>|f<N>] t=<sec> s=<found> k=<kits> fps=<fps>
    st_info = parse_nidar_status_body(body)
    if st_info is not None:
        st_name = st_info["state"]
        sess = st_info["session_code"]
        fnum = st_info["flight_num"]
        elapsed_s = st_info["elapsed_s"]
        found_cnt = st_info["found"]
        kits_cnt = st_info["kits"]
        fps = st_info["fps"]
        logger.log_message(f"D{drone.drone_id}_ST", body, drone_id=drone.drone_id,
                           severity=severity, raw_type="NIDAR_ST")
        sync_takeoff = False
        takeoff_wall = None
        with drone.lock:
            # G6 + Fix 4: Ignore ST only from an older flight in the SAME session
            if not _accept_session_flight_locked(drone, sess, fnum):
                return
            # G3: Repeated ST READY must NEVER overwrite LANDED
            if not (st_name == "READY" and drone.raw_state == "LANDED" and not drone.armed and drone.had_flight):
                drone.raw_state = st_name
            drone.reported_surv_count = found_cnt
            drone.kits_dropped = kits_cnt
            drone.cam_fps = fps
            drone.camera_alert = (fps <= 0.0 and st_name == "SEARCH")
            drone.last_status_time = now_mono
            drone.last_nidar_msg = body
            if st_name in ("SEARCH", "DELIVER", "PAD_WAIT", "LANDING", "RETURNING", "LANDED", "STOPPED") and elapsed_s > 0:
                drone.had_flight = True
                t0_wall = now_wall - elapsed_s
                if drone.took_off_at is None or t0_wall < drone.took_off_at - 1.5:
                    drone.took_off_at = t0_wall
                takeoff_wall = drone.took_off_at
                sync_takeoff = True
                if st_name == "LANDED" and drone.armed is False and drone.finished_at is None:
                    drone.finished_at = now_wall
        if sync_takeoff and takeoff_wall is not None:
            on_first_takeoff(takeoff_wall, drone.drone_id)
        return

    # 2. Repeated 1 s survivor entry: SR <id> [r<sess>-<f>|f<N>] <lat> <lon> <FOUND|ASSIGNED|DELIVERED>
    m_sr = _RE_SR.match(body)
    if m_sr:
        sid = int(m_sr.group(1))
        sess = m_sr.group(2)
        fnum = int(m_sr.group(3)) if m_sr.group(3) is not None else (int(m_sr.group(4)) if m_sr.group(4) is not None else None)
        lat = float(m_sr.group(5))
        lon = float(m_sr.group(6))
        st = m_sr.group(7)
        with drone.lock:
            if not _accept_session_flight_locked(drone, sess, fnum):
                return
        rec, all_rows, created = survivors.upsert(
            drone.drone_id, lat, lon, status=st, remote_id=sid,
            source_msg=body, flight_num=fnum, session_code=sess,
        )
        if rec is None:
            return
        logger.save_survivors(all_rows)
        if created:
            logger.log_message(f"D{drone.drone_id}_SR", body, drone_id=drone.drone_id,
                               severity=severity, raw_type="NIDAR_SR")
            msg = f"{rec['label']} {lat:.6f}, {lon:.6f} [{rec['status']}]"
            if rec["dup_with"]:
                msg += f" (DUP? {', '.join(rec['dup_with'])})"
            event_cb(f"D{drone.drone_id} SURVIVOR", msg)
        return

    # 3. Kit delivered to survivor ID: KIT <done> S<sid>
    m_ks = _RE_KIT_SID.match(body)
    if m_ks:
        kit_num, sid = int(m_ks.group(1)), int(m_ks.group(2))
        _, all_rows = survivors.mark_kit_delivered(drone.drone_id, kit_num, sid)
        logger.save_survivors(all_rows)
        logger.log_message(f"D{drone.drone_id}_NIDAR", body, drone_id=drone.drone_id,
                           severity=severity, raw_type="NIDAR_KIT_SID")
        event_cb(f"D{drone.drone_id} KIT", f"Kit #{kit_num} DELIVERED to D{drone.drone_id}-S{sid}")
        return

    # Kit sharing: repeated, so only the first one of each is news
    m_sc = _RE_SC.match(body)
    if m_sc:
        with drone.lock:
            if not _accept_session_flight_locked(drone, m_sc.group(2), int(m_sc.group(3))):
                return
        survivors.set_sure(drone.drone_id, int(m_sc.group(1)), float(m_sc.group(4)))
        return
    m_sk = _RE_SK.match(body)
    if m_sk:
        kit_num, finder, sid = (int(v) for v in m_sk.groups()[:3])
        with drone.lock:
            if not _accept_session_flight_locked(drone, m_sk.group(4), int(m_sk.group(5))):
                return
        new, all_rows = survivors.mark_shared_kit(drone.drone_id, kit_num, finder, sid)
        if new:
            logger.save_survivors(all_rows)
            logger.log_message(f"D{drone.drone_id}_NIDAR", body, drone_id=drone.drone_id,
                               severity=severity, raw_type="NIDAR_KIT_SID")
            event_cb(f"D{drone.drone_id} KIT", f"Shared kit #{kit_num} DELIVERED to D{finder}-S{sid}")
        return
    if RE_SHARE_NOTE.match(body):
        return

    # Existing NIDAR event messages (keep all)
    logger.log_message(f"D{drone.drone_id}_NIDAR", body, drone_id=drone.drone_id,
                       severity=severity, raw_type="STATUSTEXT")
    event_cb(f"D{drone.drone_id} NIDAR", body)

    with drone.lock:
        drone.last_nidar_msg = body
        m_plan = _RE_PLAN_OK.match(body)
        m_ss = _RE_SEARCH_STARTED.match(body)
        if m_plan:
            drone.plan_ok = True
            drone.plan_info = m_plan.group(1)
        elif body in (
            "plan is not a NIDAR search plan",
            "no fence on the Pixhawk",
            "fence is switched off",
            "could not read the fence settings",
            "plan could not be read again",
            "no plan was loaded, watching only",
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
        elif m_ss:
            ss_sess = m_ss.group(1)
            ss_fnum = int(m_ss.group(2)) if m_ss.group(2) is not None else (int(m_ss.group(3)) if m_ss.group(3) is not None else None)
            _accept_session_flight_locked(drone, ss_sess, ss_fnum)
            drone.raw_state = "SEARCH"
            drone.had_flight = True
        elif body == "search done, delivery is switched off":
            drone.raw_state = "RETURNING"
        elif body == "all kits dropped, returning home":
            drone.raw_state = "RETURNING"
        elif body.startswith("pad wait") or body == "all kits dropped, waiting for pad":
            drone.raw_state = "PAD_WAIT"
        elif body in ("pad cleared, landing", "pad wait ended, landing"):
            drone.raw_state = "LANDING"
        elif body == "landed":
            drone.raw_state = "LANDED"
            if drone.had_flight and drone.finished_at is None:
                drone.finished_at = now_wall
        elif body in ("mode changed, standing down", "flight mode changed, standing down"):
            drone.raw_state = "STOPPED"
        elif body == "NO CAMERA PICTURES":
            drone.camera_alert = True

        m_del = _RE_DELIVERING.match(body)
        if m_del:
            drone.kits_planned = int(m_del.group(1))
            drone.raw_state = "DELIVER"

        m_kit = _RE_KIT_DROP.match(body)
        if m_kit:
            drone.kits_dropped = int(m_kit.group(1))
            drone.kits_planned = int(m_kit.group(2))

    m_srv = _RE_SURVIVOR.match(body)
    if m_srv:
        lat, lon = float(m_srv.group(1)), float(m_srv.group(2))
        rec, all_rows, created = survivors.upsert(
            drone.drone_id, lat, lon, status="FOUND", remote_id=None, source_msg=body
        )
        if rec is None:
            return
        logger.save_survivors(all_rows)
        if created and rec["dup_with"]:
            event_cb(f"D{drone.drone_id} DUP?", f"{rec['label']} near {', '.join(rec['dup_with'])}")


# ---------------------------------------------------------------------------
# GStreamer RTP H.264 UDP Video Receiver (matches run_onboard.sh format)
# ---------------------------------------------------------------------------
class UdpVideoReader:
    """Receives RTP-H264 UDP video (same rtph264pay format as run_onboard.sh)."""

    def __init__(self, drone_id: int, port: int):
        self.drone_id = drone_id
        self.port = int(port)
        self.lock = threading.Lock()
        self.frame = None
        self.frame_ts = None
        self.frame_times = collections.deque(maxlen=60)
        self.running = False
        self.pipeline = None
        self._thread = None
        self.rec_tap = False      # True: also offer the received H.264 (not decoded) at rec_sink
        self.rec_sink = None

    def start(self):
        if self.port <= 0:
            return
        self.running = True
        self._thread = threading.Thread(target=self._run, daemon=True, name=f"GstVideoD{self.drone_id}")
        self._thread.start()

    def _run(self):
        try:
            import gi
            gi.require_version("Gst", "1.0")
            from gi.repository import Gst
            Gst.init(None)
        except Exception:
            return

        pipe_str = (
            f"udpsrc port={self.port} buffer-size=2097152 "      # a full picture comes in one burst
            'caps="application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96" '
            "! rtpjitterbuffer latency=100 "
            "! rtph264depay ! " + (
                # The recording branch may lose data (leaky), but it can never hold up the live picture
                "tee name=t t. ! queue leaky=downstream max-size-buffers=0 max-size-time=0 max-size-bytes=8000000 "
                "! h264parse config-interval=-1 ! video/x-h264,stream-format=byte-stream,alignment=au "
                "! appsink name=rec emit-signals=false max-buffers=600 drop=true sync=false async=false "
                "t. ! queue ! " if self.rec_tap else "") +
            "h264parse ! avdec_h264 ! videoconvert "
            "! video/x-raw,format=BGR "
            "! appsink name=sink emit-signals=false max-buffers=1 drop=true sync=false"
        )
        try:
            pipeline = Gst.parse_launch(pipe_str)
        except Exception:
            return
        self.pipeline = pipeline
        sink = pipeline.get_by_name("sink")
        self.rec_sink = pipeline.get_by_name("rec") if self.rec_tap else None
        pipeline.set_state(Gst.State.PLAYING)

        try:
            while self.running:
                sample = sink.emit("try-pull-sample", 100_000_000)  # 100 ms
                if sample is None:
                    continue
                buf = sample.get_buffer()
                caps = sample.get_caps()
                s = caps.get_structure(0)
                w, h = s.get_value("width"), s.get_value("height")
                ok, mapinfo = buf.map(Gst.MapFlags.READ)
                if ok:
                    try:
                        arr = np.frombuffer(mapinfo.data, dtype=np.uint8)
                        expected = h * w * 3
                        if arr.size >= expected:
                            img = arr[:expected].reshape((h, w, 3)).copy()
                            now = time.monotonic()
                            with self.lock:
                                self.frame = img
                                self.frame_ts = now
                                self.frame_times.append(now)
                    finally:
                        buf.unmap(mapinfo)
        finally:
            self.rec_sink = None
            pipeline.set_state(Gst.State.NULL)
            self.pipeline = None

    def get_frame(self):
        if self.port <= 0:
            return None, "NO VIDEO (DISABLED)", 0.0
        with self.lock:
            now = time.monotonic()
            if self.frame is None or self.frame_ts is None or (now - self.frame_ts) > VIDEO_STALE_S:
                return None, f"NO VIDEO (UDP {self.port})", 0.0
            recent = [t for t in self.frame_times if now - t <= 2.0]
            fps = len(recent) / max(0.5, now - recent[0]) if len(recent) >= 2 else 0.0
            return self.frame.copy(), f"LIVE {fps:.0f} FPS (UDP {self.port})", fps

    def stop(self):
        self.running = False
        if self.pipeline is not None:
            try:
                from gi.repository import Gst
                self.pipeline.set_state(Gst.State.NULL)
            except Exception:
                pass
        t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout=0.8)
        self._thread = None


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
            threading.Thread(target=self._run_drone, args=(did,), daemon=True,
                             name=f"MavlinkD{did}").start()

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
            if now - last_hb_out >= 1.0:
                last_hb_out = now
                try:
                    with self.locks[did]:
                        conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                except Exception:
                    pass

            if was_link_ok and not drone.is_link_ok(now):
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
                        self.event_cb(f"D{did}_ERR",
                                      f"Ignoring unexpected sysid {src_sys} (expected {expected_sysid})")
                continue

            if msg_type == "STATUSTEXT":
                if src_comp in (1, MAV_COMP_ONBOARD_COMPUTER):
                    raw_text = msg.text if isinstance(msg.text, str) else msg.text.decode("utf-8", "replace")
                    handle_nidar_statustext(
                        drone, self.survivors, self.logger, self.event_cb,
                        self.on_first_takeoff, raw_text, severity=getattr(msg, "severity", None),
                    )
                continue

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
                    drone.hb_times.append(now)
                    drone.sysid = src_sys
                    drone.mode_num = int(msg.custom_mode)
                    drone.mode = ARDUPILOT_MODES.get(drone.mode_num, f"MODE_{drone.mode_num}")
                    new_armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                    if drone.armed is True and new_armed is False and drone.had_flight:
                        if drone.finished_at is None:
                            drone.finished_at = now
                        if drone.raw_state not in ("LANDED",):
                            drone.raw_state = "LANDED"
                    drone.armed = new_armed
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
                lat, lon = msg.lat / 1e7, msg.lon / 1e7
                rel_alt = msg.relative_alt / 1000.0
                vx, vy, vz = msg.vx / 100.0, msg.vy / 100.0, msg.vz / 100.0
                took_off_now = False
                with drone.lock:
                    drone.lat, drone.lon, drone.rel_alt_m = lat, lon, rel_alt
                    if drone.max_alt_m is None or rel_alt > drone.max_alt_m:
                        drone.max_alt_m = rel_alt
                    drone.vx, drone.vy, drone.vz = vx, vy, vz
                    drone.speed_h = math.hypot(vx, vy)
                    drone.climb_rate = -vz
                    if not drone.trail or geo_dist_m(drone.trail[-1], (lat, lon)) >= 0.5:
                        drone.trail.append((lat, lon))
                    if drone.armed and rel_alt > 1.0:
                        drone.had_flight = True
                        if drone.took_off_at is None:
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
                        bp = int(msg.battery_remaining)
                        drone.battery_pct = bp
                        if drone.min_battery_pct is None or bp < drone.min_battery_pct:
                            drone.min_battery_pct = bp
                    if msg.voltage_battery != 65535:
                        drone.battery_v = msg.voltage_battery / 1000.0
                    if msg.current_battery != -1:
                        drone.battery_a = msg.current_battery / 100.0
                changed = True

            elif msg_type == "BATTERY_STATUS":
                with drone.lock:
                    if msg.battery_remaining >= 0:
                        bp = int(msg.battery_remaining)
                        drone.battery_pct = bp
                        if drone.min_battery_pct is None or bp < drone.min_battery_pct:
                            drone.min_battery_pct = bp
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
                cmd_id, result = int(msg.command), int(msg.result)
                rname = MAV_RESULT_NAMES.get(result, f"CODE_{result}")
                self.logger.log_message(f"D{did}_ACK", f"cmd={cmd_id} result={rname}",
                                        drone_id=did, raw_type="COMMAND_ACK")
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
        for msg_id, hz in ((30, 5), (33, 5), (24, 2), (1, 1), (42, 2), (74, 2), (242, 0.5)):
            try:
                with self.locks[did]:
                    conn.mav.command_long_send(
                        sysid, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                        msg_id, 1e6 / hz, 0, 0, 0, 0, 0,
                    )
            except Exception:
                pass

    def trigger_abort_rtl(self):
        with self._abort_lock:
            if self._abort_active:
                return
            self._abort_active = True
        for did in (1, 2):
            with self.drones[did].lock:
                self.drones[did].abort_triggered = True
        self.event_cb("ABORT", "ABORT ALL / RETURN HOME confirmed — sending RTL to both drones")
        self.logger.log_command("ABORT_RTL", 0, "CONFIRMED", "Operator confirmed ABORT ALL")
        for did in (1, 2):
            threading.Thread(target=self._abort_drone_worker, args=(did,), daemon=True,
                             name=f"AbortD{did}").start()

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
                        if drone.had_flight and drone.finished_at is None:
                            drone.finished_at = time.monotonic()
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
                    self.event_cb(f"D{did}_ERR", f"ABORT FAILED after {ABORT_MAX_RETRIES} attempts")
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
            return

        if not rclpy.ok():
            rclpy.init(args=None)
        node = RosNode("nidar_control_centre")
        for did, ns, model in ((1, "drone1", "rescue_0"), (2, "drone2", "rescue_1")):
            node.create_subscription(RosString, f"/swarm/{ns}/state",
                                     lambda m, d=did: self._on_swarm_json(d, m), 10)
            node.create_subscription(RosImage, f"/{model}/camera/image_raw",
                                     lambda m, d=did: self._on_ros_image(d, m), QOS_SENSOR)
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
        fr_kn = math.radians(1.0) * EARTH_R
        fr_ke = fr_kn * math.cos(math.radians(ROS_ORIGIN_LAT))
        pos = data.get("position", {})
        spd = data.get("speed", {})
        bat = data.get("hardware", {}).get("battery", {})
        msn = data.get("mission", {})
        took_off_now = False
        with drone.lock:
            drone.last_heartbeat = now
            drone.hb_times.append(now)
            drone.sysid = did
            if pos.get("north_m") is not None and pos.get("east_m") is not None:
                drone.lat = ROS_ORIGIN_LAT + float(pos["north_m"]) / fr_kn
                drone.lon = ROS_ORIGIN_LON + float(pos["east_m"]) / fr_ke
                drone.rel_alt_m = float(pos.get("altitude_m", -pos.get("down_m", 0.0)))
                drone.trail.append((drone.lat, drone.lon))
            if spd.get("horizontal_mps") is not None:
                drone.speed_h = float(spd["horizontal_mps"])
            if spd.get("vertical_mps") is not None:
                drone.climb_rate = float(spd["vertical_mps"])
            if data.get("armed") is not None:
                drone.armed = (data["armed"] == 2)
            if bat.get("soc_pct") is not None:
                drone.battery_pct = int(round(float(bat["soc_pct"])))
            if msn.get("route_index") is not None:
                drone.current_wp = int(msn["route_index"])
            if msn.get("deliveries") is not None:
                drone.kits_dropped = int(msn["deliveries"])
            if msn.get("phase"):
                drone.raw_state = str(msn["phase"])
            if drone.armed and (drone.rel_alt_m or 0.0) > 1.0:
                drone.had_flight = True
                if drone.took_off_at is None:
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
                return None, "NO VIDEO (ROS)", 0.0
            return img.copy(), "LIVE (ROS)", 0.0

    def trigger_abort_rtl(self):
        self.event_cb("ABORT", "ABORT ALL is only wired to MAVLink RTL in --source mavlink mode")

    def stop(self):
        self.running = False


# ---------------------------------------------------------------------------
# UI Widgets
# ---------------------------------------------------------------------------
class TimerBarWidget(QWidget):
    """30-minute progress bar with visible 15m bonus and 30m limit ticks."""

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
        p.setPen(QPen(QColor("#f59e0b"), 2))
        p.drawLine(w // 2, 0, w // 2, h)
        p.setPen(QPen(QColor("#ef4444"), 2))
        p.drawLine(w - 1, 0, w - 1, h)
        p.setPen(QPen(QColor("#334155"), 1))
        p.drawRect(0, 0, w - 1, h - 1)


class VideoDisplayWidget(QWidget):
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
            p.setFont(QFont("DejaVu Sans", 14, QFont.Bold))
            p.drawText(self.rect(), Qt.AlignCenter, "NO VIDEO")
            p.setPen(QColor("#475569"))
            p.setFont(QFont("DejaVu Sans Mono", 11))
            p.drawText(self.rect().adjusted(0, 36, 0, 0), Qt.AlignCenter,
                       f"DRONE {self.drone_id}  |  {self.status_text}")


class TacticalMapWidget(QWidget):
    """Large map with plan boundary, organiser KML boundary, areas, routes,
    drones, home markers, and colour-coded survivors (FOUND/ASSIGNED/DELIVERED)."""

    def __init__(self, drones: dict, plans: dict, survivors: SurvivorRegistry, parent=None):
        super().__init__(parent)
        self.drones = drones
        self.plans = plans
        self.survivors = survivors
        self.org_boundary = None  # loaded via LOAD BOUNDARY (read-only)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMinimumSize(420, 360)

    def _collect_bounds(self):
        pts = []
        if self.org_boundary:
            pts.extend(self.org_boundary)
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

        fr = LocalFrame(sum(x[0] for x in pts) / len(pts), sum(x[1] for x in pts) / len(pts))
        ne_pts = [fr.ne(lat, lon) for lat, lon in pts]
        min_n, max_n = min(x[0] for x in ne_pts), max(x[0] for x in ne_pts)
        min_e, max_e = min(x[1] for x in ne_pts), max(x[1] for x in ne_pts)
        span_n, span_e = max(max_n - min_n, 40.0), max(max_e - min_e, 40.0)
        pad = 44.0
        scale = min((w - 2 * pad) / span_e, (h - 2 * pad) / span_n)
        cx_ne, cy_ne = (min_e + max_e) / 2.0, (min_n + max_n) / 2.0

        def to_px(lat, lon):
            n, e = fr.ne(lat, lon)
            return QPointF(w / 2.0 + (e - cx_ne) * scale, h / 2.0 - (n - cy_ne) * scale)

        # 1. Drone areas
        area_colors = {
            1: (QColor(14, 165, 233, 36), QColor(56, 189, 248, 120)),
            2: (QColor(16, 185, 129, 36), QColor(52, 211, 153, 120)),
        }
        for did in (1, 2):
            plan = self.plans.get(did)
            if plan and len(plan.area_poly) >= 3:
                fill_c, edge_c = area_colors[did]
                p.setBrush(QBrush(fill_c))
                p.setPen(QPen(edge_c, 1, Qt.DashLine))
                p.drawPolygon(QPolygonF([to_px(lat, lon) for lat, lon in plan.area_poly]))

        # 2. Plan boundary
        for did in (1, 2):
            plan = self.plans.get(did)
            if plan and len(plan.boundary) >= 3:
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor("#f59e0b"), 2))
                p.drawPolygon(QPolygonF([to_px(lat, lon) for lat, lon in plan.boundary]))
                break

        # 3. Organiser KML boundary overlay (dashed magenta)
        if self.org_boundary and len(self.org_boundary) >= 3:
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor("#e879f9"), 2.5, Qt.DashLine))
            p.drawPolygon(QPolygonF([to_px(lat, lon) for lat, lon in self.org_boundary]))

        # 4. Planned routes
        route_colors = {1: QColor(56, 189, 248, 190), 2: QColor(52, 211, 153, 190)}
        for did in (1, 2):
            plan = self.plans.get(did)
            if plan and len(plan.waypoints) >= 2:
                p.setPen(QPen(route_colors[did], 1.5))
                for a, b in zip(plan.waypoints, plan.waypoints[1:]):
                    p.drawLine(to_px(a[0], a[1]), to_px(b[0], b[1]))

        # 5. Home markers (H1 left, H2 right so 3m spacing stays readable)
        for did in (1, 2):
            snap = self.drones[did].snapshot()
            plan = self.plans.get(did)
            h_pt = None
            if snap["home_lat"] is not None and snap["home_lon"] is not None:
                h_pt = (snap["home_lat"], snap["home_lon"])
            elif plan and plan.home:
                h_pt = plan.home
            if h_pt:
                hp = to_px(*h_pt)
                p.setBrush(QBrush(QColor("#22c55e")))
                p.setPen(QPen(QColor("#052e16"), 1))
                p.drawRect(int(hp.x() - 5), int(hp.y() - 5), 10, 10)
                p.setPen(QColor("#86efac"))
                p.setFont(QFont("DejaVu Sans Mono", 11, QFont.Bold))
                ox = -22 if did == 1 else 7
                p.drawText(int(hp.x() + ox), int(hp.y() + 4), f"H{did}")

        # 6. Colour-coded survivors (FOUND=amber, ASSIGNED=cyan, DELIVERED=green, dup=red dashed ring)
        for s in self.survivors.snapshot():
            sp = to_px(s["lat"], s["lon"])
            col = QColor(SURV_COLORS.get(s["status"], "#f59e0b"))
            is_dup = bool(s["dup_with"])
            p.setBrush(QBrush(col))
            p.setPen(QPen(QColor("#0f172a"), 1))
            p.drawEllipse(sp, 6.0, 6.0)
            if is_dup:
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor("#ef4444"), 1.6, Qt.DashLine))
                p.drawEllipse(sp, 9.5, 9.5)
            p.setPen(col)
            p.setFont(QFont("DejaVu Sans Mono", 11, QFont.Bold))
            p.drawText(int(sp.x() + 9), int(sp.y() - 4), s["label"] + ("?" if is_dup else ""))

        # 7. Drones & trails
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
                if snap["heading_deg"] is not None:
                    rad = math.radians(snap["heading_deg"])
                    p.setPen(QPen(col, 2.5))
                    p.drawLine(dp, QPointF(dp.x() + 18 * math.sin(rad), dp.y() - 18 * math.cos(rad)))
                p.setBrush(QBrush(col if snap["armed"] else QColor("#1e293b")))
                p.setPen(QPen(col, 2))
                p.drawEllipse(dp, 7.0, 7.0)
                p.setFont(QFont("DejaVu Sans Mono", 11, QFont.Bold))
                p.setPen(col)
                p.drawText(int(dp.x() + 10), int(dp.y() + 4), f"D{did}" if ok else f"D{did} (NO LINK)")

        # 8. Scale bar, North arrow, Legend
        raw_m = 90.0 / max(scale, 1e-6)
        nice_m = next((c for c in (10, 20, 25, 50, 100, 200, 500, 1000) if c >= raw_m * 0.6), 1000)
        bx, by = 18, h - 18
        p.setPen(QPen(QColor("#e2e8f0"), 2))
        p.drawLine(bx, by, int(bx + nice_m * scale), by)
        p.drawLine(bx, by - 4, bx, by + 4)
        p.drawLine(int(bx + nice_m * scale), by - 4, int(bx + nice_m * scale), by + 4)
        p.setFont(QFont("DejaVu Sans Mono", 11))
        p.drawText(bx, by - 7, f"{nice_m} m")

        nx, ny = w - 24, 48
        p.setPen(QPen(QColor("#38bdf8"), 2))
        p.drawLine(nx, ny, nx, ny - 20)
        p.drawLine(nx, ny - 20, nx - 5, ny - 13)
        p.drawLine(nx, ny - 20, nx + 5, ny - 13)
        p.drawText(nx - 4, ny - 24, "N")

        legend = [
            ("#f59e0b", "■ Plan"),
            ("#e879f9", "┄ KML"),
            ("#38bdf8", "━ D1"),
            ("#34d399", "━ D2"),
            ("#f59e0b", "● Found"),
            ("#38bdf8", "● Assigned"),
            ("#10b981", "● Delivered"),
            ("#ef4444", "◌ Dup?"),
        ]
        lx = 12
        p.setFont(QFont("DejaVu Sans Mono", 11, QFont.Bold))
        for hex_c, txt in legend:
            p.setPen(QColor(hex_c))
            p.drawText(lx, 17, txt)
            lx += p.fontMetrics().horizontalAdvance(txt) + 10


def reconcile_kits(drone_id: int, snap: dict, surv_rows: list, kit_events: list):
    """Single source of truth for kit count and kit list for one drone.

    Combines repeated status k= (snap['kits_dropped']), DELIVERED survivor
    statuses, and live KIT <done> S<sid> events. Never invents a missing time.
    """
    delivered_rows = [
        r for r in surv_rows
        if r.get("drone_id") == drone_id and r.get("status") == "DELIVERED" and not r.get("served_by")
    ]
    delivered_rows.sort(key=lambda r: (r.get("remote_id") is None, r.get("remote_id") or 0, r.get("uid") or 0))

    live_by_rid = {}
    extra_live = []
    for ev in kit_events:
        if ev.get("drone_id") != drone_id or ev.get("shared"):
            continue
        rid = ev.get("remote_id")
        if rid is not None:
            live_by_rid[rid] = ev
        else:
            extra_live.append(ev)

    entries = []
    seen_rids = set()
    for r in delivered_rows:
        rid = r.get("remote_id")
        ev = live_by_rid.get(rid) if rid is not None else None
        if rid is not None:
            seen_rids.add(rid)
        if ev is not None:
            entries.append({
                "drone_id": drone_id,
                "label": r["label"],
                "remote_id": rid,
                "kit_num": ev.get("kit_num"),
                "ts_utc": ev.get("ts_utc"),
                "time_text": ev.get("ts_utc") or "time not received",
            })
        else:
            entries.append({
                "drone_id": drone_id,
                "label": r["label"],
                "remote_id": rid,
                "kit_num": r.get("kit_num"),
                "ts_utc": None,
                "time_text": "time not received",
            })

    for rid, ev in sorted(live_by_rid.items()):
        if rid not in seen_rids:
            entries.append({
                "drone_id": drone_id,
                "label": ev.get("label") or f"D{drone_id}-S{rid}",
                "remote_id": rid,
                "kit_num": ev.get("kit_num"),
                "ts_utc": ev.get("ts_utc"),
                "time_text": ev.get("ts_utc") or "time not received",
            })
    for ev in extra_live:
        entries.append({
            "drone_id": drone_id,
            "label": ev.get("label") or f"D{drone_id} kit",
            "remote_id": None,
            "kit_num": ev.get("kit_num"),
            "ts_utc": ev.get("ts_utc"),
            "time_text": ev.get("ts_utc") or "time not received",
        })

    for ev in kit_events:                 # kits for people that the other drone found
        if ev.get("shared") and ev.get("drone_id") == drone_id:
            entries.append({
                "drone_id": drone_id,
                "label": ev["label"],
                "remote_id": ev["remote_id"],
                "kit_num": ev.get("kit_num"),
                "ts_utc": ev.get("ts_utc"),
                "time_text": ev.get("ts_utc") or "time not received",
            })

    status_k = snap.get("kits_dropped")
    if status_k is None and not entries:
        return None, []
    count = max(status_k or 0, len(entries))
    while len(entries) < count:
        entries.append({
            "drone_id": drone_id,
            "label": f"D{drone_id} (survivor ID not received)",
            "remote_id": None,
            "kit_num": None,
            "ts_utc": None,
            "time_text": "time not received",
        })
    return count, entries


class DroneTelemetryPanel(QFrame):
    """Telemetry + health panel for one drone (no Hover Thr, no fake values)."""

    def __init__(self, drone_id: int, accent_hex: str, parent=None):
        super().__init__(parent)
        self.drone_id = drone_id
        self.accent_hex = accent_hex
        self.setObjectName("DronePanel")
        self.setStyleSheet("""
            QFrame#DronePanel {
                background-color: #111827;
                border: 1px solid #1f2937;
                border-radius: 6px;
            }
        """)

        vbox = QVBoxLayout(self)
        vbox.setContentsMargins(10, 7, 10, 7)
        vbox.setSpacing(3)

        hdr = QHBoxLayout()
        lbl_t = QLabel(f"DRONE {drone_id}")
        lbl_t.setStyleSheet(f"color: {accent_hex}; font-weight: bold; font-size: 13px;")
        hdr.addWidget(lbl_t)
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
            ("status", "Status:"),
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
            ("kits", "Kits Dropped:"),
            ("h_link", "Link Health:"),
            ("h_cam", "Cam Health:"),
            ("h_det", "Detector:"),
        ]
        for r, (key, label_text) in enumerate(rows):
            kl = QLabel(label_text)
            kl.setStyleSheet("color: #64748b; font-size: 10px; font-weight: bold;")
            vl = QLabel("--")
            vl.setStyleSheet("color: #94a3b8; font-size: 11px; font-family: 'DejaVu Sans Mono', monospace;")
            grid.addWidget(kl, r, 0)
            grid.addWidget(vl, r, 1)
            self.fields[key] = vl
        grid.setColumnStretch(1, 1)
        vbox.addLayout(grid)
        vbox.addStretch(1)

    def _set(self, key: str, text: str, color: str):
        lbl = self.fields[key]
        lbl.setText(text)
        lbl.setStyleSheet(
            f"color: {color}; font-size: 11px; font-family: 'DejaVu Sans Mono', monospace; font-weight: bold;"
        )

    def update_from_snapshot(self, snap: dict, plan: SearchPlan = None, kit_count=None):
        link_ok = snap["link_ok"]
        never_seen = snap["link_age_s"] is None

        if link_ok:
            self.lbl_link.setText(f"LINK OK (ID {snap['sysid']})")
            self.lbl_link.setStyleSheet(
                "background-color: #064e3b; color: #6ee7b7; font-weight: bold; "
                "font-size: 11px; padding: 2px 8px; border-radius: 4px;"
            )
            val_col, hi_col = "#e2e8f0", self.accent_hex
        elif never_seen:
            self.lbl_link.setText("NO LINK")
            self.lbl_link.setStyleSheet(
                "background-color: #7f1d1d; color: #fecaca; font-weight: bold; "
                "font-size: 11px; padding: 2px 8px; border-radius: 4px;"
            )
            val_col = hi_col = "#64748b"
        else:
            self.lbl_link.setText(f"NO LINK ({snap['link_age_s']:.0f}s)")
            self.lbl_link.setStyleSheet(
                "background-color: #b91c1c; color: #ffffff; font-weight: bold; "
                "font-size: 11px; padding: 2px 8px; border-radius: 4px;"
            )
            val_col = hi_col = "#64748b"

        ms = snap["mission_status"]
        ms_col = val_col
        if link_ok and ms:
            ms_col = {
                "READY": "#94a3b8",
                "SEARCHING": "#38bdf8",
                "DELIVERING": "#f59e0b",
                "RETURNING": "#a78bfa",
                "LANDED": "#10b981",
                "ABORTED": "#ef4444",
            }.get(ms, hi_col)
        self._set("status", ms if ms else "--", ms_col)
        self._set("mode", snap["mode"] if snap["mode"] is not None else "--", hi_col)

        if snap["armed"] is None:
            self._set("armed", "--", val_col)
        elif snap["armed"]:
            self._set("armed", "ARMED", "#f59e0b" if link_ok else "#64748b")
        else:
            self._set("armed", "DISARMED", "#10b981" if link_ok else "#64748b")

        if snap["lat"] is not None and snap["lon"] is not None:
            self._set("pos", f"{snap['lat']:.6f}, {snap['lon']:.6f}", val_col)
        else:
            self._set("pos", "--", val_col)

        self._set("height", fmt_num(snap["rel_alt_m"], ".1f", " m"), val_col)
        if snap["speed_h"] is not None:
            climb = fmt_num(snap["climb_rate"], "+.1f", " m/s") if snap["climb_rate"] is not None else "--"
            self._set("speed", f"{snap['speed_h']:.1f} m/s ({climb})", val_col)
        else:
            self._set("speed", "--", val_col)

        bp = []
        if snap["battery_pct"] is not None:
            bp.append(f"{snap['battery_pct']}%")
        if snap["battery_v"] is not None:
            bp.append(f"{snap['battery_v']:.1f}V")
        if snap["battery_a"] is not None:
            bp.append(f"{snap['battery_a']:.1f}A")
        bcol = val_col
        if link_ok and snap["battery_pct"] is not None:
            bcol = "#ef4444" if snap["battery_pct"] < 25 else ("#f59e0b" if snap["battery_pct"] < 45 else "#10b981")
        self._set("battery", " | ".join(bp) if bp else "--", bcol)

        self._set("gps_fix", snap["gps_fix"] if snap["gps_fix"] is not None else "--", val_col)
        self._set("sats", str(snap["satellites"]) if snap["satellites"] is not None else "--", val_col)

        if snap["current_wp"] is not None:
            tot = plan.total_items if plan else None
            self._set("wp", f"{snap['current_wp']} / {tot}" if tot else str(snap["current_wp"]), val_col)
        else:
            self._set("wp", "--", val_col)

        self._set("plan_ok", "OK" if snap["plan_ok"] is True else ("FAIL" if snap["plan_ok"] is False else "--"),
                  ("#10b981" if snap["plan_ok"] else "#ef4444") if (link_ok and snap["plan_ok"] is not None) else val_col)
        self._set("bays", "YES" if snap["bays_closed"] is True else ("REFUSED" if snap["bays_closed"] is False else "--"),
                  ("#10b981" if snap["bays_closed"] else "#ef4444") if (link_ok and snap["bays_closed"] is not None) else val_col)

        effective_kits = kit_count if kit_count is not None else snap["kits_dropped"]
        if effective_kits is not None:
            kp = f" / {snap['kits_planned']}" if snap["kits_planned"] is not None else ""
            self._set("kits", f"{effective_kits}{kp}", hi_col)
        else:
            self._set("kits", "--", val_col)

        # Health: Link quality
        q = snap["link_quality_pct"]
        if q is None:
            self._set("h_link", "--", val_col)
        elif not link_ok:
            self._set("h_link", f"LOST ({snap['link_age_s']:.0f}s)", "#ef4444")
        elif q >= 80:
            self._set("h_link", f"GOOD ({q}%)", "#10b981")
        elif q >= 50:
            self._set("h_link", f"FAIR ({q}%)", "#f59e0b")
        else:
            self._set("h_link", f"POOR ({q}%)", "#ef4444")

        # Health: Camera (from Jetson ST fps + NO CAMERA PICTURES alert)
        fps = snap["cam_fps"]
        if snap["camera_alert"] and link_ok:
            self._set("h_cam", "NO FRAMES", "#ef4444")
        elif fps is None:
            self._set("h_cam", "--", val_col)
        elif fps <= 0.0:
            self._set("h_cam", "0.0 fps (NO CAM)" if ms == "SEARCHING" else "IDLE (0.0 fps)",
                      "#ef4444" if (link_ok and ms == "SEARCHING") else val_col)
        elif fps < 2.0:
            self._set("h_cam", f"LOW ({fps:.1f} fps)", "#f59e0b" if link_ok else "#64748b")
        else:
            self._set("h_cam", f"OK ({fps:.1f} fps)", "#10b981" if link_ok else "#64748b")

        # Health: Detector / Onboard process (freshness of repeated 5 s ST message)
        da = snap["detector_age_s"]
        if da is None:
            self._set("h_det", "--", val_col)
        elif da <= DETECTOR_STALE_S:
            self._set("h_det", f"OK ({da:.0f}s ago)", "#10b981" if link_ok else "#64748b")
        else:
            self._set("h_det", f"STALE ({da:.0f}s)", "#ef4444" if link_ok else "#64748b")


class FinalReportDialog(QDialog):
    def __init__(self, report_text: str, report_path: Path, parent=None):
        super().__init__(parent)
        self.setWindowTitle("NIDAR Final Mission Report")
        self.resize(740, 520)
        self.setStyleSheet("background-color: #0b101b; color: #e2e8f0;")
        lay = QVBoxLayout(self)
        hdr = QLabel(f"FINAL MISSION REPORT  —  saved to {report_path}")
        hdr.setStyleSheet("color: #34d399; font-weight: bold; font-size: 12px;")
        lay.addWidget(hdr)
        txt = QTextEdit()
        txt.setReadOnly(True)
        txt.setFont(QFont("DejaVu Sans Mono", 10))
        txt.setStyleSheet("background-color: #090d16; color: #e2e8f0; border: 1px solid #1f2937;")
        txt.setPlainText(report_text)
        lay.addWidget(txt)
        btn = QPushButton("CLOSE")
        btn.setStyleSheet("background-color: #1e293b; color: #e2e8f0; padding: 6px 16px; font-weight: bold;")
        btn.clicked.connect(self.accept)
        lay.addWidget(btn, alignment=Qt.AlignRight)


# ---------------------------------------------------------------------------
# Main Control Centre Window
# ---------------------------------------------------------------------------
class ControlCentreWindow(QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.setWindowTitle("NIDAR RescueSwarm // Control Centre (Rule 8.14)")
        self.resize(1480, 900)
        self.setMinimumSize(1024, 680)

        self.drones = {1: DroneTelemetry(1, 1), 2: DroneTelemetry(2, 2)}
        self.survivors = SurvivorRegistry(DUP_RADIUS_M)
        self.plans = {1: None, 2: None}
        self.first_takeoff_monotonic = None
        self.final_report_shown = False
        self.final_report_path = None
        self.final_report_dialog = None
        self._event_queue = collections.deque(maxlen=500)
        self._event_lock = threading.Lock()

        self.logger = SessionLogger(args.log_dir, {
            "source": args.source,
            "drone1": args.drone1,
            "drone2": args.drone2,
            "plan1": args.plan1,
            "plan2": args.plan2,
            "video1": args.video1,
            "video2": args.video2,
        })

        self._load_plans()
        self._init_ui()

        self.video_readers = {}
        if args.source == "mavlink":
            for did, port in ((1, args.video1), (2, args.video2)):
                r = UdpVideoReader(did, port)
                r.start()
                self.video_readers[did] = r

        if args.source == "mavlink":
            self.backend = MavlinkBackend(
                self.drones, {1: args.drone1, 2: args.drone2},
                self.survivors, self.logger, self._post_event, self._on_first_takeoff,
            )
        else:
            self.backend = RosBackend(
                self.drones, self.survivors, self.logger, self._post_event, self._on_first_takeoff,
            )
        self.backend.start()

        self._post_event("SYSTEM", f"Source: {args.source} | Logs: {self.logger.dir}")
        self.logger.log_message("SYSTEM", f"Control Centre started (source={args.source})")

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh_gui)
        self.timer.start(100)

        if args.fullscreen:
            self.showFullScreen()

    def _post_event(self, source: str, message: str):
        if is_hidden_statustext(message):
            return
        with self._event_lock:
            self._event_queue.append((datetime.now().strftime("%H:%M:%S"), source, message))

    def _on_first_takeoff(self, mono_t: float, drone_id: int):
        if self.first_takeoff_monotonic is None:
            self.first_takeoff_monotonic = mono_t
            self._post_event("TIMER", f"Mission timer started (first take-off: D{drone_id})")
            self.logger.log_message("TIMER", f"First take-off by D{drone_id}", drone_id=drone_id)
        elif mono_t < self.first_takeoff_monotonic - 1.5:
            # Synchronize backwards when opening late or recovering from link loss
            self.first_takeoff_monotonic = mono_t
            elapsed = max(0, int(time.monotonic() - mono_t))
            self._post_event("TIMER", f"Timer synced from D{drone_id}: {fmt_hms(elapsed)}")

    def _load_plans(self):
        for did, raw_path in ((1, self.args.plan1), (2, self.args.plan2)):
            if not raw_path:
                continue
            p = os.path.expanduser(raw_path)
            if not os.path.isfile(p):
                self._post_event(f"PLAN_D{did}", f"Plan file not found: {p}")
                continue
            try:
                plan = SearchPlan(p, did)
                self.plans[did] = plan
                self._post_event(f"PLAN_D{did}",
                                 f"Loaded {os.path.basename(p)} ({len(plan.waypoints)} wps, {len(plan.boundary)} corners)")
            except Exception as e:
                self._post_event(f"PLAN_D{did}_ERR", f"Failed to load {p}: {e}")

    def load_boundary_file(self, path: str):
        """Loads an organiser KML/KMZ/TXT boundary (read-only) and checks both plans."""
        pts = read_boundary_file(path)
        self.map_widget.org_boundary = pts
        c1 = check_plan_against_boundary(self.plans[1], pts)
        c2 = check_plan_against_boundary(self.plans[2], pts)
        ok_all = c1["ok"] and c2["ok"]
        summary = f"BOUNDARY {'MATCH' if ok_all else 'MISMATCH'} (D1: {c1['detail']} | D2: {c2['detail']})"
        self.lbl_boundary.setText(f"KML: {'MATCH' if ok_all else 'MISMATCH'}")
        self.lbl_boundary.setToolTip(summary)
        self.lbl_boundary.setStyleSheet(
            f"background-color: {'#064e3b' if ok_all else '#7f1d1d'}; "
            f"color: {'#6ee7b7' if ok_all else '#fecaca'}; "
            "border-radius: 4px; padding: 4px 8px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 10px; font-weight: bold;"
        )
        self._post_event("BOUNDARY" if ok_all else "BOUNDARY_ERR", f"{os.path.basename(path)} -> {summary}")
        self.logger.log_message("BOUNDARY", f"{path}: {summary}")
        self.map_widget.update()
        return ok_all, c1, c2

    def _on_load_boundary_clicked(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Load Organiser Boundary (Read-Only)", os.path.expanduser("~/sim_test"),
            "Boundary Files (*.kml *.kmz *.txt);;All Files (*)"
        )
        if not path:
            return
        try:
            ok_all, c1, c2 = self.load_boundary_file(path)
            msg = f"Organiser boundary: {os.path.basename(path)}\n\nDrone 1 plan: {c1['detail']}\nDrone 2 plan: {c2['detail']}"
            if ok_all:
                QMessageBox.information(self, "Boundary Check: MATCH", msg)
            else:
                QMessageBox.warning(self, "Boundary Check: MISMATCH", msg)
        except Exception as e:
            QMessageBox.critical(self, "Boundary Load Failed", str(e))
            self._post_event("BOUNDARY_ERR", f"Load failed: {e}")

    def _init_ui(self):
        self.setStyleSheet("""
            QMainWindow { background-color: #0b101b; }
            QLabel { color: #e2e8f0; font-family: 'DejaVu Sans', 'Ubuntu', sans-serif; }
            QTableWidget {
                background-color: #090d16; color: #e2e8f0; gridline-color: #1f2937;
                border: 1px solid #1f2937; font-family: 'DejaVu Sans Mono', monospace; font-size: 11px;
            }
            QHeaderView::section {
                background-color: #151c28; color: #38bdf8; padding: 4px 6px;
                font-weight: bold; font-size: 10px; border: 1px solid #1f2937;
            }
            QTextEdit {
                background-color: #090d16; color: #cbd5e1; border: 1px solid #1f2937;
                font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;
            }
        """)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(6)

        # ---- 1. TOP HEADER BAR
        hdr = QFrame()
        hdr.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        h_lay = QHBoxLayout(hdr)
        h_lay.setContentsMargins(10, 6, 10, 6)
        h_lay.setSpacing(8)

        lbl_app = QLabel("NIDAR CONTROL CENTRE")
        lbl_app.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 13px;")
        h_lay.addWidget(lbl_app)

        self.lbl_mission_word = self._make_kpi_pill("STATUS: --")
        self.lbl_search_pct = self._make_kpi_pill("SEARCH: --")
        self.lbl_surv_cnt = self._make_kpi_pill("SURVIVORS: --")
        self.lbl_kits_cnt = self._make_kpi_pill("KITS: --")
        h_lay.addWidget(self.lbl_mission_word)
        h_lay.addWidget(self.lbl_search_pct)
        h_lay.addWidget(self.lbl_surv_cnt)
        h_lay.addWidget(self.lbl_kits_cnt)

        timer_box = QVBoxLayout()
        timer_box.setSpacing(2)
        self.lbl_timer = QLabel("TIMER: --:--:--  (15m | 30m)")
        self.lbl_timer.setStyleSheet(
            "color: #f8fafc; font-family: 'DejaVu Sans Mono', monospace; font-weight: bold; font-size: 11px;"
        )
        self.prog_timer = TimerBarWidget()
        timer_box.addWidget(self.lbl_timer)
        timer_box.addWidget(self.prog_timer)
        h_lay.addLayout(timer_box)

        h_lay.addStretch(1)

        # Read-only KML boundary loader (NOT a flight command)
        self.lbl_boundary = QLabel("KML: --")
        self.lbl_boundary.setStyleSheet(
            "background-color: #1e293b; color: #94a3b8; border-radius: 4px; padding: 4px 8px; "
            "font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;"
        )
        h_lay.addWidget(self.lbl_boundary)
        btn_boundary = QPushButton("LOAD BOUNDARY")
        btn_boundary.setStyleSheet(
            "QPushButton { background-color: #1e293b; color: #e879f9; border: 1px solid #a21caf; "
            "border-radius: 5px; padding: 6px 10px; font-weight: bold; font-size: 11px; }"
            "QPushButton:hover { background-color: #3b0764; }"
        )
        btn_boundary.clicked.connect(self._on_load_boundary_clicked)
        h_lay.addWidget(btn_boundary)

        self.lbl_abort_status = QLabel("ABORT: READY")
        self.lbl_abort_status.setStyleSheet(
            "color: #94a3b8; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px;"
        )
        h_lay.addWidget(self.lbl_abort_status)

        # THE ONLY FLIGHT COMMAND BUTTON
        self.btn_abort = QPushButton("ABORT ALL / RETURN HOME")
        self.btn_abort.setStyleSheet("""
            QPushButton {
                background-color: #b91c1c; color: #ffffff; border: 2px solid #ef4444;
                border-radius: 5px; padding: 7px 14px; font-weight: bold; font-size: 11px;
            }
            QPushButton:hover { background-color: #dc2626; }
            QPushButton:pressed { background-color: #7f1d1d; }
        """)
        self.btn_abort.clicked.connect(self._on_abort_clicked)
        h_lay.addWidget(self.btn_abort)
        root.addWidget(hdr)

        # ---- 2. MIDDLE: Large Map (left) | Videos + Telemetry/Health (right)
        mid_split = QSplitter(Qt.Horizontal)

        map_box = QFrame()
        map_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        map_vbox = QVBoxLayout(map_box)
        map_vbox.setContentsMargins(6, 6, 6, 6)
        map_vbox.setSpacing(4)
        lbl_map = QLabel("SEARCH MAP (PLAN, ORGANISER KML, AREAS, ROUTES, DRONES, HOME, SURVIVORS)")
        lbl_map.setStyleSheet("color: #38bdf8; font-weight: bold; font-size: 10px;")
        map_vbox.addWidget(lbl_map)
        self.map_widget = TacticalMapWidget(self.drones, self.plans, self.survivors)
        map_vbox.addWidget(self.map_widget)
        mid_split.addWidget(map_box)

        right_split = QSplitter(Qt.Vertical)
        vid_box = QFrame()
        vid_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        vid_lay = QHBoxLayout(vid_box)
        vid_lay.setContentsMargins(6, 6, 6, 6)
        vid_lay.setSpacing(6)
        self.video_widgets, self.video_badges = {}, {}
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
        right_split.setStretchFactor(0, 40)
        right_split.setStretchFactor(1, 60)

        mid_split.addWidget(right_split)
        mid_split.setStretchFactor(0, 54)
        mid_split.setStretchFactor(1, 46)
        root.addWidget(mid_split, stretch=7)

        # ---- 3. BOTTOM: Unified Survivor List | Event Log
        bot_split = QSplitter(Qt.Horizontal)

        surv_box = QFrame()
        surv_box.setStyleSheet("background-color: #111827; border: 1px solid #1f2937; border-radius: 6px;")
        surv_vbox = QVBoxLayout(surv_box)
        surv_vbox.setContentsMargins(6, 6, 6, 6)
        lbl_surv = QLabel("SURVIVOR LIST (FULL COORDINATES — FOUND / ASSIGNED / DELIVERED — DUPS MARKED)")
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
        bot_split.setStretchFactor(0, 54)
        bot_split.setStretchFactor(1, 46)
        root.addWidget(bot_split, stretch=3)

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
            "border-radius: 4px; padding: 4px 8px; font-family: 'DejaVu Sans Mono', monospace; "
            "font-size: 11px; font-weight: bold;"
        )
        return lbl

    def _on_abort_clicked(self):
        reply = QMessageBox.warning(
            self, "Confirm ABORT ALL / RETURN HOME",
            "Send RETURN HOME (RTL) to BOTH Drone 1 and Drone 2 now?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if reply == QMessageBox.Yes:
            self.backend.trigger_abort_rtl()
        else:
            self.logger.log_command("ABORT_RTL", 0, "CANCELLED", "Operator cancelled dialog")

    def _generate_final_report(self, s1: dict, s2: dict, surv_rows: list, show_dialog: bool = True):
        now = time.monotonic()
        kit_events = self.survivors.kits_snapshot()
        d1_kits, d1_kit_entries = reconcile_kits(1, s1, surv_rows, kit_events)
        d2_kits, d2_kit_entries = reconcile_kits(2, s2, surv_rows, kit_events)
        kits_by_drone = {1: d1_kits or 0, 2: d2_kits or 0}
        all_kits = d1_kit_entries + d2_kit_entries
        end_candidates = [s["finished_at"] for s in (s1, s2) if s["finished_at"] is not None]
        end_t = max(end_candidates) if end_candidates else now
        total_s = max(0.0, end_t - self.first_takeoff_monotonic) if self.first_takeoff_monotonic else 0.0

        def drone_summary(did: int, snap: dict):
            ft = (snap["finished_at"] or now) - snap["took_off_at"] if snap["took_off_at"] else None
            return {
                "drone": f"D{did}",
                "status": snap["mission_status"],
                "flight_time_s": round(ft, 1) if ft is not None else None,
                "max_alt_m": round(snap["max_alt_m"], 1) if snap["max_alt_m"] is not None else None,
                "plan_ok": snap["plan_ok"],
                "bays_closed": snap["bays_closed"],
                "min_battery_pct": snap["min_battery_pct"],
                "kits_dropped": kits_by_drone[did],
                "survivors_listed": sum(1 for r in surv_rows if r["drone_id"] == did),
            }

        ds1, ds2 = drone_summary(1, s1), drone_summary(2, s2)
        report = {
            "generated_utc": utc_iso(),
            "total_time_s": round(total_s, 1),
            "within_15m_bonus": total_s <= 15 * 60,
            "within_30m_limit": total_s <= 30 * 60,
            "total_kits_dropped": len(all_kits),
            "drones": [ds1, ds2],
            "survivors": surv_rows,
            "kits_delivered": all_kits,
        }

        lines = [
            "=== NIDAR FINAL MISSION REPORT ===",
            f"Generated (UTC): {report['generated_utc']}",
            f"Total time (first take-off to last finish): {fmt_hms(total_s)}",
            f"15 min bonus: {'YES' if report['within_15m_bonus'] else 'NO'} | "
            f"30 min limit: {'OK' if report['within_30m_limit'] else 'EXCEEDED'}",
            "",
            "--- PER-DRONE SUMMARY ---",
        ]
        for ds in (ds1, ds2):
            ft_str = fmt_hms(ds["flight_time_s"]) if ds["flight_time_s"] is not None else "--"
            lines.append(
                f"{ds['drone']}: status={ds['status'] or '--'}, flight={ft_str}, "
                f"max_alt={fmt_num(ds['max_alt_m'], '.1f', ' m')}, "
                f"min_batt={fmt_num(ds['min_battery_pct'], 'd', '%')}, "
                f"survivors={ds['survivors_listed']}, kits={ds['kits_dropped']}"
            )
        lines += ["", f"--- SURVIVORS: {people_text(surv_rows)} ---"]
        for r in surv_rows:
            dup = f"  [DUP? {', '.join(r['dup_with'])}]" if r["dup_with"] else ""
            lines.append(f"  {r['label']:6s}  {r['lat']:.6f}, {r['lon']:.6f}  {r['drone']}  {r['status']}{dup}")
        lines += ["", f"--- KITS DELIVERED ({len(all_kits)}) ---"]
        for k in all_kits:
            ktag = f"D{k['drone_id']} kit #{k['kit_num']}" if k.get("kit_num") is not None else f"D{k['drone_id']} kit"
            lines.append(f"  {ktag} -> {k['label']} ({k['time_text']})")
        report_text = "\n".join(lines) + "\n"

        path = self.logger.save_final_report(report, report_text)
        self.final_report_path = path
        self.final_report_shown = True
        self._post_event("REPORT", f"Final report saved to {path}")
        self.logger.log_message("REPORT", f"Final report saved to {path}")

        if show_dialog:
            dlg = FinalReportDialog(report_text, path, self)
            self.final_report_dialog = dlg
            dlg.show()
        return report, report_text, path

    def _fleet_status_word(self, s1: dict, s2: dict):
        statuses = [s["mission_status"] for s in (s1, s2) if s["mission_status"]]
        if not statuses:
            return "--"
        if "ABORTED" in statuses:
            return "ABORTED"
        if "DELIVERING" in statuses:
            return "DELIVERING"
        if "SEARCHING" in statuses:
            return "SEARCHING"
        if "RETURNING" in statuses:
            return "RETURNING"
        if all(x == "LANDED" for x in statuses):
            return "LANDED"
        return "READY"

    def _refresh_gui(self):
        with self._event_lock:
            pending = list(self._event_queue)
            self._event_queue.clear()
        for ts, src, msg in pending:
            col = "#cbd5e1"
            if "ERR" in src or "ALERT" in src or "ABORT" in src:
                col = "#f87171"
            elif "DUP" in src:
                col = "#fbbf24"
            elif "NIDAR" in src or "SURVIVOR" in src or "KIT" in src or "REPORT" in src:
                col = "#34d399"
            elif "PLAN" in src or "TIMER" in src or "BOUNDARY" in src:
                col = "#38bdf8"
            self.txt_log.append(
                f"<span style='color:#64748b;'>[{ts}]</span> "
                f"<span style='color:{col}; font-weight:bold;'>[{src}]</span> {msg}"
            )

        s1 = self.drones[1].snapshot()
        s2 = self.drones[2].snapshot()
        surv_rows = self.survivors.snapshot()
        kit_events = self.survivors.kits_snapshot()
        d1_kits, _ = reconcile_kits(1, s1, surv_rows, kit_events)
        d2_kits, _ = reconcile_kits(2, s2, surv_rows, kit_events)
        self.tel_panels[1].update_from_snapshot(s1, self.plans[1], kit_count=d1_kits)
        self.tel_panels[2].update_from_snapshot(s2, self.plans[2], kit_count=d2_kits)

        for did in (1, 2):
            if self.args.source == "mavlink":
                img, st, _ = self.video_readers[did].get_frame()
            else:
                img, st, _ = self.backend.get_frame(did)
            self.video_widgets[did].set_frame(img, st)
            self.video_badges[did].setText(f"D{did} VIDEO: {st}")
            self.video_badges[did].setStyleSheet(
                "color: #10b981; font-size: 10px; font-weight: bold;"
                if img is not None else "color: #94a3b8; font-size: 10px; font-weight: bold;"
            )

        fw = self._fleet_status_word(s1, s2)
        self.lbl_mission_word.setText(f"STATUS: {fw}")

        num_w = den_w = 0.0
        for did, snap in ((1, s1), (2, s2)):
            plan = self.plans[did]
            if plan and plan.wp_seqs:
                pct = plan.progress_pct(snap["current_wp"], snap["mission_status"],
                                        max_seq=snap.get("max_wp_seq"))
                if pct is not None:
                    num_w += pct * len(plan.wp_seqs)
                    den_w += len(plan.wp_seqs)
        self.lbl_search_pct.setText(f"SEARCH: {num_w / den_w:.0f}%" if den_w > 0 else "SEARCH: --")

        any_seen = (s1["link_age_s"] is not None) or (s2["link_age_s"] is not None)
        if surv_rows:
            dups = sum(1 for r in surv_rows if r["dup_with"])
            self.lbl_surv_cnt.setText(f"SURVIVORS: {people_text(surv_rows)}" + (f" ({dups} dup?)" if dups else ""))
        else:
            self.lbl_surv_cnt.setText("SURVIVORS: 0" if any_seen else "SURVIVORS: --")

        if d1_kits is not None or d2_kits is not None:
            self.lbl_kits_cnt.setText(f"KITS: {(d1_kits or 0) + (d2_kits or 0)}")
        else:
            self.lbl_kits_cnt.setText("KITS: --")

        if self.first_takeoff_monotonic is not None:
            elapsed = time.monotonic() - self.first_takeoff_monotonic
            if elapsed <= 15 * 60:
                mark, col = "≤15m", "#10b981"
            elif elapsed <= 30 * 60:
                mark, col = "15–30m", "#f59e0b"
            else:
                mark, col = ">30m!", "#ef4444"
            self.prog_timer.set_progress(elapsed, col)
            self.lbl_timer.setText(f"TIMER: {fmt_hms(elapsed)} ({mark})")
            self.lbl_timer.setStyleSheet(
                f"color: {col}; font-family: 'DejaVu Sans Mono', monospace; font-weight: bold; font-size: 11px;"
            )

        ab1, ab2 = s1["abort_status"], s2["abort_status"]
        if ab1 or ab2:
            self.lbl_abort_status.setText(f"ABORT: D1 {ab1 or '--'} | D2 {ab2 or '--'}")
            self.lbl_abort_status.setToolTip(
                f"D1: {ab1 or '--'} ({s1['abort_detail'] or '--'})\n"
                f"D2: {ab2 or '--'} ({s2['abort_detail'] or '--'})"
            )
            col = "#ef4444" if (ab1 == "FAILED" or ab2 == "FAILED") else (
                "#10b981" if (ab1 == "ACCEPTED" and ab2 == "ACCEPTED") else "#f59e0b"
            )
            self.lbl_abort_status.setStyleSheet(
                f"color: {col}; font-family: 'DejaVu Sans Mono', monospace; font-size: 10px; font-weight: bold;"
            )

        self.tbl_survivors.setRowCount(len(surv_rows))
        for r_idx, row in enumerate(surv_rows):
            is_dup = bool(row["dup_with"])
            st_txt = row["status"] + (f" [DUP? {', '.join(row['dup_with'])}]" if is_dup else "")
            vals = [row["label"], f"{row['lat']:.6f}", f"{row['lon']:.6f}", row["drone"], st_txt]
            st_col = QColor(SURV_COLORS.get(row["status"], "#f59e0b"))
            for c_idx, txt in enumerate(vals):
                item = QTableWidgetItem(txt)
                if c_idx == 4:
                    item.setForeground(QColor("#f87171") if is_dup else st_col)
                elif is_dup:
                    item.setForeground(QColor("#fbbf24"))
                self.tbl_survivors.setItem(r_idx, c_idx, item)

        self.map_widget.update()

        # Automatic final report once both drones have flown and reached LANDED or ABORTED
        if (not self.final_report_shown
                and s1["had_flight"] and s2["had_flight"]
                and s1["mission_status"] in ("LANDED", "ABORTED")
                and s2["mission_status"] in ("LANDED", "ABORTED")):
            self._generate_final_report(s1, s2, surv_rows, show_dialog=True)

    def closeEvent(self, event):
        self.timer.stop()
        for r in self.video_readers.values():
            r.stop()
        self.backend.stop()
        self.logger.close()
        event.accept()


def parse_args():
    ap = argparse.ArgumentParser(description="NIDAR RescueSwarm Control Centre (Rule 8.14)")
    ap.add_argument("--source", choices=["mavlink", "ros"], default="mavlink",
                    help="telemetry source (default: mavlink, no ROS required)")
    ap.add_argument("--drone1", default="udpin:127.0.0.1:14600")
    ap.add_argument("--drone2", default="udpin:127.0.0.1:14610")
    ap.add_argument("--plan1", default="~/sim_test/search_d1_drone1.plan")
    ap.add_argument("--plan2", default="~/sim_test/search_d2_drone2.plan")
    ap.add_argument("--video1", type=int, default=5600,
                    help="Drone 1 RTP H.264 UDP port (0 disables)")
    ap.add_argument("--video2", type=int, default=5601,
                    help="Drone 2 RTP H.264 UDP port (0 disables)")
    ap.add_argument("--log-dir", default="logs")
    ap.add_argument("--fullscreen", action="store_true")
    return ap.parse_args()


def main():
    args = parse_args()
    app = QApplication(sys.argv)
    win = ControlCentreWindow(args)
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
