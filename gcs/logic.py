"""Pure logic for the NIDAR GCS Plan and Check pages (no Qt dependency).

Reuses nidar_ardupilot/nidar_core.py, make_search_plan.py, and upload_plan.py
without modifying them. Can be tested completely headlessly.
"""
import collections
from dataclasses import dataclass
import json
import math
import os
import sys
import threading
import time
import zipfile

os.environ.setdefault("MAVLINK20", "1")

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARDUPILOT_PKG = os.path.join(REPO_ROOT, "nidar_ardupilot")
if ARDUPILOT_PKG not in sys.path:
    sys.path.insert(0, ARDUPILOT_PKG)

import make_search_plan as mp
import nidar_core as nc
import upload_plan as up

LINK_TIMEOUT_S = 2.0
MIN_SATS = 8
MIN_BATTERY_PCT = 50
SPEED_TOL_CMS = 5.0
PARAM_NAMES = (
    "FENCE_ENABLE",
    "FENCE_TYPE",
    "FENCE_ACTION",
    "FENCE_ALT_MAX",
    "WPNAV_SPEED",
    "RTL_ALT",
)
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
MAV_COMP_ONBOARD_COMPUTER = 191

# Safe settings limits for Plan page
LIMITS = {
    "alt1": (10.0, 100.0),
    "alt2": (10.0, 100.0),
    "speed": (1.0, 12.0),
    "overlap": (0.0, 60.0),
    "hfov": (20.0, 120.0),
    "margin": (2.0, 30.0),
}


@dataclass
class PlanSettings:
    alt1: float = 25.0      # metres
    alt2: float = 30.0      # metres
    speed: float = 5.0      # m/s
    overlap: float = 20.0   # percent (0..60)
    hfov: float = 53.0      # degrees
    margin: float = 8.0     # metres
    hold: float = 20.0      # seconds at final waypoint

    def validate(self):
        for name, (lo, hi) in LIMITS.items():
            val = getattr(self, name)
            if not isinstance(val, (int, float)) or math.isnan(val) or math.isinf(val):
                raise ValueError(f"{name}: invalid number")
            if val < lo or val > hi:
                raise ValueError(f"{name}: {val} outside safe range [{lo}, {hi}]")


# ---------------------------------------------------------------------------
# Area / Launch / Route Logic
# ---------------------------------------------------------------------------
def load_area_file(path: str):
    """Loads KML, KMZ, or lat,lon text area file and returns metadata dict.

    Raises ValueError with a clear message for any broken/invalid file.
    """
    expanded = os.path.expanduser(path)
    if not os.path.isfile(expanded):
        raise ValueError(f"File not found: {expanded}")
    if os.path.getsize(expanded) == 0:
        raise ValueError("File is empty.")

    try:
        pts = nc.read_boundary(expanded)
    except zipfile.BadZipFile:
        raise ValueError("KMZ file is corrupt (not a valid ZIP archive).")
    except StopIteration:
        raise ValueError("KMZ archive does not contain a .kml file.")
    except SystemExit as e:
        raise ValueError(str(e))
    except ValueError as e:
        raise ValueError(f"Could not parse coordinates: {e}")
    except Exception as e:
        raise ValueError(f"Could not read area file: {e}")

    if len(pts) < 3:
        raise ValueError(f"Need at least 3 corners; found {len(pts)}.")

    # Remove consecutive duplicate vertices
    cleaned = []
    for p in pts:
        if len(p) != 2:
            raise ValueError(f"Invalid coordinate: {p}")
        lat, lon = float(p[0]), float(p[1])
        if math.isnan(lat) or math.isnan(lon) or not (-90.0 <= lat <= 90.0) or not (-180.0 <= lon <= 180.0):
            raise ValueError(f"Coordinate out of range: ({lat}, {lon})")
        if not cleaned or cleaned[-1] != (lat, lon):
            cleaned.append((lat, lon))
    if len(cleaned) > 1 and cleaned[0] == cleaned[-1]:
        cleaned.pop()
    if len(cleaned) < 3:
        raise ValueError("Area must have at least 3 distinct corners.")

    fr = nc.LocalFrame(*cleaned[0])
    poly_ne = [fr.ne(*p) for p in cleaned]
    area_m2 = nc.poly_area(poly_ne)
    if area_m2 < 1.0:
        raise ValueError("Area is zero or degenerate (corners are collinear).")

    ns = [p[0] for p in poly_ne]
    es = [p[1] for p in poly_ne]
    return {
        "path": expanded,
        "boundary": cleaned,
        "corners": len(cleaned),
        "area_ha": area_m2 / 1e4,
        "area_m2": area_m2,
        "width_m": max(es) - min(es),
        "height_m": max(ns) - min(ns),
    }


def check_launch_point(boundary: list, lat: float, lon: float):
    """Checks whether (lat, lon) is inside boundary; returns (inside_bool, edge_dist_m)."""
    if not boundary or len(boundary) < 3:
        return False, 0.0
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        return False, 0.0
    fr = nc.LocalFrame(*boundary[0])
    poly_ne = [fr.ne(*p) for p in boundary]
    pt_ne = fr.ne(lat, lon)
    ok = nc.inside(pt_ne, poly_ne)
    return ok, nc.edge_dist(pt_ne, poly_ne)


def make_dual_plans(boundary: list, home: tuple, settings: PlanSettings, out_dir: str = None):
    """Builds search plans for Drone 1 and Drone 2 using make_search_plan.py.

    Returns dict with plans, infos, any_bad, bad_legs, files.
    """
    settings.validate()
    if not boundary or len(boundary) < 3:
        raise ValueError("Load a valid area boundary first.")
    ok, _ = check_launch_point(boundary, home[0], home[1])
    if not ok:
        raise ValueError("Launch point must be inside the area boundary.")

    plans = {}
    infos = {}
    files = {}
    bad_legs = {}

    for d_idx, alt in ((0, settings.alt1), (1, settings.alt2)):
        did = d_idx + 1
        try:
            plan, info = mp.build(
                boundary,
                (float(home[0]), float(home[1])),
                d_idx,
                2,
                float(alt),
                float(settings.speed),
                float(settings.hfov),
                float(settings.overlap) / 100.0,
                float(settings.margin),
                1.0,
                float(settings.hold),
            )
        except SystemExit as e:
            raise ValueError(str(e))

        info["alt"] = float(alt)
        info["speed"] = float(settings.speed)
        info["waypoints"] = [
            (it["params"][4], it["params"][5])
            for it in plan["mission"]["items"]
            if it["command"] == nc.WAYPOINT
        ]
        # Build full route including home->first and last->home for bad-leg highlight
        full_route = [(float(home[0]), float(home[1]))] + info["waypoints"] + [(float(home[0]), float(home[1]))]
        info["bad_segments"] = [
            (full_route[i - 1], full_route[i])
            for i in info["bad"]
            if 1 <= i < len(full_route)
        ]
        plans[did] = plan
        infos[did] = info
        bad_legs[did] = info["bad"]

        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
            base = os.path.join(out_dir, f"search_drone{did}")
            plan_path = base + ".plan"
            with open(plan_path, "w", encoding="utf-8") as fh:
                json.dump(plan, fh, indent=1)
            mp.write_waypoints(base, plan)
            files[did] = plan_path

    any_bad = bool(bad_legs[1] or bad_legs[2])
    return {
        "plans": plans,
        "infos": infos,
        "bad_legs": bad_legs,
        "any_bad": any_bad,
        "files": files,
    }


# ---------------------------------------------------------------------------
# MAVLink Upload Logic (reuses upload_plan.rows, adds progress + sysid check)
# ---------------------------------------------------------------------------
def _send_items_with_progress(m, items, kind, expected_sysid, progress_cb, base_pct, span_pct, M):
    m.mav.mission_count_send(expected_sysid, 1, len(items), kind)
    sent_max = 0
    total = max(1, len(items))
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        r = m.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"],
                         blocking=True, timeout=2.0)
        if r is None:
            raise RuntimeError("Pixhawk stopped answering during upload.")
        if r.get_srcSystem() != expected_sysid or r.get_srcComponent() != 1:
            continue
        if r.mission_type != kind:
            continue
        if r.get_type() == "MISSION_ACK":
            if r.type != M.MAV_MISSION_ACCEPTED:
                raise RuntimeError(f"Pixhawk refused plan (code {r.type}).")
            if progress_cb:
                progress_cb(int(base_pct + span_pct), "Verified ACK")
            return
        frame, cmd, p, lat, lon, alt = items[r.seq]
        m.mav.mission_item_int_send(
            expected_sysid, 1, r.seq, frame, cmd, 0, 1, *p,
            round(lat * 1e7), round(lon * 1e7), alt, kind,
        )
        sent_max = max(sent_max, r.seq + 1)
        if progress_cb:
            pct = int(base_pct + span_pct * sent_max / total)
            label = "fence" if kind == 1 else "mission"
            progress_cb(pct, f"Sending {label} item {r.seq + 1}/{len(items)}")
    raise RuntimeError("Upload timed out.")


def _verify_items_with_progress(m, items, kind, expected_sysid, progress_cb, base_pct, span_pct):
    label = "fence" if kind == 1 else "mission"
    m.mav.mission_request_list_send(expected_sysid, 1, kind)
    deadline = time.monotonic() + 6.0
    c = None
    while time.monotonic() < deadline:
        msg = m.recv_match(type="MISSION_COUNT", blocking=True, timeout=1.0)
        if msg and msg.get_srcSystem() == expected_sysid and msg.get_srcComponent() == 1 and msg.mission_type == kind:
            c = msg
            break
    if c is None or c.count != len(items):
        raise RuntimeError(f"Stored {label} count mismatch (got {c.count if c else 'none'}, expected {len(items)}).")

    for n, (frame, cmd, p, lat, lon, alt) in enumerate(items):
        got = None
        for _ in range(4):
            m.mav.mission_request_int_send(expected_sysid, 1, n, kind)
            t_end = time.monotonic() + 1.0
            while time.monotonic() < t_end:
                msg = m.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=0.5)
                if (msg and msg.get_srcSystem() == expected_sysid and msg.get_srcComponent() == 1
                        and msg.mission_type == kind and msg.seq == n):
                    got = msg
                    break
            if got:
                break
        if n == 0 and kind == 0:
            continue
        if (not got or got.command != cmd or abs(got.x - lat * 1e7) > 2
                or abs(got.y - lon * 1e7) > 2 or abs(got.z - alt) > 0.05):
            raise RuntimeError(f"Stored {label} item {n} differs from uploaded plan.")
        if progress_cb:
            pct = int(base_pct + span_pct * (n + 1) / max(1, len(items)))
            progress_cb(pct, f"Checking {label} item {n + 1}/{len(items)}")
    m.mav.mission_ack_send(expected_sysid, 1, 0, kind)


def upload_plan_to_drone(plan: dict, port: str, expected_sysid: int,
                         baud: int = 115200, progress_cb=None, timeout: float = 15.0):
    """Uploads fence + search mission using upload_plan.rows(), refusing armed/wrong sysid.

    Returns (ok: bool, message: str).
    """
    from pymavlink import mavutil

    M = mavutil.mavlink
    try:
        route, fence = up.rows(plan)
    except Exception as e:
        return False, f"FAILED: invalid plan ({e})"

    if progress_cb:
        progress_cb(2, f"Connecting to {port}...")

    m = None
    try:
        m = mavutil.mavlink_connection(port, baud=baud, source_system=253)
        end = time.monotonic() + timeout
        hb = None
        while time.monotonic() < end:
            msg = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
            if msg and msg.get_srcComponent() == 1:
                hb = msg
                break
        if hb is None:
            return False, f"FAILED: no Pixhawk heartbeat on {port}."

        if hb.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
            return False, "FAILED: autopilot does not run ArduPilot."

        got_sysid = hb.get_srcSystem()
        if got_sysid != expected_sysid:
            return False, f"FAILED: wrong system ID (got {got_sysid}, expected {expected_sysid})."

        if hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED:
            return False, "FAILED: drone is armed. Disarm it first."

        m.target_system = got_sysid
        m.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)

        if progress_cb:
            progress_cb(10, f"Uploading {len(fence)} fence corners...")
        _send_items_with_progress(m, fence, 1, expected_sysid, progress_cb, 10, 20, M)
        _verify_items_with_progress(m, fence, 1, expected_sysid, progress_cb, 30, 20)

        if progress_cb:
            progress_cb(50, f"Uploading {len(route) - 1} mission items...")
        _send_items_with_progress(m, route, 0, expected_sysid, progress_cb, 50, 25, M)
        _verify_items_with_progress(m, route, 0, expected_sysid, progress_cb, 75, 25)

        if progress_cb:
            progress_cb(100, "OK")
        return True, f"OK: {len(route) - 1} mission items and {len(fence)} fence corners stored."
    except Exception as e:
        return False, f"FAILED: {e}"
    finally:
        if m is not None:
            try:
                m.close()
            except Exception:
                pass


# ---------------------------------------------------------------------------
# Pre-Flight Check State, Read-Only Evaluator & MAVLink Monitor
# ---------------------------------------------------------------------------
class DroneCheckState:
    """Thread-safe read-only state collected for one drone's Check page."""

    def __init__(self, drone_id: int, expected_sysid: int):
        self.drone_id = drone_id
        self.expected_sysid = expected_sysid
        self.lock = threading.Lock()
        self.reset()

    def reset(self):
        with self.lock:
            self.last_heartbeat = None
            self.sysid = None
            self.wrong_sysid = None
            self.gps_fix = None
            self.satellites = None
            self.battery_pct = None
            self.battery_v = None
            self.params = {}
            self.plan_ok = None
            self.plan_info = None
            self.bays_closed = None
            self.cam_fps = None
            self.camera_alert = False
            self.last_st_time = None

    def snapshot(self) -> dict:
        with self.lock:
            now = time.monotonic()
            age = (now - self.last_heartbeat) if self.last_heartbeat is not None else None
            return {
                "drone_id": self.drone_id,
                "expected_sysid": self.expected_sysid,
                "link_age_s": age,
                "sysid": self.sysid,
                "wrong_sysid": self.wrong_sysid,
                "gps_fix": self.gps_fix,
                "satellites": self.satellites,
                "battery_pct": self.battery_pct,
                "battery_v": self.battery_v,
                "params": dict(self.params),
                "plan_ok": self.plan_ok,
                "plan_info": self.plan_info,
                "bays_closed": self.bays_closed,
                "cam_fps": self.cam_fps,
                "camera_alert": self.camera_alert,
                "last_st_time": self.last_st_time,
            }


def evaluate_drone_checks(snap: dict, peer_snap: dict, expected_alt_m: float,
                          expected_speed_mps: float):
    """Evaluates all 11 Check-page items for one drone.

    Each entry is (key, label, status, detail) with status in {'GREEN','RED','GREY'}.
    Never returns GREEN without real received data.
    """
    out = []
    age = snap["link_age_s"]
    params = snap["params"]

    # 1. Link
    if age is None:
        if snap["wrong_sysid"] is not None:
            out.append(("link", "Link", "RED", f"wrong sysid {snap['wrong_sysid']}"))
        else:
            out.append(("link", "Link", "GREY", "no data"))
    elif age <= LINK_TIMEOUT_S:
        out.append(("link", "Link", "GREEN", f"OK (sysid {snap['sysid']}, {age:.1f}s)"))
    else:
        out.append(("link", "Link", "RED", f"LOST ({age:.0f}s ago)"))

    # 2. GPS / RTK
    fix = snap["gps_fix"]
    if fix is None:
        out.append(("gps", "GPS / RTK", "GREY", "no data"))
    else:
        fname = GPS_FIX_TYPES.get(fix, f"FIX_{fix}")
        out.append(("gps", "GPS / RTK", "GREEN" if fix >= 3 else "RED", fname))

    # 3. Satellites
    sats = snap["satellites"]
    if sats is None:
        out.append(("sats", "Satellites", "GREY", "no data"))
    else:
        st = "GREEN" if sats >= MIN_SATS else "RED"
        out.append(("sats", "Satellites", st, f"{sats} (need >= {MIN_SATS})"))

    # 4. Battery
    bp = snap["battery_pct"]
    if bp is None:
        out.append(("battery", "Battery", "GREY", "no data"))
    else:
        vstr = f" ({snap['battery_v']:.1f}V)" if snap["battery_v"] is not None else ""
        st = "GREEN" if bp >= MIN_BATTERY_PCT else "RED"
        out.append(("battery", "Battery", st, f"{bp}%{vstr} (need >= {MIN_BATTERY_PCT}%)"))

    # 5. Fence enabled with polygon inclusion type (bit 4) and action >= 1
    fe = params.get("FENCE_ENABLE")
    ft = params.get("FENCE_TYPE")
    fa = params.get("FENCE_ACTION")
    if fe is None or ft is None or fa is None:
        missing = [n for n in ("FENCE_ENABLE", "FENCE_TYPE", "FENCE_ACTION") if n not in params]
        out.append(("fence", "Fence", "GREY", f"waiting ({', '.join(missing)})"))
    else:
        ft_i = int(ft)
        problems = []
        if fe != 1:
            problems.append(f"ENABLE={int(fe)}")
        if not (ft_i & 4):
            problems.append(f"TYPE={ft_i} (no polygon)")
        if fa < 1:
            problems.append(f"ACTION={int(fa)}")
        if problems:
            out.append(("fence", "Fence", "RED", ", ".join(problems)))
        else:
            out.append(("fence", "Fence", "GREEN", f"ON, TYPE={ft_i}, ACTION={int(fa)}"))

    # 6. FENCE_ALT_MAX >= planned height + 5 m
    fam = params.get("FENCE_ALT_MAX")
    need_alt = (expected_alt_m + 5.0) if expected_alt_m is not None else None
    if fam is None or need_alt is None:
        out.append(("fence_alt", "FENCE_ALT_MAX", "GREY", "no data"))
    else:
        st = "GREEN" if fam >= need_alt else "RED"
        out.append(("fence_alt", "FENCE_ALT_MAX", st, f"{fam:.0f} m (need >= {need_alt:.0f} m)"))

    # 7. WPNAV_SPEED matches planned speed (cm/s)
    ws = params.get("WPNAV_SPEED")
    if ws is None or expected_speed_mps is None:
        out.append(("wpnav_speed", "WPNAV_SPEED", "GREY", "no data"))
    else:
        want_cms = expected_speed_mps * 100.0
        st = "GREEN" if abs(ws - want_cms) <= SPEED_TOL_CMS else "RED"
        out.append(("wpnav_speed", "WPNAV_SPEED", st,
                    f"{ws:.0f} cm/s (plan {want_cms:.0f} cm/s)"))

    # 8. RTL_ALT different for each drone (and > 0)
    ra = params.get("RTL_ALT")
    ra_peer = peer_snap["params"].get("RTL_ALT") if peer_snap else None
    if ra is None:
        out.append(("rtl_alt", "RTL_ALT", "GREY", "no data"))
    elif ra <= 0:
        out.append(("rtl_alt", "RTL_ALT", "RED", f"{ra:.0f} cm (must be > 0)"))
    elif ra_peer is None:
        out.append(("rtl_alt", "RTL_ALT", "GREY", f"{ra / 100:.0f} m (waiting for peer)"))
    elif int(round(ra)) == int(round(ra_peer)):
        out.append(("rtl_alt", "RTL_ALT", "RED", f"{ra / 100:.0f} m (SAME as peer!)"))
    else:
        sep = abs(ra - ra_peer) / 100.0
        out.append(("rtl_alt", "RTL_ALT", "GREEN", f"{ra / 100:.0f} m (diff {sep:.0f} m from peer)"))

    # 9. Plan OK (from NIDAR STATUSTEXT)
    po = snap["plan_ok"]
    if po is None:
        out.append(("plan_ok", "Plan OK", "GREY", "no data"))
    elif po:
        out.append(("plan_ok", "Plan OK", "GREEN", snap["plan_info"] or "OK"))
    else:
        out.append(("plan_ok", "Plan OK", "RED", snap["plan_info"] or "FAIL"))

    # 10. Bays closed (from NIDAR STATUSTEXT)
    bc = snap["bays_closed"]
    if bc is None:
        out.append(("bays", "Bays Closed", "GREY", "no data"))
    elif bc:
        out.append(("bays", "Bays Closed", "GREEN", "bays closed"))
    else:
        out.append(("bays", "Bays Closed", "RED", "servo outputs refused"))

    # 11. Camera (from NIDAR ST fps or NO CAMERA PICTURES)
    fps = snap["cam_fps"]
    if snap["camera_alert"]:
        out.append(("camera", "Camera", "RED", "NO CAMERA PICTURES"))
    elif fps is None:
        out.append(("camera", "Camera", "GREY", "no data"))
    elif fps > 0.0:
        out.append(("camera", "Camera", "GREEN", f"OK ({fps:.1f} fps)"))
    else:
        out.append(("camera", "Camera", "RED", "0.0 fps (no pictures)"))

    return out


def is_fleet_ready(eval1: list, eval2: list):
    """Returns True ONLY if every item is GREEN for BOTH drones."""
    all_items = eval1 + eval2
    green_cnt = sum(1 for item in all_items if item[2] == "GREEN")
    ready = bool(all_items) and green_cnt == len(all_items)
    return ready, green_cnt, len(all_items)


class CheckMonitor:
    """Read-only background MAVLink listener/parameter reader for Check page."""

    def __init__(self, states: dict, ports: dict):
        self.states = states
        self.ports = ports
        self.running = False
        self.conns = {}
        self.locks = {1: threading.Lock(), 2: threading.Lock()}
        self._threads = []

    def start(self):
        if self.running:
            return
        self.running = True
        for did in (1, 2):
            self.states[did].reset()
            t = threading.Thread(target=self._run_drone, args=(did,), daemon=True,
                                 name=f"CheckD{did}")
            t.start()
            self._threads.append(t)

    def refresh_params(self):
        for did, conn in list(self.conns.items()):
            st = self.states[did]
            if st.sysid is None:
                continue
            self._request_params(conn, did, st.expected_sysid)

    def _request_params(self, conn, did: int, sysid: int):
        for name in PARAM_NAMES:
            try:
                with self.locks[did]:
                    conn.mav.param_request_read_send(sysid, 1, name.encode("ascii"), -1)
            except Exception:
                pass

    def _run_drone(self, did: int):
        from pymavlink import mavutil
        import re

        M = mavutil.mavlink
        st = self.states[did]
        port = self.ports[did]
        re_st = re.compile(r"^ST\s+(\S+)\s+t=(\d+)\s+s=(\d+)\s+k=(\d+)\s+fps=(\d+(?:\.\d+)?)$")

        try:
            conn = mavutil.mavlink_connection(port, source_system=252,
                                              source_component=M.MAV_COMP_ID_MISSIONPLANNER)
        except Exception:
            return
        self.conns[did] = conn

        asked_params_at = 0.0
        asked_streams = False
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

            # Re-ask any missing params every 3 s while connected
            if st.sysid is not None and (now - asked_params_at) >= 3.0:
                with st.lock:
                    missing = [n for n in PARAM_NAMES if n not in st.params]
                if missing:
                    asked_params_at = now
                    for name in missing:
                        try:
                            with self.locks[did]:
                                conn.mav.param_request_read_send(
                                    st.expected_sysid, 1, name.encode("ascii"), -1
                                )
                        except Exception:
                            pass

            try:
                msg = conn.recv_match(blocking=True, timeout=0.1)
            except Exception:
                time.sleep(0.1)
                continue
            if msg is None:
                continue

            mtype = msg.get_type()
            if mtype == "BAD_DATA":
                continue

            src_sys = msg.get_srcSystem()
            src_comp = msg.get_srcComponent()
            if src_sys != st.expected_sysid:
                with st.lock:
                    st.wrong_sysid = src_sys
                continue

            if mtype == "STATUSTEXT" and src_comp in (1, MAV_COMP_ONBOARD_COMPUTER):
                raw = msg.text if isinstance(msg.text, str) else msg.text.decode("utf-8", "replace")
                txt = raw.strip("\x00 ").strip()
                if txt.startswith("NIDAR "):
                    body = txt[6:].strip()
                    with st.lock:
                        if body.startswith("plan ok:"):
                            st.plan_ok = True
                            st.plan_info = body[8:].strip()
                        elif body in (
                            "plan is not a NIDAR search plan",
                            "no fence on the Pixhawk",
                            "fence is switched off",
                            "could not read the fence settings",
                            "plan could not be read again",
                            "no plan was loaded, watching only",
                        ) or body.startswith(("FENCE_ALT_MAX is too low", "FENCE_RADIUS is too small")):
                            st.plan_ok = False
                            st.plan_info = body
                        elif body == "bays closed":
                            st.bays_closed = True
                        elif body in ("servo outputs refused, no delivery", "servo outputs not ready, no delivery"):
                            st.bays_closed = False
                        elif body == "NO CAMERA PICTURES":
                            st.camera_alert = True
                        m_st = re_st.match(body)
                        if m_st:
                            fps = float(m_st.group(5))
                            st.cam_fps = fps
                            st.last_st_time = time.monotonic()
                            if fps > 0.0:
                                st.camera_alert = False
                continue

            if src_comp != 1:
                continue

            now = time.monotonic()
            if mtype == "HEARTBEAT":
                if msg.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                    continue
                with st.lock:
                    st.last_heartbeat = now
                    st.sysid = src_sys
                    st.wrong_sysid = None
                    conn.target_system = src_sys
                if not asked_streams:
                    asked_streams = True
                    for mid, hz in ((24, 2), (1, 1)):
                        try:
                            with self.locks[did]:
                                conn.mav.command_long_send(
                                    src_sys, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                    mid, 1e6 / hz, 0, 0, 0, 0, 0,
                                )
                        except Exception:
                            pass
                    self._request_params(conn, did, src_sys)
                    asked_params_at = now
            elif mtype == "GPS_RAW_INT":
                with st.lock:
                    st.gps_fix = int(msg.fix_type)
                    if msg.satellites_visible != 255:
                        st.satellites = int(msg.satellites_visible)
            elif mtype == "SYS_STATUS":
                with st.lock:
                    if msg.battery_remaining >= 0:
                        st.battery_pct = int(msg.battery_remaining)
                    if msg.voltage_battery != 65535:
                        st.battery_v = msg.voltage_battery / 1000.0
            elif mtype == "PARAM_VALUE":
                pid = msg.param_id.strip("\x00 ") if isinstance(msg.param_id, str) else msg.param_id.decode("ascii", "ignore").strip("\x00 ")
                with st.lock:
                    st.params[pid] = float(msg.param_value)

        try:
            conn.close()
        except Exception:
            pass

    def stop(self):
        self.running = False
        for conn in list(self.conns.values()):
            try:
                conn.close()
            except Exception:
                pass
        self.conns.clear()
