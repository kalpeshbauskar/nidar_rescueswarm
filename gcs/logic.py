"""Pure logic for the NIDAR GCS Plan and Check pages (no Qt dependency).

Reuses nidar_ardupilot/nidar_core.py, make_search_plan.py, and upload_plan.py
without modifying them. Keeps the QGroundControl .plan JSON format unchanged.
"""
import collections
from dataclasses import dataclass
import heapq
import ipaddress
import json
import math
import os
import re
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
DEFAULT_BAUD = 115200
BAUD_RATES = (9600, 57600, 115200, 230400, 460800, 921600)
PORTS_CONFIG_PATH = os.path.expanduser("~/.nidar_gcs/ports.json")
GPS_FRESH_S = 2.0
GPS_MAX_SPEED_MPS = 0.5
GPS_AVG_SECONDS = 10.0
LAUNCH_DRIFT_MAX_M = 2.0
PARAM_NAMES = (
    "FENCE_ENABLE",
    "FENCE_TYPE",
    "FENCE_ACTION",
    "FENCE_ALT_MAX",
    "WPNAV_SPEED",
    "RTL_ALT",
    "RTL_LOIT_TIME",
    "RALLY_INCL_HOME",
    "RALLY_LIMIT_KM",
)
EXPECTED_RTL_LOIT_MS = {1: 35000.0, 2: 5000.0}
EXPECTED_RTL_ALT_CM = {1: 1500.0, 2: 2000.0}
D2_RALLY_ALT_M = 20.0             # matches D2 RTL_ALT=2000 (proven in SITL: 30m rally pulls low D2 to 30m!)
MIN_OBSTACLE_CLEAR_M = 5.0
MIN_RALLY_PAD_DIST_M = 20.0
MIN_RALLY_D1_PATH_DIST_M = 20.0   # Decision 4: >= 20 m sideways from D1's straight lines home
MIN_RALLY_FENCE_DIST_M = 5.0
MIN_PAD_WAIT_PAD_DIST_M = 25.0    # Round 3 Item 5: >= 25 m from BOTH pads
MIN_PAD_WAIT_SEP_M = 25.0         # Round 3 Item 5: >= 25 m from EACH OTHER
PAD_WAIT_DEFAULT_S = {1: 120, 2: 120}
PROX_HORIZ_M = 15.0
PROX_VERT_M = 4.0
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

# Mission & planner safety constants
MIN_HALF_LANE_ONBOARD = 5.0       # matches onboard_mission.py default --min-half-lane
MIN_COVERAGE_PCT = 98.0           # block below 98%
GAP_WARN_MAX_PCT = 0.3            # 0% = green, <= 0.3% = yellow warning, > 0.3% = blocked
WARN_MINUTES = 15.0               # warn above 15 min
MAX_MINUTES = 28.0                # block above 28 min
LAUNCH_SEP_M = 3.0                # Drone 1 / Drone 2 launch pad separation
MIN_FENCE_DIST_NO_RTK = 4.0       # minimum fence distance without RTK FIXED
MIN_FENCE_DIST_RTK = 3.0          # minimum fence distance allowed only with RTK FIXED
CONCAVE_MARGIN_M = 5.0            # default safety margin around concave corners
NFZ_MARGIN_M = 3.0                # clearance around no-fly zones
DROP_ALT_M = 8.0                  # matches onboard_mission.py default --drop-alt
EST_KITS_PER_DRONE = 5
NOMINAL_ENDURANCE_MIN = 30.0      # Tattu 22Ah 6S pack ~30 min nominal endurance
ANGLE_STEP_DEG = 5
NUM_SPLIT_POSITIONS = 21          # >= 20 dividing line positions

NORMAL_LIMITS = {
    "alt1": (10.0, 100.0),
    "alt2": (10.0, 100.0),
    "speed": (1.0, 12.0),
    "overlap": (0.0, 60.0),
    "hfov": (20.0, 120.0),
    "margin": (3.0, 30.0),
}

# Spinbox bounds allow any reasonable value the drone accepts; outside NORMAL_LIMITS shows a warning + confirm.
LIMITS = {
    "alt1": (2.0, 200.0),
    "alt2": (2.0, 200.0),
    "speed": (0.5, 25.0),
    "overlap": (0.0, 90.0),
    "hfov": (10.0, 160.0),
    "margin": (3.0, 50.0),        # hard minimum 3 m (5 m without RTK) stays enforced
}


def check_plan_settings_warnings(settings: "PlanSettings") -> list:
    """Part A2: Return warnings with normal range, typed value, and what could happen."""
    checks = (
        ("D1 height", settings.alt1, NORMAL_LIMITS["alt1"], "m",
         "Too low risks obstacles/narrow swath; too high reduces detection resolution or nears fence ceiling."),
        ("D2 height", settings.alt2, NORMAL_LIMITS["alt2"], "m",
         "Too low risks obstacles or narrowing separation; too high risks exceeding FENCE_ALT_MAX."),
        ("Speed", settings.speed, NORMAL_LIMITS["speed"], "m/s",
         "Too slow drains battery; too fast causes motion blur, missed survivors, and wider turns."),
        ("Overlap", settings.overlap, NORMAL_LIMITS["overlap"], "%",
         "Low overlap risks gaps between lanes; excessive overlap adds lanes and flight time."),
        ("Camera HFOV", settings.hfov, NORMAL_LIMITS["hfov"], "deg",
         "Wrong HFOV corrupts lane spacing and mine() swath width on board."),
    )
    warns = []
    for label, val, (lo, hi), unit, risk in checks:
        if val < lo or val > hi:
            warns.append(f"{label}: typed {val:g} {unit} (normal {lo:g}-{hi:g} {unit}). {risk}")
    return warns


@dataclass
class PlanSettings:
    alt1: float = 25.0
    alt2: float = 32.0
    speed: float = 5.0
    overlap: float = 20.0
    hfov: float = 53.0
    margin: float = 5.0           # Distance from fence (default 5 m, min 3 m w/ RTK)
    hold: float = 20.0
    rtk_confirmed: bool = False   # Must be True to allow margin < 4 m (down to 3 m)

    def validate(self):
        for name, (lo, hi) in LIMITS.items():
            val = getattr(self, name)
            if not isinstance(val, (int, float)) or math.isnan(val) or math.isinf(val):
                raise ValueError(f"{name}: invalid number")
            if val < lo or val > hi:
                raise ValueError(f"{name}: {val} outside safe range [{lo}, {hi}]")
        if self.margin < MIN_FENCE_DIST_NO_RTK and not self.rtk_confirmed:
            raise ValueError(
                f"Distance from fence {self.margin:.1f} m requires RTK FIXED confirmed on both drones "
                f"(minimum without RTK is {MIN_FENCE_DIST_NO_RTK:.0f} m)."
            )


# ---------------------------------------------------------------------------
# Area & Launch Helpers
# ---------------------------------------------------------------------------
def load_area_file(path: str):
    """Loads KML, KMZ, or lat,lon text area file and returns metadata dict."""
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
        raise ValueError(f"Need at least 3 distinct corners; found {len(cleaned)}.")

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


def second_launch_point(home1: tuple, sep_m: float = LAUNCH_SEP_M, bearing_deg: float = 90.0):
    """Returns Drone 2's launch point `sep_m` away from Drone 1 (default 3 m east)."""
    fr = nc.LocalFrame(float(home1[0]), float(home1[1]))
    rad = math.radians(bearing_deg)
    return fr.ll(sep_m * math.cos(rad), sep_m * math.sin(rad))


def check_launch_point(boundary: list, lat: float, lon: float, nfz_list=None):
    """Checks whether (lat, lon) is inside boundary and outside all no-fly zones."""
    if not boundary or len(boundary) < 3:
        return False, 0.0
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        return False, 0.0
    fr = nc.LocalFrame(*boundary[0])
    poly_ne = [fr.ne(*p) for p in boundary]
    pt_ne = fr.ne(lat, lon)
    ok = nc.inside(pt_ne, poly_ne)
    if ok and nfz_list:
        for nfz in nfz_list:
            if len(nfz) >= 3 and nc.inside(pt_ne, [fr.ne(*q) for q in nfz]):
                return False, 0.0
    return ok, nc.edge_dist(pt_ne, poly_ne)


# ---------------------------------------------------------------------------
# 2D Geometry & Visibility-Graph Safe Router (for concave fields & NFZs)
# ---------------------------------------------------------------------------
def _orient(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _segs_properly_intersect(a, b, c, d):
    o1, o2 = _orient(a, b, c), _orient(a, b, d)
    o3, o4 = _orient(c, d, a), _orient(c, d, b)
    return (o1 * o2 < 0) and (o3 * o4 < 0)


def _seg_to_seg_dist(a, b, c, d):
    """Exact minimum Euclidean distance between segments a-b and c-d."""
    if _segs_properly_intersect(a, b, c, d):
        return 0.0
    return min(
        nc.seg_dist(a, c, d),
        nc.seg_dist(b, c, d),
        nc.seg_dist(c, a, b),
        nc.seg_dist(d, a, b),
    )


def _seg_edge_dist(a, b, poly_ne):
    """Exact minimum distance from segment a-b to any edge of poly_ne in O(V)."""
    return min(_seg_to_seg_dist(a, b, poly_ne[i - 1], poly_ne[i]) for i in range(len(poly_ne)))


def _seg_safe(a, b, poly_ne, nfz_ne_list, outer_margin=0.0, nfz_margin=0.0, step_m=15.0):
    """Fast exact check: segment a-b inside poly_ne (>= outer_margin) and outside NFZs."""
    if not nc.inside(a, poly_ne) or not nc.inside(b, poly_ne):
        return False
    # Exact edge-intersection & clearance check (zero sampling needed!)
    min_edge = float("inf")
    for i in range(len(poly_ne)):
        d = _seg_to_seg_dist(a, b, poly_ne[i - 1], poly_ne[i])
        if d == 0.0:
            return False
        if d < min_edge:
            min_edge = d
    if outer_margin > 0.0 and min_edge < outer_margin:
        return False
    # Check midpoint (and sparse points only if polygon has many edges)
    mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
    if not nc.inside(mid, poly_ne):
        return False
    for nfz in nfz_ne_list:
        if nc.inside(a, nfz) or nc.inside(b, nfz) or nc.inside(mid, nfz):
            return False
        for i in range(len(nfz)):
            d = _seg_to_seg_dist(a, b, nfz[i - 1], nfz[i])
            if d == 0.0 or (nfz_margin > 0.0 and d < nfz_margin):
                return False
    return True


def _signed_area(poly):
    return sum(poly[i - 1][0] * poly[i][1] - poly[i][0] * poly[i - 1][1] for i in range(len(poly))) / 2.0


def _offset_corners(poly, offset_m, keep_inside):
    """Generates offset waypoint candidates along vertex bisectors."""
    n = len(poly)
    if n < 3:
        return []
    # Ensure CCW winding for consistent outward/inward normals
    ccw = list(poly) if _signed_area(poly) > 0 else list(reversed(poly))
    sign = 1.0 if keep_inside else -1.0  # inward if CCW left normal
    out = []
    for i in range(n):
        prev_p, curr, next_p = ccw[i - 1], ccw[i], ccw[(i + 1) % n]
        v1 = (curr[0] - prev_p[0], curr[1] - prev_p[1])
        v2 = (next_p[0] - curr[0], next_p[1] - curr[1])
        l1 = math.hypot(*v1)
        l2 = math.hypot(*v2)
        if l1 < 1e-6 or l2 < 1e-6:
            continue
        u1 = (v1[0] / l1, v1[1] / l1)
        u2 = (v2[0] / l2, v2[1] / l2)
        # Left normals for CCW polygon
        n1 = (-u1[1] * sign, u1[0] * sign)
        n2 = (-u2[1] * sign, u2[0] * sign)
        bis = (n1[0] + n2[0], n1[1] + n2[1])
        bl = math.hypot(*bis)
        if bl < 1e-6:
            continue
        # Scale so perpendicular clearance is at least offset_m (cap sharp spikes)
        denom = max(0.35, (bis[0] * n1[0] + bis[1] * n1[1]) / bl)
        step = min(offset_m / denom, offset_m * 2.5)
        cand = (curr[0] + bis[0] / bl * step, curr[1] + bis[1] / bl * step)
        out.append(cand)
        # Try opposite direction too (useful for reflex corners of concave polygons)
        if not keep_inside:
            continue
        cand_alt = (curr[0] - bis[0] / bl * step, curr[1] - bis[1] / bl * step)
        out.append(cand_alt)
    return out


class SafeRouter:
    """Visibility-graph shortest-path router staying inside boundary & outside NFZs."""

    def __init__(self, poly_ne, nfz_ne_list, outer_margin=CONCAVE_MARGIN_M, nfz_margin=NFZ_MARGIN_M,
                 half_constraint=None):
        """half_constraint: optional (cos_a, sin_a, y_div, side) where side is -1 (<= y_div) or +1 (>= y_div)."""
        self.poly_ne = poly_ne
        self.nfz_ne_list = [p for p in nfz_ne_list if len(p) >= 3]
        self.outer_margin = outer_margin
        self.nfz_margin = nfz_margin
        self.half_constraint = half_constraint
        self.waypoints = self._build_nodes()

    def _in_half(self, pt):
        if self.half_constraint is None:
            return True
        c, s, y_div, side = self.half_constraint
        y_rot = -pt[0] * s + pt[1] * c
        return (y_rot <= y_div - 0.5) if side < 0 else (y_rot >= y_div + 0.5)

    def _valid_node(self, pt, allow_tight=False):
        if not self._in_half(pt):
            return False
        if not nc.inside(pt, self.poly_ne):
            return False
        m_out = 0.5 if allow_tight else self.outer_margin
        if nc.edge_dist(pt, self.poly_ne) < m_out:
            return False
        m_nfz = 0.5 if allow_tight else self.nfz_margin * 0.6
        for nfz in self.nfz_ne_list:
            if nc.inside(pt, nfz) or nc.edge_dist(pt, nfz) < m_nfz:
                return False
        return True

    def _build_nodes(self):
        nodes = []
        for cand in _offset_corners(self.poly_ne, max(self.outer_margin + 0.5, 1.0), keep_inside=True):
            if self._valid_node(cand, allow_tight=False):
                nodes.append(cand)
        for nfz in self.nfz_ne_list:
            for cand in _offset_corners(nfz, self.nfz_margin, keep_inside=False):
                if self._valid_node(cand, allow_tight=False):
                    nodes.append(cand)
        return nodes

    def route(self, a, b):
        """Returns list of points [a, ..., b] avoiding corners & NFZs, or None if blocked."""
        mid_ok = (self.half_constraint is None) or (self._in_half(a) and self._in_half(b) and self._in_half(((a[0]+b[0])/2, (a[1]+b[1])/2)))
        if mid_ok and _seg_safe(a, b, self.poly_ne, self.nfz_ne_list,
                                outer_margin=self.outer_margin - 0.05, nfz_margin=self.nfz_margin * 0.5):
            return [a, b]
        nodes = [a, b] + self.waypoints
        n = len(nodes)
        pq = [(0.0, 0)]
        dist = {0: 0.0}
        prev = {}
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist.get(u, float("inf")):
                continue
            if u == 1:
                path = []
                cur = 1
                while cur in prev:
                    path.append(nodes[cur])
                    cur = prev[cur]
                path.append(nodes[0])
                path.reverse()
                return path
            pu = nodes[u]
            for v in range(n):
                if v == u:
                    continue
                nd = d + math.dist(pu, nodes[v])
                if nd >= dist.get(v, float("inf")):
                    continue
                if self.half_constraint is not None and not self._in_half(((pu[0]+nodes[v][0])/2, (pu[1]+nodes[v][1])/2)):
                    continue
                if _seg_safe(pu, nodes[v], self.poly_ne, self.nfz_ne_list,
                             outer_margin=self.outer_margin - 0.05, nfz_margin=self.nfz_margin * 0.5):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        return None


# ---------------------------------------------------------------------------
# Scanline Clipping (with NFZ subtraction) & Lane Construction
# ---------------------------------------------------------------------------
def _scanline_intervals(poly, y):
    """Sorted [(x_lo, x_hi), ...] intersections of horizontal line y with polygon."""
    xs = sorted(
        (x2 - x1) * (y - ya) / (yb - ya) + x1
        for (x1, ya), (x2, yb) in ((poly[j - 1], poly[j]) for j in range(len(poly)))
        if (ya > y) != (yb > y)
    )
    return [(xs[j], xs[j + 1]) for j in range(0, len(xs) - 1, 2) if xs[j + 1] > xs[j]]


def _subtract_intervals(base, cuts):
    out = list(base)
    for c_lo, c_hi in cuts:
        nxt = []
        for a, b in out:
            if c_hi <= a or c_lo >= b:
                nxt.append((a, b))
            else:
                if a < c_lo:
                    nxt.append((a, c_lo))
                if b > c_hi:
                    nxt.append((c_hi, b))
        out = nxt
    return out


def _trim_seg_to_fence(xa, xb, y, c, s, poly_ne, margin):
    """Pulls lane endpoints inward so BOTH endpoints have perpendicular distance >= margin."""
    if xb - xa <= 1.0:
        return None
    step = 0.5
    while xa < xb - 1.0:
        if nc.edge_dist(_unrot((xa, y), c, s), poly_ne) >= margin:
            break
        xa += step
    while xb > xa + 1.0:
        if nc.edge_dist(_unrot((xb, y), c, s), poly_ne) >= margin:
            break
        xb -= step
    if xb - xa <= 1.0:
        return None
    if nc.edge_dist(_unrot((xa, y), c, s), poly_ne) < margin:
        return None
    if nc.edge_dist(_unrot((xb, y), c, s), poly_ne) < margin:
        return None
    return (xa, xb)


def _build_half_lanes(rot_poly, rot_nfzs, y0, y1, spacing, margin, poly_ne=None, c=1.0, s=0.0):
    """Builds lane runs between y0 and y1, keeping >= margin from EVERY boundary edge
    (including slanted edges on triangles & irregular fields) and splitting around NFZs."""
    span = y1 - y0
    if span <= 0.1:
        return [], spacing
    count = max(1, math.ceil(span / spacing))
    step = span / count
    lane_runs = []
    for i in range(count):
        y = y0 + (i + 0.5) * step
        outer = _scanline_intervals(rot_poly, y)
        segs = []
        for a, b in outer:
            if (b - a) <= 2 * margin + 1.0:
                continue
            ta, tb = a + margin, b - margin
            if poly_ne is not None:
                trimmed = _trim_seg_to_fence(ta, tb, y, c, s, poly_ne, margin)
                if trimmed is None:
                    continue
                ta, tb = trimmed
            segs.append((ta, tb))
        if rot_nfzs and segs:
            cuts = []
            for nfz in rot_nfzs:
                for ca, cb in _scanline_intervals(nfz, y):
                    cuts.append((ca - NFZ_MARGIN_M, cb + NFZ_MARGIN_M))
            if cuts:
                segs = [(a, b) for a, b in _subtract_intervals(segs, cuts) if (b - a) > 1.0]
        lane_runs.append([(a, b, y) for a, b in segs])
    return lane_runs, step


def _unrot(pt, c, s):
    x, y = pt
    return (x * c - y * s, x * s + y * c)


def _rot(pt, c, s):
    n, e = pt
    return (n * c + e * s, -n * s + e * c)


def _order_and_route_lanes(lane_runs, c, s, router, home_ne):
    """Orders lanes so the FIRST TWO lanes are whole, neighbouring lanes (for
    onboard_mission.py's spacing formula!), then routes all remaining runs safely.

    Returns (waypoints_ne, first_pair_ok, bad_count).
    """
    # Keep only non-empty lanes with their original lane index
    non_empty = [(i, runs) for i, runs in enumerate(lane_runs) if runs]
    if not non_empty:
        return [], False, 0

    # Collect candidate adjacent pairs of WHOLE (single-segment) lanes
    pair_candidates = []
    for k in range(len(non_empty) - 1):
        i0, r0 = non_empty[k]
        i1, r1 = non_empty[k + 1]
        if i1 != i0 + 1 or len(r0) != 1 or len(r1) != 1:
            continue
        xa0, xb0, y0 = r0[0]
        p0_a, p0_b = _unrot((xa0, y0), c, s), _unrot((xb0, y0), c, s)
        for rev_dir in (False, True):
            start_pt = p0_b if rev_dir else p0_a
            dist_h = math.dist(home_ne, start_pt)
            straight_ok = _seg_safe(home_ne, start_pt, router.poly_ne, router.nfz_ne_list,
                                    outer_margin=router.outer_margin - 0.1, nfz_margin=NFZ_MARGIN_M * 0.5)
            edge_bonus = 0.0 if (k == 0 or k == len(non_empty) - 2) else 500.0
            score = (0 if straight_ok else 10000.0) + edge_bonus + dist_h
            pair_candidates.append((score, k, rev_dir))
    pair_candidates.sort()

    def build_for_pair(pair_choice, reverse_last_run=False):
        ordered_runs = []
        if pair_choice is not None:
            k, rev0 = pair_choice
            _, r0 = non_empty[k]
            _, r1 = non_empty[k + 1]
            xa0, xb0, y0 = r0[0]
            xa1, xb1, y1 = r1[0]
            if not rev0:
                ordered_runs.append((_unrot((xa0, y0), c, s), _unrot((xb0, y0), c, s)))
                ordered_runs.append((_unrot((xb1, y1), c, s), _unrot((xa1, y1), c, s)))
            else:
                ordered_runs.append((_unrot((xb0, y0), c, s), _unrot((xa0, y0), c, s)))
                ordered_runs.append((_unrot((xa1, y1), c, s), _unrot((xb1, y1), c, s)))
            first_pair_ok = True
            used = {k, k + 1}
            rem_order = list(range(k + 2, len(non_empty))) + list(range(k - 1, -1, -1))
        else:
            first_pair_ok = False
            used = set()
            rem_order = list(range(len(non_empty)))

        curr = ordered_runs[-1][1] if ordered_runs else home_ne
        for idx in rem_order:
            if idx in used:
                continue
            _, runs = non_empty[idx]
            left = list(runs)
            while left:
                best_r, best_d, best_seg = None, float("inf"), None
                for ri, (xa, xb, y) in enumerate(left):
                    pa, pb = _unrot((xa, y), c, s), _unrot((xb, y), c, s)
                    da, db = math.dist(curr, pa), math.dist(curr, pb)
                    if da < best_d:
                        best_d, best_r, best_seg = da, ri, (pa, pb)
                    if db < best_d:
                        best_d, best_r, best_seg = db, ri, (pb, pa)
                left.pop(best_r)
                ordered_runs.append(best_seg)
                curr = best_seg[1]

        if reverse_last_run and len(ordered_runs) > 2:
            pa, pb = ordered_runs[-1]
            ordered_runs[-1] = (pb, pa)

        wps = []
        bad_count = 0
        for ri, (pa, pb) in enumerate(ordered_runs):
            if ri == 0:
                wps.append(pa)
                wps.append(pb)
            elif ri == 1 and first_pair_ok:
                if not _seg_safe(wps[-1], pa, router.poly_ne, router.nfz_ne_list,
                                 outer_margin=router.outer_margin - 0.1, nfz_margin=NFZ_MARGIN_M * 0.5):
                    bad_count += 1
                wps.append(pa)
                wps.append(pb)
            else:
                transit = router.route(wps[-1], pa)
                if transit is None:
                    bad_count += 1
                    wps.append(pa)
                else:
                    wps.extend(transit[1:])
                wps.append(pb)

        if wps:
            ret_ok = _seg_safe(wps[-1], home_ne, router.poly_ne, router.nfz_ne_list,
                               outer_margin=router.outer_margin - 0.1, nfz_margin=0.0)
            start_ok = _seg_safe(home_ne, wps[0], router.poly_ne, router.nfz_ne_list,
                                 outer_margin=router.outer_margin - 0.1, nfz_margin=0.0)
        else:
            ret_ok = start_ok = False
        return wps, first_pair_ok, bad_count, start_ok, ret_ok

    if not pair_candidates:
        wps, first_pair_ok, bad_count, _, _ = build_for_pair(None, False)
        return wps, first_pair_ok, bad_count

    best_out = None
    best_rank = None
    for _, k, rev_dir in pair_candidates[:3]:
        for rev_last in (False, True):
            wps, fpok, bc, s_ok, r_ok = build_for_pair((k, rev_dir), rev_last)
            rank = (0 if fpok else 1, bc, 0 if (s_ok and r_ok) else 1, 0 if r_ok else 1,
                    sum(math.dist(wps[i - 1], wps[i]) for i in range(1, len(wps))))
            if best_rank is None or rank < best_rank:
                best_rank = rank
                best_out = (wps, fpok, bc)
            if fpok and bc == 0 and s_ok and r_ok:
                break
        if best_rank[0] == 0 and best_rank[1] == 0 and best_rank[2] == 0:
            break
    return best_out


# ---------------------------------------------------------------------------
# Exact onboard_mission.py Spacing & mine() Grid Simulator
# ---------------------------------------------------------------------------
def onboard_computed_spacing(wps_ll: list, fence_ll: list, min_half_lane: float = MIN_HALF_LANE_ONBOARD):
    """Exact copy of the lane-spacing formula inside nidar_ardupilot/onboard_mission.py."""
    fr = nc.LocalFrame(*fence_ll[0])
    path = [fr.ne(lat, lon) for lat, lon in wps_ll]
    spacing = 2.0 * min_half_lane
    if len(path) > 2:
        (n1, e1), (n2, e2), (n3, e3) = path[:3]
        L = math.dist(path[0], path[1])
        if L > 1e-9:
            spacing = max(spacing, abs((n2 - n1) * (e3 - e1) - (e2 - e1) * (n3 - n1)) / L)
    return spacing


def simulate_mine_grid(boundary_ll, nfz_ll_list, wps1_ll, wps2_ll,
                       onboard_sp1, onboard_sp2, angle_rad, y_div, step_m=1.0):
    """Simulates onboard_mission.py's mine() on a grid (default 1 m) across the field."""
    fr = nc.LocalFrame(*boundary_ll[0])
    poly_ne = [fr.ne(*p) for p in boundary_ll]
    nfz_ne = [[fr.ne(*p) for p in nfz] for nfz in (nfz_ll_list or []) if len(nfz) >= 3]
    p1 = [fr.ne(*p) for p in wps1_ll]
    p2 = [fr.ne(*p) for p in wps2_ll]
    half1 = onboard_sp1 / 2.0 + 0.5
    half2 = onboard_sp2 / 2.0 + 0.5

    segs1 = list(zip(p1, p1[1:]))
    segs2 = list(zip(p2, p2[1:]))

    c, s = math.cos(angle_rad), math.sin(angle_rad)

    ns = [p[0] for p in poly_ne]
    n_lo, n_hi = math.floor(min(ns)), math.ceil(max(ns))

    total = 0
    covered = 0
    gaps_ne = []
    overlaps_ne = []
    n_val = n_lo + step_m * 0.5
    while n_val <= n_hi:
        e_hits = sorted(
            (e2 - e1) * (n_val - n1) / (n2 - n1) + e1
            for (n1, e1), (n2, e2) in ((poly_ne[j - 1], poly_ne[j]) for j in range(len(poly_ne)))
            if (n1 > n_val) != (n2 > n_val)
        )
        for k in range(0, len(e_hits) - 1, 2):
            e_a, e_b = math.ceil(e_hits[k]), math.floor(e_hits[k + 1])
            e_val = float(e_a) + step_m * 0.5
            while e_val <= e_b:
                pt = (n_val, e_val)
                if nc.edge_dist(pt, poly_ne) >= 3.0:
                    in_nfz = any(nc.inside(pt, nf) for nf in nfz_ne)
                    if not in_nfz:
                        total += 1
                        y_rot = -n_val * s + e_val * c
                        near_div = abs(y_rot - y_div) <= 1.0
                        in1 = any(nc.seg_dist(pt, a, b) <= half1 for a, b in segs1)
                        in2 = any(nc.seg_dist(pt, a, b) <= half2 for a, b in segs2)
                        if in1 or in2:
                            covered += 1
                        if not near_div:
                            if not in1 and not in2:
                                gaps_ne.append(pt)
                            elif in1 and in2:
                                overlaps_ne.append(pt)
                e_val += step_m
        n_val += step_m

    cov_pct = (100.0 * covered / total) if total > 0 else 0.0
    gap_pct = (100.0 * len(gaps_ne) / total) if total > 0 else 0.0
    overlap_pct = (100.0 * len(overlaps_ne) / total) if total > 0 else 0.0
    stride_g = max(1, len(gaps_ne) // 4000)
    stride_o = max(1, len(overlaps_ne) // 1500)
    return {
        "total_pts": total,
        "covered_pts": covered,
        "coverage_pct": cov_pct,
        "gap_count": len(gaps_ne),
        "gap_pct": gap_pct,
        "overlap_count": len(overlaps_ne),
        "overlap_pct": overlap_pct,
        "gap_pts_ll": [fr.ll(*p) for p in gaps_ne[::stride_g]],
        "overlap_pts_ll": [fr.ll(*p) for p in overlaps_ne[::stride_o]],
    }


def min_route_fence_dist(wps_ne, home_ne, poly_ne):
    """Exact minimum distance (m) from any point along [home]+wps+[home] to boundary edges."""
    if not wps_ne:
        return nc.edge_dist(home_ne, poly_ne)
    full = [home_ne] + wps_ne + [home_ne]
    return min(_seg_edge_dist(full[i - 1], full[i], poly_ne) for i in range(1, len(full)))


def _edge_aligned_angles_deg(poly_ne):
    """Returns lane angles (deg in [0, 180)) parallel to every boundary edge."""
    angles = []
    for i in range(len(poly_ne)):
        dn = poly_ne[i][0] - poly_ne[i - 1][0]
        de = poly_ne[i][1] - poly_ne[i - 1][1]
        if math.hypot(dn, de) < 1.0:
            continue
        deg = math.degrees(math.atan2(de, dn)) % 180.0
        angles.append(round(deg, 3))
    return angles


def _estimate_drone_times(wps_ne, home_ne, alt, speed, hold, drop_alt=DROP_ALT_M, kits=EST_KITS_PER_DRONE):
    """Computes search distance, search time, delivery time (5 drops + return), total time, battery %."""
    if not wps_ne:
        return dict(dist_m=0.0, search_min=0.0, total_min=0.0, batt_pct=0.0)
    legs = [home_ne] + wps_ne
    search_dist = sum(math.dist(legs[i - 1], legs[i]) for i in range(1, len(legs)))
    search_s = search_dist / speed + 3.0 * len(wps_ne) + alt / 1.5 + hold
    # Pick 5 evenly spaced representative targets from this drone's search waypoints
    n = len(wps_ne)
    if n >= kits:
        idxs = [int(round(i * (n - 1) / (kits - 1))) for i in range(kits)]
    else:
        idxs = list(range(n))
    sample_targets = [{"n": wps_ne[i][0], "e": wps_ne[i][1]} for i in idxs]
    ordered = nc.order_targets(wps_ne[-1], sample_targets)
    deliv_s = nc.delivery_seconds(wps_ne[-1], home_ne, ordered, alt, drop_alt, speed)
    total_s = search_s + deliv_s
    ret_dist = math.dist(wps_ne[-1], home_ne)
    return {
        "dist_m": search_dist + ret_dist,
        "search_dist_m": search_dist,
        "search_min": search_s / 60.0,
        "total_min": total_s / 60.0,
        "batt_pct": 100.0 * (total_s / 60.0) / NOMINAL_ENDURANCE_MIN,
    }


def _half_area_ha(rot_poly, rot_nfzs, y0, y1):
    """Fast scanline area estimate (hectares) for slice [y0, y1]."""
    samples = 16
    dy = (y1 - y0) / samples
    area_m2 = 0.0
    for i in range(samples):
        y = y0 + (i + 0.5) * dy
        segs = _scanline_intervals(rot_poly, y)
        if rot_nfzs and segs:
            cuts = [(ca, cb) for nf in rot_nfzs for ca, cb in _scanline_intervals(nf, y)]
            if cuts:
                segs = _subtract_intervals(segs, cuts)
        area_m2 += sum(b - a for a, b in segs) * dy
    return area_m2 / 1e4


def _build_qgc_plan(boundary_ll, home_ll, wps_ll, alt, speed, hold):
    """Builds exact QGroundControl .plan JSON format matching make_search_plan.py."""
    items = [nc.item(nc.TAKEOFF, home_ll[0], home_ll[1], alt),
             nc.item(nc.SPEED, p1=1, p2=speed)]
    items += [nc.item(nc.WAYPOINT, lat, lon, alt) for lat, lon in wps_ll]
    if items:
        items[-1]["p"][0] = hold
    items.append(nc.item(nc.RTL))
    return dict(
        fileType="Plan",
        groundStation="QGroundControl",
        version=1,
        geoFence=dict(version=2, circles=[], polygons=[
            dict(version=1, inclusion=True, polygon=[list(p) for p in boundary_ll])]),
        rallyPoints=dict(version=2, points=[]),
        mission=dict(version=2, firmwareType=3, vehicleType=2,
                     globalPlanAltitudeMode=1, cruiseSpeed=speed, hoverSpeed=speed,
                     plannedHomePosition=[home_ll[0], home_ll[1], 0],
                     items=[mp.qgc_item(it, i + 1) for i, it in enumerate(items)]),
    )


def _evaluate_candidate(fr, poly_ne, nfz_ne_list, router, boundary_ll, home1_ne, home2_ne,
                        angle_deg, split_frac, settings):
    a = math.radians(angle_deg)
    c, s = math.cos(a), math.sin(a)
    rot_poly = [_rot(p, c, s) for p in poly_ne]
    rot_nfzs = [[_rot(p, c, s) for p in nf] for nf in nfz_ne_list]
    lo = min(p[1] for p in rot_poly)
    hi = max(p[1] for p in rot_poly)
    y_div = lo + split_frac * (hi - lo)

    sp1_target = nc.swath(settings.alt1, settings.hfov) * (1.0 - settings.overlap / 100.0)
    sp2_target = nc.swath(settings.alt2, settings.hfov) * (1.0 - settings.overlap / 100.0)
    sp1_target = max(sp1_target, 2.0 * MIN_HALF_LANE_ONBOARD + 0.05)
    sp2_target = max(sp2_target, 2.0 * MIN_HALF_LANE_ONBOARD + 0.05)

    runs1, step1 = _build_half_lanes(rot_poly, rot_nfzs, lo, y_div, sp1_target, settings.margin, poly_ne, c, s)
    runs2, step2 = _build_half_lanes(rot_poly, rot_nfzs, y_div, hi, sp2_target, settings.margin, poly_ne, c, s)
    if not runs1 or not runs2:
        return None

    router1 = SafeRouter(poly_ne, nfz_ne_list, settings.margin, NFZ_MARGIN_M,
                         half_constraint=(c, s, y_div, -1))
    router2 = SafeRouter(poly_ne, nfz_ne_list, settings.margin, NFZ_MARGIN_M,
                         half_constraint=(c, s, y_div, +1))
    wps1_ne, pair1_ok, bad1 = _order_and_route_lanes(runs1, c, s, router1, home1_ne)
    if bad1 > 0:
        wps1_ne, pair1_ok, bad1 = _order_and_route_lanes(runs1, c, s, router, home1_ne)
    wps2_ne, pair2_ok, bad2 = _order_and_route_lanes(runs2, c, s, router2, home2_ne)
    if bad2 > 0:
        wps2_ne, pair2_ok, bad2 = _order_and_route_lanes(runs2, c, s, router, home2_ne)
    if len(wps1_ne) < 3 or len(wps2_ne) < 3:
        return None

    wps1_ll = [fr.ll(*p) for p in wps1_ne]
    wps2_ll = [fr.ll(*p) for p in wps2_ne]
    ob_sp1 = onboard_computed_spacing(wps1_ll, boundary_ll)
    ob_sp2 = onboard_computed_spacing(wps2_ll, boundary_ll)
    sp1_ok = pair1_ok and abs(ob_sp1 - step1) <= 0.6
    sp2_ok = pair2_ok and abs(ob_sp2 - step2) <= 0.6

    # Check straight-line return from last search waypoint to home (must stay inside & >= margin)
    ret1_ok = _seg_safe(wps1_ne[-1], home1_ne, poly_ne, nfz_ne_list,
                        outer_margin=settings.margin - 0.1, nfz_margin=0.0)
    ret2_ok = _seg_safe(wps2_ne[-1], home2_ne, poly_ne, nfz_ne_list,
                        outer_margin=settings.margin - 0.1, nfz_margin=0.0)

    def bad_segments_for(wps_ne, home_ne):
        full = [home_ne] + wps_ne + [home_ne]
        bad_s = []
        for i in range(1, len(full)):
            if not _seg_safe(full[i - 1], full[i], poly_ne, nfz_ne_list,
                             outer_margin=0.0, nfz_margin=0.0):
                bad_s.append((fr.ll(*full[i - 1]), fr.ll(*full[i])))
        return bad_s

    bad_segs1 = bad_segments_for(wps1_ne, home1_ne)
    bad_segs2 = bad_segments_for(wps2_ne, home2_ne)

    fd1 = min_route_fence_dist(wps1_ne, home1_ne, poly_ne)
    fd2 = min_route_fence_dist(wps2_ne, home2_ne, poly_ne)
    fence_ok_both = (fd1 >= settings.margin - 0.1) and (fd2 >= settings.margin - 0.1)

    t1 = _estimate_drone_times(wps1_ne, home1_ne, settings.alt1, settings.speed, settings.hold)
    t2 = _estimate_drone_times(wps2_ne, home2_ne, settings.alt2, settings.speed, settings.hold)
    makespan = max(t1["total_min"], t2["total_min"])

    area1 = _half_area_ha(rot_poly, rot_nfzs, lo, y_div)
    area2 = _half_area_ha(rot_poly, rot_nfzs, y_div, hi)

    return {
        "source": "new",
        "angle_deg": angle_deg,
        "angle_rad": a,
        "split_frac": split_frac,
        "y_div": y_div,
        "makespan_min": makespan,
        "bad_total": bad1 + bad2 + len(bad_segs1) + len(bad_segs2),
        "sp_ok_both": sp1_ok and sp2_ok,
        "ret_ok_both": ret1_ok and ret2_ok,
        "fence_ok_both": fence_ok_both,
        "fence_dist1": fd1,
        "fence_dist2": fd2,
        "wps1_ne": wps1_ne,
        "wps2_ne": wps2_ne,
        "wps1_ll": wps1_ll,
        "wps2_ll": wps2_ll,
        "step1": step1,
        "step2": step2,
        "ob_sp1": ob_sp1,
        "ob_sp2": ob_sp2,
        "sp1_ok": sp1_ok,
        "sp2_ok": sp2_ok,
        "pair1_ok": pair1_ok,
        "pair2_ok": pair2_ok,
        "ret1_ok": ret1_ok,
        "ret2_ok": ret2_ok,
        "bad_segs1": bad_segs1,
        "bad_segs2": bad_segs2,
        "t1": t1,
        "t2": t2,
        "area1": area1,
        "area2": area2,
        "lanes1": sum(1 for r in runs1 if r),
        "lanes2": sum(1 for r in runs2 if r),
    }


def _evaluate_old_plan(fr, poly_ne, nfz_ne_list, boundary_ll, home1, home2, home1_ne, home2_ne, settings):
    """Builds the old make_search_plan.py plan and evaluates it with the EXACT same estimator."""
    try:
        p1, info1 = mp.build(boundary_ll, home1, 0, 2, settings.alt1, settings.speed,
                             settings.hfov, settings.overlap / 100.0, settings.margin, 1.0, settings.hold)
        p2, info2 = mp.build(boundary_ll, home2, 1, 2, settings.alt2, settings.speed,
                             settings.hfov, settings.overlap / 100.0, settings.margin, 1.0, settings.hold)
    except SystemExit:
        return None
    except Exception:
        return None

    wps1_ll = [(it["params"][4], it["params"][5]) for it in p1["mission"]["items"] if it["command"] == nc.WAYPOINT]
    wps2_ll = [(it["params"][4], it["params"][5]) for it in p2["mission"]["items"] if it["command"] == nc.WAYPOINT]
    if len(wps1_ll) < 3 or len(wps2_ll) < 3:
        return None
    wps1_ne = [fr.ne(*q) for q in wps1_ll]
    wps2_ne = [fr.ne(*q) for q in wps2_ll]

    # Longest edge angle (same as nidar_core.lanes)
    k = max(range(len(poly_ne)), key=lambda i: math.dist(poly_ne[i - 1], poly_ne[i]))
    dn, de = poly_ne[k][0] - poly_ne[k - 1][0], poly_ne[k][1] - poly_ne[k - 1][1]
    ang_rad = math.atan2(de, dn)
    c, s = math.cos(ang_rad), math.sin(ang_rad)
    rot_poly = [_rot(p, c, s) for p in poly_ne]
    lo, hi = min(p[1] for p in rot_poly), max(p[1] for p in rot_poly)
    y_div = (lo + hi) / 2.0

    ob_sp1 = onboard_computed_spacing(wps1_ll, boundary_ll)
    ob_sp2 = onboard_computed_spacing(wps2_ll, boundary_ll)
    sp1_ok = abs(ob_sp1 - info1["lane"]) <= 0.6
    sp2_ok = abs(ob_sp2 - info2["lane"]) <= 0.6

    def bad_segs(wps_ne, home_ne):
        full = [home_ne] + wps_ne + [home_ne]
        out = []
        for i in range(1, len(full)):
            if not _seg_safe(full[i - 1], full[i], poly_ne, nfz_ne_list, outer_margin=0.0, nfz_margin=0.0):
                out.append((fr.ll(*full[i - 1]), fr.ll(*full[i])))
        return out

    bad_s1, bad_s2 = bad_segs(wps1_ne, home1_ne), bad_segs(wps2_ne, home2_ne)
    ret1_ok = _seg_safe(wps1_ne[-1], home1_ne, poly_ne, nfz_ne_list, outer_margin=settings.margin - 0.1, nfz_margin=0.0)
    ret2_ok = _seg_safe(wps2_ne[-1], home2_ne, poly_ne, nfz_ne_list, outer_margin=settings.margin - 0.1, nfz_margin=0.0)
    fd1 = min_route_fence_dist(wps1_ne, home1_ne, poly_ne)
    fd2 = min_route_fence_dist(wps2_ne, home2_ne, poly_ne)
    fence_ok_both = (fd1 >= settings.margin - 0.1) and (fd2 >= settings.margin - 0.1)

    t1 = _estimate_drone_times(wps1_ne, home1_ne, settings.alt1, settings.speed, settings.hold)
    t2 = _estimate_drone_times(wps2_ne, home2_ne, settings.alt2, settings.speed, settings.hold)
    return {
        "source": "old",
        "angle_deg": round(math.degrees(ang_rad) % 180.0, 1),
        "angle_rad": ang_rad,
        "split_frac": 0.5,
        "y_div": y_div,
        "makespan_min": max(t1["total_min"], t2["total_min"]),
        "bad_total": len(bad_s1) + len(bad_s2),
        "sp_ok_both": sp1_ok and sp2_ok,
        "ret_ok_both": ret1_ok and ret2_ok,
        "fence_ok_both": fence_ok_both,
        "fence_dist1": fd1,
        "fence_dist2": fd2,
        "wps1_ne": wps1_ne,
        "wps2_ne": wps2_ne,
        "wps1_ll": wps1_ll,
        "wps2_ll": wps2_ll,
        "step1": info1["lane"],
        "step2": info2["lane"],
        "ob_sp1": ob_sp1,
        "ob_sp2": ob_sp2,
        "sp1_ok": sp1_ok,
        "sp2_ok": sp2_ok,
        "pair1_ok": sp1_ok,
        "pair2_ok": sp2_ok,
        "ret1_ok": ret1_ok,
        "ret2_ok": ret2_ok,
        "bad_segs1": bad_s1,
        "bad_segs2": bad_s2,
        "t1": t1,
        "t2": t2,
        "area1": info1["area_ha"],
        "area2": info2["area_ha"],
        "lanes1": info1["lanes"],
        "lanes2": info2["lanes"],
    }


def make_dual_plans(boundary: list, home1: tuple, settings: PlanSettings,
                    out_dir: str = None, home2: tuple = None, nfz_list: list = None):
    """Optimizes lane angle (every 5 deg + edge-aligned) and >= 20 split positions.

    Also includes the old make_search_plan.py plan as a candidate when valid,
    comparing total time with the exact same estimator.
    """
    settings.validate()
    if not boundary or len(boundary) < 3:
        raise ValueError("Load a valid area boundary first.")
    nfz_list = [p for p in (nfz_list or []) if len(p) >= 3]
    if home2 is None:
        home2 = second_launch_point(home1, LAUNCH_SEP_M, 90.0)

    ok1, _ = check_launch_point(boundary, home1[0], home1[1], nfz_list)
    if not ok1:
        raise ValueError("Drone 1 launch point must be inside the area (and outside no-fly zones).")
    ok2, _ = check_launch_point(boundary, home2[0], home2[1], nfz_list)
    if not ok2:
        raise ValueError("Drone 2 launch point (3 m away) must be inside the area (and outside no-fly zones).")

    fr = nc.LocalFrame(*boundary[0])
    poly_ne = [fr.ne(*p) for p in boundary]
    nfz_ne_list = [[fr.ne(*p) for p in nf] for nf in nfz_list]
    home1_ne = fr.ne(*home1)
    home2_ne = fr.ne(*home2)
    router = SafeRouter(poly_ne, nfz_ne_list, settings.margin, NFZ_MARGIN_M)

    # 5-degree grid + exact angles parallel to every boundary edge
    edge_angles = _edge_aligned_angles_deg(poly_ne)
    angle_set = sorted({float(a) for a in range(0, 180, ANGLE_STEP_DEG)} | set(edge_angles))
    # 21 evenly spaced split positions across [0.20, 0.80]
    split_candidates = [round(0.20 + 0.60 * i / (NUM_SPLIT_POSITIONS - 1), 3)
                        for i in range(NUM_SPLIT_POSITIONS)]

    # Evaluate old make_search_plan.py candidate with the exact same estimator
    old_cand = _evaluate_old_plan(fr, poly_ne, nfz_ne_list, boundary, home1, home2, home1_ne, home2_ne, settings)
    old_total_min = old_cand["makespan_min"] if old_cand is not None else None

    candidates = []
    for angle_deg in angle_set:
        is_edge_aligned = angle_deg in edge_angles
        for frac in split_candidates:
            cand = _evaluate_candidate(
                fr, poly_ne, nfz_ne_list, router, boundary, home1_ne, home2_ne,
                angle_deg, frac, settings,
            )
            if cand is None:
                continue
            cand["is_edge_aligned"] = is_edge_aligned
            coarse_rank = (
                0 if cand["sp_ok_both"] else 1,
                cand["bad_total"],
                0 if cand["ret_ok_both"] else 1,
                0 if cand["fence_ok_both"] else 1,
                cand["makespan_min"],
            )
            candidates.append((coarse_rank, cand))

    old_valid = bool(
        old_cand is not None
        and old_cand["sp_ok_both"]
        and old_cand["bad_total"] == 0
        and old_cand["ret_ok_both"]
        and old_cand["fence_ok_both"]
    )
    if old_valid:
        old_cand["is_edge_aligned"] = True
        old_rank = (0, 0, 0, 0, old_cand["makespan_min"])
        candidates.append((old_rank, old_cand))

    if not candidates:
        raise ValueError("Area is too small or blocked by no-fly zones for these settings.")

    # Pick finalists: top 16 overall + top 8 edge-aligned + old_cand (only when valid)
    candidates.sort(key=lambda item: item[0])
    finalists = list(candidates[:16])
    seen_ids = {id(c[1]) for c in finalists}
    edge_cands = [item for item in candidates if item[1].get("is_edge_aligned")]
    for item in edge_cands[:8]:
        if id(item[1]) not in seen_ids:
            finalists.append(item)
            seen_ids.add(id(item[1]))
    if old_valid and id(old_cand) not in seen_ids:
        finalists.append((old_rank, old_cand))

    # Compare all finalists on a 2 m mine() grid (rule: 0% green, <=0.3% warn, >0.3% block, overlap block)
    best = None
    best_final_rank = None
    for coarse_rank, cand in finalists:
        cg = simulate_mine_grid(
            boundary, nfz_list, cand["wps1_ll"], cand["wps2_ll"],
            cand["ob_sp1"], cand["ob_sp2"], cand["angle_rad"], cand["y_div"],
            step_m=2.0,
        )
        gap_tier = 0 if cg["gap_pct"] == 0.0 else (1 if cg["gap_pct"] <= GAP_WARN_MAX_PCT else 2)
        final_rank = (
            coarse_rank[0],
            coarse_rank[1],
            coarse_rank[2],
            coarse_rank[3],
            0 if cg["overlap_count"] == 0 else 1,
            0 if gap_tier <= 1 else 1,        # prefer allowed (<= 0.3% gap) over blocked (> 0.3%)
            cand["makespan_min"],             # then shortest TOTAL time (includes old plan!)
            gap_tier,                         # tie-break: 0% over warn
            cg["gap_pct"],
        )
        if best_final_rank is None or final_rank < best_final_rank:
            best_final_rank = final_rank
            best = cand

    # Run exact 1 m mine() grid check on the winning plan
    grid = simulate_mine_grid(
        boundary, nfz_list, best["wps1_ll"], best["wps2_ll"],
        best["ob_sp1"], best["ob_sp2"], best["angle_rad"], best["y_div"],
        step_m=1.0,
    )

    c, s = math.cos(best["angle_rad"]), math.sin(best["angle_rad"])
    rot_poly = [_rot(p, c, s) for p in poly_ne]
    div_segs = _scanline_intervals(rot_poly, best["y_div"])
    div_lines_ll = [(fr.ll(*_unrot((a, best["y_div"]), c, s)),
                     fr.ll(*_unrot((b, best["y_div"]), c, s))) for a, b in div_segs]

    plans = {
        1: _build_qgc_plan(boundary, home1, best["wps1_ll"], settings.alt1, settings.speed, settings.hold),
        2: _build_qgc_plan(boundary, home2, best["wps2_ll"], settings.alt2, settings.speed, settings.hold),
    }

    # Build gap classification (0% = GREEN, <= 0.3% = WARN, > 0.3% = BLOCK)
    gap_pct = grid["gap_pct"]
    if grid["gap_count"] == 0:
        gap_level = "GREEN"
    elif gap_pct <= GAP_WARN_MAX_PCT:
        gap_level = "WARN"
    else:
        gap_level = "BLOCK"

    block_reasons = []
    warnings = []
    if not best["sp1_ok"]:
        block_reasons.append(f"D1 onboard spacing mismatch ({best['ob_sp1']:.1f}m vs {best['step1']:.1f}m)")
    if not best["sp2_ok"]:
        block_reasons.append(f"D2 onboard spacing mismatch ({best['ob_sp2']:.1f}m vs {best['step2']:.1f}m)")
    if best["bad_segs1"] or best["bad_segs2"]:
        block_reasons.append("Route leaves boundary or enters no-fly zone")
    if not best["ret1_ok"]:
        block_reasons.append("D1 straight return to home violates fence/NFZ")
    if not best["ret2_ok"]:
        block_reasons.append("D2 straight return to home violates fence/NFZ")
    min_fence_all = min(best["fence_dist1"], best["fence_dist2"])
    if not best["fence_ok_both"]:
        block_reasons.append(f"Closest fence distance {min_fence_all:.1f} m < {settings.margin:.1f} m")
    if grid["overlap_count"] > 0:
        block_reasons.append(f"Overlap: {grid['overlap_count']} m² ({grid['overlap_pct']:.2f}%) claimed by both drones")
    if gap_level == "BLOCK":
        block_reasons.append(f"Gap: {grid['gap_count']} m² ({gap_pct:.2f}%) > {GAP_WARN_MAX_PCT:.1f}% limit")
    elif gap_level == "WARN":
        warnings.append(f"Gap: {grid['gap_count']} m² ({gap_pct:.2f}%) <= {GAP_WARN_MAX_PCT:.1f}% (upload allowed)")
    if grid["coverage_pct"] < MIN_COVERAGE_PCT:
        block_reasons.append(f"Coverage {grid['coverage_pct']:.1f}% < {MIN_COVERAGE_PCT:.0f}%")
    if best["makespan_min"] > MAX_MINUTES:
        block_reasons.append(f"Total time {best['makespan_min']:.1f} min > {MAX_MINUTES:.0f} min limit")
    elif best["makespan_min"] > WARN_MINUTES:
        warnings.append(f"Total time {best['makespan_min']:.1f} min exceeds {WARN_MINUTES:.0f} min bonus mark")

    infos = {
        1: {
            "alt": settings.alt1, "speed": settings.speed,
            "area_ha": best["area1"], "lanes": best["lanes1"], "lane": best["step1"],
            "onboard_spacing": best["ob_sp1"], "spacing_ok": best["sp1_ok"],
            "first_pair_ok": best["pair1_ok"], "return_ok": best["ret1_ok"],
            "fence_dist_m": best["fence_dist1"], "fence_ok": best["fence_dist1"] >= settings.margin - 0.1,
            "metres": best["t1"]["dist_m"], "search_min": best["t1"]["search_min"],
            "minutes": best["t1"]["total_min"], "batt_pct": best["t1"]["batt_pct"],
            "coverage_pct": grid["coverage_pct"], "waypoints": best["wps1_ll"],
            "bad": list(range(len(best["bad_segs1"]))), "bad_segments": best["bad_segs1"],
            "home": home1,
        },
        2: {
            "alt": settings.alt2, "speed": settings.speed,
            "area_ha": best["area2"], "lanes": best["lanes2"], "lane": best["step2"],
            "onboard_spacing": best["ob_sp2"], "spacing_ok": best["sp2_ok"],
            "first_pair_ok": best["pair2_ok"], "return_ok": best["ret2_ok"],
            "fence_dist_m": best["fence_dist2"], "fence_ok": best["fence_dist2"] >= settings.margin - 0.1,
            "metres": best["t2"]["dist_m"], "search_min": best["t2"]["search_min"],
            "minutes": best["t2"]["total_min"], "batt_pct": best["t2"]["batt_pct"],
            "coverage_pct": grid["coverage_pct"], "waypoints": best["wps2_ll"],
            "bad": list(range(len(best["bad_segs2"]))), "bad_segments": best["bad_segs2"],
            "home": home2,
        },
    }

    files = {}
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
        for did in (1, 2):
            base = os.path.join(out_dir, f"search_drone{did}")
            plan_path = base + ".plan"
            with open(plan_path, "w", encoding="utf-8") as fh:
                json.dump(plans[did], fh, indent=1)
            mp.write_waypoints(base, plans[did])
            files[did] = plan_path

    # Round 4 Item 2: Whole-area polygons for D1 and D2 (exact half-plane clips)
    side1, side2 = -1, +1
    d1_area_ne = _clip_halfplane(poly_ne, c, s, best["y_div"], side1)
    d2_area_ne = _clip_halfplane(poly_ne, c, s, best["y_div"], side2)
    swapped_halves = False
    swap_time_cost_min = 0.0

    # Check if D2's whole area -> R2 cannot stay >= 20 m from D1's pad (e.g. pads inside D2's half)
    d1_area_ll = [fr.ll(*p) for p in d1_area_ne] if len(d1_area_ne) >= 3 else []
    d2_area_ll = [fr.ll(*p) for p in d2_area_ne] if len(d2_area_ne) >= 3 else []
    r2_check = suggest_d2_rally_point(
        boundary, home1, home2, nfz_list, alt_m=D2_RALLY_ALT_M,
        margin_m=max(MIN_RALLY_FENCE_DIST_M, settings.margin),
        d1_waypoints=best["wps1_ll"], d2_waypoints=best["wps2_ll"],
        d2_area=d2_area_ll,
    )
    if r2_check is None and len(d1_area_ne) >= 3 and len(d2_area_ne) >= 3:
        # Try giving D1 the half that contains the pads:
        #   1) Try the winning (angle_deg, y_div) first (instant)
        #   2) If that leaves gap > 0.3% or no R2, search edge-aligned & top angles + splits
        #      for a clean swapped plan (gap <= 0.3%, overlap == 0, valid whole-area R2).
        orig_makespan = best["makespan_min"]
        orig_split_frac = best["split_frac"]
        sw_trials = [(best["angle_deg"], best["y_div"], round(1.0 - orig_split_frac, 3))]
        sw_angles = sorted(set(edge_angles) | {float(best["angle_deg"])})
        for ang_d in sw_angles:
            ar = math.radians(ang_d)
            cc_, ss_ = math.cos(ar), math.sin(ar)
            rp_ = [_rot(p, cc_, ss_) for p in poly_ne]
            lo_, hi_ = min(p[1] for p in rp_), max(p[1] for p in rp_)
            for frac_ in (0.35, 0.42, 0.48, 0.52, 0.58, 0.65):
                sw_trials.append((ang_d, lo_ + frac_ * (hi_ - lo_), frac_))

        best_sw = None
        best_sw_rank = None
        for ang_d, yd, sf in sw_trials:
            ar = math.radians(ang_d)
            cc_, ss_ = math.cos(ar), math.sin(ar)
            sw_d2_ne = _clip_halfplane(poly_ne, cc_, ss_, yd, -1)
            if len(sw_d2_ne) < 3 or nc.inside(home1_ne, sw_d2_ne):
                continue
            sw_d1_ne = _clip_halfplane(poly_ne, cc_, ss_, yd, +1)
            if len(sw_d1_ne) < 3:
                continue
            swapped_cand = _build_swapped_candidate(
                fr, poly_ne, nfz_ne_list, router, boundary, home1_ne, home2_ne,
                ang_d, yd, settings,
            )
            if swapped_cand is None or not (swapped_cand["sp_ok_both"] and swapped_cand["fence_ok_both"]):
                continue
            swapped_cand["split_frac"] = sf
            sw_d1_ll = [fr.ll(*p) for p in sw_d1_ne]
            sw_d2_ll = [fr.ll(*p) for p in sw_d2_ne]
            # Fast 2 m grid screen first
            g2 = simulate_mine_grid(
                boundary, nfz_list, swapped_cand["wps1_ll"], swapped_cand["wps2_ll"],
                swapped_cand["ob_sp1"], swapped_cand["ob_sp2"], ar, yd, step_m=2.0,
            )
            if g2["overlap_count"] > 0 or g2["gap_pct"] > GAP_WARN_MAX_PCT:
                continue
            r2_sw = suggest_d2_rally_point(
                boundary, home1, home2, nfz_list, alt_m=D2_RALLY_ALT_M,
                margin_m=max(MIN_RALLY_FENCE_DIST_M, settings.margin),
                d1_waypoints=swapped_cand["wps1_ll"], d2_waypoints=swapped_cand["wps2_ll"],
                d2_area=sw_d2_ll,
            )
            if r2_sw is None:
                continue
            rk = (swapped_cand["makespan_min"], g2["gap_pct"])
            if best_sw_rank is None or rk < best_sw_rank:
                best_sw_rank = rk
                best_sw = (swapped_cand, sw_d1_ne, sw_d2_ne, sw_d1_ll, sw_d2_ll, ar, yd, cc_, ss_)
                # Early exit if first (same-angle) swap already passed cleanly
                if ang_d == best["angle_deg"] and yd == best["y_div"]:
                    break

        if best_sw is not None:
            swapped_cand, sw_d1_ne, sw_d2_ne, sw_d1_ll, sw_d2_ll, ar, yd, cc_, ss_ = best_sw
            sw_grid = simulate_mine_grid(
                boundary, nfz_list, swapped_cand["wps1_ll"], swapped_cand["wps2_ll"],
                swapped_cand["ob_sp1"], swapped_cand["ob_sp2"], ar, yd, step_m=1.0,
            )
            if sw_grid["overlap_count"] == 0 and sw_grid["gap_pct"] <= GAP_WARN_MAX_PCT:
                swap_time_cost_min = swapped_cand["makespan_min"] - orig_makespan
                swapped_halves = True
                best = swapped_cand
                grid = sw_grid
                d1_area_ne, d2_area_ne = sw_d1_ne, sw_d2_ne
                d1_area_ll, d2_area_ll = sw_d1_ll, sw_d2_ll
                rp_sw = [_rot(p, cc_, ss_) for p in poly_ne]
                div_segs = _scanline_intervals(rp_sw, yd)
                div_lines_ll = [(fr.ll(*_unrot((a_, yd), cc_, ss_)),
                                 fr.ll(*_unrot((b_, yd), cc_, ss_))) for a_, b_ in div_segs]
                plans = {
                    1: _build_qgc_plan(boundary, home1, best["wps1_ll"], settings.alt1, settings.speed, settings.hold),
                    2: _build_qgc_plan(boundary, home2, best["wps2_ll"], settings.alt2, settings.speed, settings.hold),
                }
                infos[1]["waypoints"] = best["wps1_ll"]
                infos[2]["waypoints"] = best["wps2_ll"]
                infos[1]["area_ha"], infos[2]["area_ha"] = best["area1"], best["area2"]
                infos[1]["lanes"], infos[2]["lanes"] = best["lanes1"], best["lanes2"]
                infos[1]["lane"], infos[2]["lane"] = best["step1"], best["step2"]
                infos[1]["onboard_spacing"], infos[2]["onboard_spacing"] = best["ob_sp1"], best["ob_sp2"]
                infos[1]["metres"], infos[2]["metres"] = best["t1"]["dist_m"], best["t2"]["dist_m"]
                infos[1]["search_min"], infos[2]["search_min"] = best["t1"]["search_min"], best["t2"]["search_min"]
                infos[1]["minutes"], infos[2]["minutes"] = best["t1"]["total_min"], best["t2"]["total_min"]
                infos[1]["batt_pct"], infos[2]["batt_pct"] = best["t1"]["batt_pct"], best["t2"]["batt_pct"]
                infos[1]["fence_dist_m"], infos[2]["fence_dist_m"] = best["fence_dist1"], best["fence_dist2"]
                min_fence_all = min(best["fence_dist1"], best["fence_dist2"])
                if out_dir:
                    for did in (1, 2):
                        base = os.path.join(out_dir, f"search_drone{did}")
                        with open(base + ".plan", "w", encoding="utf-8") as fh:
                            json.dump(plans[did], fh, indent=1)
                        mp.write_waypoints(base, plans[did])

    return {
        "plans": plans, "infos": infos,
        "source": best["source"],
        "angle_deg": best["angle_deg"], "split_frac": best["split_frac"],
        "y_div": best["y_div"],
        "div_lines_ll": div_lines_ll,
        "d1_area_ll": d1_area_ll, "d2_area_ll": d2_area_ll,
        "swapped_halves": swapped_halves,
        "swap_time_cost_min": swap_time_cost_min,
        "makespan_min": best["makespan_min"],
        "old_total_min": old_total_min,
        "old_valid": old_valid,
        "min_fence_dist_m": min_fence_all,
        "gap_level": gap_level,
        "grid": grid,
        "block_reasons": block_reasons, "warnings": warnings,
        "blocked": bool(block_reasons), "any_bad": bool(block_reasons),
        "bad_legs": {1: infos[1]["bad"], 2: infos[2]["bad"]},
        "home1": home1, "home2": home2, "files": files,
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
            self.plan_wp_count = None
            self.plan_alt_m = None
            self.plan_csum = None
            self.expected_wp_count = None
            self.expected_alt_m_plan = None
            self.expected_csum = None
            self.bays_closed = None
            self.cam_fps = None
            self.camera_alert = False
            self.last_st_time = None
            self.rally_uploaded = None
            self.rally_info = None
            self.rally_dist_m = None
            self.rally_clear_confirmed = False
            self.rally_point = None
            self.rally_path_dist_m = None
            self.highest_obstacle_m = None   # Decision 3: must be filled in on PLAN page
            self.pad_wait_point = None       # Round 3 Item 5: pre-planned (lat, lon)
            self.pad_wait_sent_ok = None     # None/True/False
            self.pad_wait_info = None
            self.connected_requested = True  # False when slot intentionally disconnected
            self.identity_error = None       # Duplicate sysid / unknown sysid / non-ArduCopter
            self.launch_moved_changed = False
            self.launch_moved_msg = None
            self.rtk_base_connected = False
            self.rtk_base_ready = False
            self.rtk_last_corr_mono = None
            self.rtk_status_text = "NO BASE"
            self.rtk_allow_no_rtk = False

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
                "plan_wp_count": self.plan_wp_count,
                "plan_alt_m": self.plan_alt_m,
                "plan_csum": self.plan_csum,
                "expected_wp_count": self.expected_wp_count,
                "expected_alt_m_plan": self.expected_alt_m_plan,
                "expected_csum": self.expected_csum,
                "bays_closed": self.bays_closed,
                "cam_fps": self.cam_fps,
                "camera_alert": self.camera_alert,
                "last_st_time": self.last_st_time,
                "rally_uploaded": self.rally_uploaded,
                "rally_info": self.rally_info,
                "rally_dist_m": self.rally_dist_m,
                "rally_clear_confirmed": self.rally_clear_confirmed,
                "rally_point": self.rally_point,
                "rally_path_dist_m": self.rally_path_dist_m,
                "highest_obstacle_m": self.highest_obstacle_m,
                "pad_wait_point": self.pad_wait_point,
                "pad_wait_sent_ok": self.pad_wait_sent_ok,
                "pad_wait_info": self.pad_wait_info,
                "connected_requested": self.connected_requested,
                "identity_error": self.identity_error,
                "launch_moved_changed": self.launch_moved_changed,
                "launch_moved_msg": self.launch_moved_msg,
                "rtk_base_connected": self.rtk_base_connected,
                "rtk_base_ready": self.rtk_base_ready,
                "rtk_corr_age_s": (now - self.rtk_last_corr_mono) if self.rtk_last_corr_mono is not None else None,
                "rtk_status_text": self.rtk_status_text,
                "rtk_allow_no_rtk": self.rtk_allow_no_rtk,
            }


def evaluate_drone_checks(snap: dict, peer_snap: dict, expected_alt_m: float,
                          expected_speed_mps: float):
    out = []
    age = snap["link_age_s"]
    params = snap["params"]

    if snap.get("identity_error"):
        out.append(("link", "Link", "RED", snap["identity_error"]))
    elif age is None:
        if snap["wrong_sysid"] is not None:
            out.append(("link", "Link", "RED", f"wrong sysid {snap['wrong_sysid']}"))
        elif not snap.get("connected_requested", True):
            out.append(("link", "Link", "GREY", "NOT CONNECTED"))
        else:
            out.append(("link", "Link", "GREY", "no data"))
    elif age <= LINK_TIMEOUT_S:
        out.append(("link", "Link", "GREEN", f"OK (sysid {snap['sysid']}, {age:.1f}s)"))
    else:
        out.append(("link", "Link", "RED", f"LOST ({age:.0f}s ago)"))

    fix = snap["gps_fix"]
    if fix is None:
        out.append(("gps", "GPS / RTK", "GREY", "no data"))
    else:
        out.append(("gps", "GPS / RTK", "GREEN" if fix >= 3 else "RED", GPS_FIX_TYPES.get(fix, f"FIX_{fix}")))

    sats = snap["satellites"]
    if sats is None:
        out.append(("sats", "Satellites", "GREY", "no data"))
    else:
        out.append(("sats", "Satellites", "GREEN" if sats >= MIN_SATS else "RED", f"{sats} (need >= {MIN_SATS})"))

    bp = snap["battery_pct"]
    if bp is None:
        out.append(("battery", "Battery", "GREY", "no data"))
    else:
        vstr = f" ({snap['battery_v']:.1f}V)" if snap["battery_v"] is not None else ""
        out.append(("battery", "Battery", "GREEN" if bp >= MIN_BATTERY_PCT else "RED",
                    f"{bp}%{vstr} (need >= {MIN_BATTERY_PCT}%)"))

    fe, ft, fa = params.get("FENCE_ENABLE"), params.get("FENCE_TYPE"), params.get("FENCE_ACTION")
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
        out.append(("fence", "Fence", "RED" if problems else "GREEN",
                    ", ".join(problems) if problems else f"ON, TYPE={ft_i}, ACTION={int(fa)}"))

    fam = params.get("FENCE_ALT_MAX")
    need_alt = (expected_alt_m + 5.0) if expected_alt_m is not None else None
    if fam is None or need_alt is None:
        out.append(("fence_alt", "FENCE_ALT_MAX", "GREY", "no data"))
    else:
        out.append(("fence_alt", "FENCE_ALT_MAX", "GREEN" if fam >= need_alt else "RED",
                    f"{fam:.0f} m (need >= {need_alt:.0f} m)"))

    ws = params.get("WPNAV_SPEED")
    if ws is None or expected_speed_mps is None:
        out.append(("wpnav_speed", "WPNAV_SPEED", "GREY", "no data"))
    else:
        want_cms = expected_speed_mps * 100.0
        out.append(("wpnav_speed", "WPNAV_SPEED",
                    "GREEN" if abs(ws - want_cms) <= SPEED_TOL_CMS else "RED",
                    f"{ws:.0f} cm/s (plan {want_cms:.0f} cm/s)"))

    ra = params.get("RTL_ALT")
    ra_peer = peer_snap["params"].get("RTL_ALT") if peer_snap else None
    did = snap["drone_id"]
    want_ra = EXPECTED_RTL_ALT_CM.get(did)
    obs_m = snap.get("highest_obstacle_m")
    if ra is None:
        out.append(("rtl_alt", "RTL_ALT", "GREY", "no data"))
    elif ra <= 0:
        out.append(("rtl_alt", "RTL_ALT", "RED", f"{ra:.0f} cm (must be > 0)"))
    elif want_ra is not None and abs(ra - want_ra) > 50.0:
        out.append(("rtl_alt", "RTL_ALT", "RED",
                    f"{ra / 100:.0f} m (need {want_ra / 100:.0f} m)"))
    elif ra_peer is not None and int(round(ra)) == int(round(ra_peer)):
        out.append(("rtl_alt", "RTL_ALT", "RED", f"{ra / 100:.0f} m (SAME as peer!)"))
    elif obs_m is None:
        out.append(("rtl_alt", "RTL_ALT", "RED",
                    f"{ra / 100:.0f} m (enter Highest obstacle on PLAN)"))
    elif ra / 100.0 < obs_m + MIN_OBSTACLE_CLEAR_M:
        out.append(("rtl_alt", "RTL_ALT", "RED",
                    f"{ra / 100:.0f} m < obs {obs_m:.1f}+5m — layer design CANNOT be used"))
    else:
        out.append(("rtl_alt", "RTL_ALT", "GREEN",
                    f"{ra / 100:.0f} m (obs {obs_m:.1f} m, +{ra / 100.0 - obs_m:.1f} m clear)"))

    po = snap["plan_ok"]
    p_cnt, p_alt, p_csum = snap.get("plan_wp_count"), snap.get("plan_alt_m"), snap.get("plan_csum")
    e_cnt, e_alt, e_csum = snap.get("expected_wp_count"), snap.get("expected_alt_m_plan"), snap.get("expected_csum")
    if snap.get("launch_moved_changed"):
        out.append(("plan_ok", "Plan OK", "RED",
                    snap.get("launch_moved_msg") or "LAUNCH POSITION CHANGED — remake & upload"))
    elif po is None:
        out.append(("plan_ok", "Plan OK", "GREY", "no data"))
    elif not po:
        out.append(("plan_ok", "Plan OK", "RED", snap["plan_info"] or "FAIL"))
    elif e_csum is not None:
        # Round 4 Item 4: strict height, waypoint count & checksum comparison vs app plan
        if p_csum is None or p_cnt is None or p_alt is None:
            out.append(("plan_ok", "Plan OK", "RED",
                        f"waiting for route checksum ({snap['plan_info'] or 'old msg'})"))
        else:
            mism = []
            if abs(p_alt - e_alt) > 0.5:
                mism.append(f"alt {p_alt:.0f}m vs {e_alt:.0f}m")
            if p_cnt != e_cnt:
                mism.append(f"{p_cnt} vs {e_cnt} pts")
            if p_csum != e_csum:
                mism.append(f"csum {p_csum}!={e_csum}")
            if mism:
                out.append(("plan_ok", "Plan OK", "RED", "WRONG ROUTE: " + ", ".join(mism)))
            else:
                out.append(("plan_ok", "Plan OK", "GREEN",
                            f"{p_cnt} pts, {p_alt:.0f} m, #{p_csum}"))
    else:
        detail = (f"{p_cnt} pts, {p_alt:.0f} m, #{p_csum}"
                  if (p_cnt is not None and p_alt is not None and p_csum is not None)
                  else (snap["plan_info"] or "OK"))
        out.append(("plan_ok", "Plan OK", "GREEN", detail))

    bc = snap["bays_closed"]
    if bc is None:
        out.append(("bays", "Bays Closed", "GREY", "no data"))
    else:
        out.append(("bays", "Bays Closed", "GREEN" if bc else "RED",
                    "bays closed" if bc else "servo outputs refused"))

    fps = snap["cam_fps"]
    if snap["camera_alert"]:
        out.append(("camera", "Camera", "RED", "NO CAMERA PICTURES"))
    elif fps is None:
        out.append(("camera", "Camera", "GREY", "no data"))
    else:
        out.append(("camera", "Camera", "GREEN" if fps > 0.0 else "RED",
                    f"OK ({fps:.1f} fps)" if fps > 0.0 else "0.0 fps (no pictures)"))

    # Stage 1 ABORT separation checks: RTL_LOIT_TIME + D2 Rally Point
    did = snap["drone_id"]
    want_loit = EXPECTED_RTL_LOIT_MS.get(did)
    loit = params.get("RTL_LOIT_TIME")
    if loit is None:
        out.append(("rtl_loit", "RTL_LOIT_TIME", "GREY", "no data"))
    elif want_loit is not None and abs(loit - want_loit) <= 100.0:
        out.append(("rtl_loit", "RTL_LOIT_TIME", "GREEN", f"{loit / 1000.0:.0f} s"))
    else:
        out.append(("rtl_loit", "RTL_LOIT_TIME", "RED",
                    f"{loit / 1000.0:.0f} s (need {want_loit / 1000.0:.0f} s)"))

    if did == 1:
        if snap.get("rally_uploaded") is False:
            out.append(("rally_pt", "ABORT Rally", "RED", snap.get("rally_info") or "D1 must have NO rally"))
        else:
            out.append(("rally_pt", "ABORT Rally", "GREEN", "None (D1 uses pad)"))
    else:
        rih = params.get("RALLY_INCL_HOME")
        rlk = params.get("RALLY_LIMIT_KM")
        rdist = snap.get("rally_dist_m")
        problems = []
        if rih is None or rlk is None:
            miss = [n for n in ("RALLY_INCL_HOME", "RALLY_LIMIT_KM") if n not in params]
            out.append(("rally_pt", "D2 Rally", "GREY", f"waiting ({', '.join(miss)})"))
        else:
            if int(round(rih)) != 0:
                problems.append(f"RALLY_INCL_HOME={int(rih)} (need 0)")
            if rdist is not None and rlk * 1000.0 < rdist + 20.0:
                problems.append(f"LIMIT {rlk * 1000:.0f}m < {rdist + 20:.0f}m")
            if snap.get("rally_uploaded") is not True:
                problems.append(snap.get("rally_info") or "not uploaded")
            if not snap.get("rally_clear_confirmed"):
                problems.append("ground not confirmed clear")
            if problems:
                out.append(("rally_pt", "D2 Rally", "RED", "; ".join(problems)))
            else:
                out.append(("rally_pt", "D2 Rally", "GREEN",
                            snap.get("rally_info") or f"OK ({rdist or 0:.0f} m from pad)"))

    # Round 3 Item 5: Pre-planned pad wait point
    pw_ok = snap.get("pad_wait_sent_ok")
    if pw_ok is None:
        out.append(("pad_wait", "Pad Wait Pt", "RED", snap.get("pad_wait_info") or "not planned / sent"))
    elif pw_ok:
        out.append(("pad_wait", "Pad Wait Pt", "GREEN", snap.get("pad_wait_info") or "OK"))
    else:
        out.append(("pad_wait", "Pad Wait Pt", "RED", snap.get("pad_wait_info") or "invalid / not ACKed"))

    # Stage 2 RTK corrections check
    r_conn = snap.get("rtk_base_connected", False)
    r_ready = snap.get("rtk_base_ready", False)
    r_age = snap.get("rtk_corr_age_s")
    r_allow = snap.get("rtk_allow_no_rtk", False)
    if r_ready and r_age is not None and r_age < 3.0:
        out.append(("rtk", "RTK corrections", "GREEN", f"OK ({r_age:.1f}s old)"))
    elif r_allow:
        out.append(("rtk", "RTK corrections", "GREEN", "ACCEPTED (no RTK)"))
    elif r_conn and (snap.get("rtk_status_text") == "CORRECTIONS LOST" or (r_age is not None and r_age >= 3.0)):
        out.append(("rtk", "RTK corrections", "RED", "CORRECTIONS LOST"))
    elif r_conn:
        out.append(("rtk", "RTK corrections", "GREY", snap.get("rtk_status_text") or "SURVEYING"))
    else:
        out.append(("rtk", "RTK corrections", "GREY", "NO BASE (accept below or connect)"))

    return out


# ---------------------------------------------------------------------------
# Round 4 Item 4: Plan checksum & repeated PL status message parser
# ---------------------------------------------------------------------------
_RE_PL = re.compile(r"^PL\s+n=(\d+)\s+z=(\d+(?:\.\d+)?)\s+c=([0-9a-fA-F]{8})\s+b=([01?])$")
_RE_PL_NONE = re.compile(r"^PL\s+none\s+b=([01?])$")


def parse_nidar_plan_body(body: str):
    """Parses repeated 5 s 'PL ...' statustext body (after stripping 'NIDAR ')."""
    m = _RE_PL.match(body.strip())
    if m:
        b = m.group(4)
        return {
            "has_plan": True,
            "wp_count": int(m.group(1)),
            "alt_m": float(m.group(2)),
            "csum": m.group(3).lower(),
            "bays_closed": True if b == "1" else (False if b == "0" else None),
        }
    m2 = _RE_PL_NONE.match(body.strip())
    if m2:
        b = m2.group(1)
        return {
            "has_plan": False,
            "wp_count": None,
            "alt_m": None,
            "csum": None,
            "bays_closed": True if b == "1" else (False if b == "0" else None),
        }
    return None


def plan_spec_from_qgc(plan: dict):
    """Computes (wp_count, alt_m, csum) matching onboard_mission.py's load_plan()."""
    if not plan or "mission" not in plan:
        return None
    items = plan["mission"].get("items", [])
    end = next((n for n, it in enumerate(items) if it.get("command") == nc.RTL), None)
    if end is not None:
        items = items[:end + 1]
    wps = [it for it in items if it.get("command") == nc.WAYPOINT]
    if not wps:
        return None
    wps_ll = [(float(it["params"][4]), float(it["params"][5])) for it in wps]
    alt_m = float(wps[-1].get("Altitude", wps[-1]["params"][6]))
    return {
        "wp_count": len(wps_ll),
        "alt_m": alt_m,
        "csum": nc.plan_checksum(wps_ll, alt_m),
    }


# ---------------------------------------------------------------------------
# Round 4 Item 2: Whole-Area Polygon & Convex Hull Helpers
# ---------------------------------------------------------------------------
def _clip_halfplane(poly_ne, c, s, y_div, side):
    """Sutherland-Hodgman clip of poly_ne to half-plane side*(y_rot - y_div) >= 0."""
    if not poly_ne:
        return []

    def y_signed(p):
        return side * ((-p[0] * s + p[1] * c) - y_div)

    out = []
    n = len(poly_ne)
    for i in range(n):
        a = poly_ne[i - 1]
        b = poly_ne[i]
        da, db = y_signed(a), y_signed(b)
        a_in, b_in = da >= 0.0, db >= 0.0
        if a_in and b_in:
            out.append(b)
        elif a_in and not b_in:
            t = da / (da - db) if (da - db) != 0 else 0.0
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        elif not a_in and b_in:
            t = da / (da - db) if (da - db) != 0 else 0.0
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
            out.append(b)
    return out


def _convex_hull(pts):
    """Monotone chain convex hull of 2D points."""
    uniq = sorted(set((float(p[0]), float(p[1])) for p in pts))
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


def _d2_area_rally_clearance_to_h1(d2_area_ne, r2_ne, h1_ne):
    """Exact minimum distance from H1 to ANY straight line from ANY point in D2's
    whole area polygon to R2 (0.0 if H1 is inside hull(A2 U {R2}))."""
    if not d2_area_ne:
        return math.dist(h1_ne, r2_ne)
    hull = _convex_hull(list(d2_area_ne) + [r2_ne])
    if len(hull) < 3:
        return min(nc.seg_dist(h1_ne, p, r2_ne) for p in d2_area_ne)
    if nc.inside(h1_ne, hull):
        return 0.0
    return nc.edge_dist(h1_ne, hull)


def _point_to_poly_clearance(p, poly_ne):
    """Signed-like clearance: 0.0 if inside poly_ne, else min distance to boundary."""
    if not poly_ne or len(poly_ne) < 3:
        return float("inf")
    if nc.inside(p, poly_ne):
        return 0.0
    return nc.edge_dist(p, poly_ne)


def _seg_crosses_poly(a, b, poly_ne):
    """True if segment a-b intersects or enters poly_ne."""
    if not poly_ne or len(poly_ne) < 3:
        return False
    if nc.inside(a, poly_ne) or nc.inside(b, poly_ne):
        return True
    mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
    if nc.inside(mid, poly_ne):
        return True
    for i in range(len(poly_ne)):
        if _seg_to_seg_dist(a, b, poly_ne[i - 1], poly_ne[i]) == 0.0:
            return True
    return False


def _build_swapped_candidate(fr, poly_ne, nfz_ne_list, router, boundary_ll,
                             home1_ne, home2_ne, angle_deg, y_div, settings):
    """Re-plans lanes with D1 assigned to +1 half (>= y_div) and D2 to -1 half (<= y_div)."""
    a = math.radians(angle_deg)
    c, s = math.cos(a), math.sin(a)
    rot_poly = [_rot(p, c, s) for p in poly_ne]
    rot_nfzs = [[_rot(p, c, s) for p in nf] for nf in nfz_ne_list]
    lo = min(p[1] for p in rot_poly)
    hi = max(p[1] for p in rot_poly)
    sp1_t = max(nc.swath(settings.alt1, settings.hfov) * (1.0 - settings.overlap / 100.0),
                2.0 * MIN_HALF_LANE_ONBOARD + 0.05)
    sp2_t = max(nc.swath(settings.alt2, settings.hfov) * (1.0 - settings.overlap / 100.0),
                2.0 * MIN_HALF_LANE_ONBOARD + 0.05)
    runs1, step1 = _build_half_lanes(rot_poly, rot_nfzs, y_div, hi, sp1_t, settings.margin, poly_ne, c, s)
    runs2, step2 = _build_half_lanes(rot_poly, rot_nfzs, lo, y_div, sp2_t, settings.margin, poly_ne, c, s)
    if not runs1 or not runs2:
        return None
    r1 = SafeRouter(poly_ne, nfz_ne_list, settings.margin, NFZ_MARGIN_M, half_constraint=(c, s, y_div, +1))
    r2 = SafeRouter(poly_ne, nfz_ne_list, settings.margin, NFZ_MARGIN_M, half_constraint=(c, s, y_div, -1))
    wps1_ne, pair1_ok, bad1 = _order_and_route_lanes(runs1, c, s, r1, home1_ne)
    if bad1 > 0:
        wps1_ne, pair1_ok, bad1 = _order_and_route_lanes(runs1, c, s, router, home1_ne)
    wps2_ne, pair2_ok, bad2 = _order_and_route_lanes(runs2, c, s, r2, home2_ne)
    if bad2 > 0:
        wps2_ne, pair2_ok, bad2 = _order_and_route_lanes(runs2, c, s, router, home2_ne)
    if len(wps1_ne) < 3 or len(wps2_ne) < 3:
        return None
    wps1_ll = [fr.ll(*p) for p in wps1_ne]
    wps2_ll = [fr.ll(*p) for p in wps2_ne]
    ob_sp1 = onboard_computed_spacing(wps1_ll, boundary_ll)
    ob_sp2 = onboard_computed_spacing(wps2_ll, boundary_ll)
    sp1_ok = pair1_ok and abs(ob_sp1 - step1) <= 0.6
    sp2_ok = pair2_ok and abs(ob_sp2 - step2) <= 0.6
    fd1 = min_route_fence_dist(wps1_ne, home1_ne, poly_ne)
    fd2 = min_route_fence_dist(wps2_ne, home2_ne, poly_ne)
    t1 = _estimate_drone_times(wps1_ne, home1_ne, settings.alt1, settings.speed, settings.hold)
    t2 = _estimate_drone_times(wps2_ne, home2_ne, settings.alt2, settings.speed, settings.hold)
    return {
        "source": "new_swapped",
        "angle_deg": angle_deg, "angle_rad": a, "y_div": y_div,
        "split_frac": 0.5,
        "makespan_min": max(t1["total_min"], t2["total_min"]),
        "sp_ok_both": sp1_ok and sp2_ok,
        "fence_ok_both": (fd1 >= settings.margin - 0.1) and (fd2 >= settings.margin - 0.1),
        "fence_dist1": fd1, "fence_dist2": fd2,
        "wps1_ne": wps1_ne, "wps2_ne": wps2_ne,
        "wps1_ll": wps1_ll, "wps2_ll": wps2_ll,
        "step1": step1, "step2": step2, "ob_sp1": ob_sp1, "ob_sp2": ob_sp2,
        "t1": t1, "t2": t2,
        "area1": _half_area_ha(rot_poly, rot_nfzs, y_div, hi),
        "area2": _half_area_ha(rot_poly, rot_nfzs, lo, y_div),
        "lanes1": sum(1 for r in runs1 if r),
        "lanes2": sum(1 for r in runs2 if r),
    }


# ---------------------------------------------------------------------------
# D2 ABORT Rally Point Helpers (Stage 1 Round 2 Decision 4 + Round 4 Item 2)
# ---------------------------------------------------------------------------
def _min_dist_to_d1_corridor(rp_ne, h1_ne, d1_pts_ne):
    """Smallest sideways distance from rp_ne to every straight line between
    D1's possible positions (waypoints / sample grid) and D1's pad."""
    if not d1_pts_ne:
        return math.dist(rp_ne, h1_ne)
    return min(nc.seg_dist(rp_ne, q, h1_ne) for q in d1_pts_ne)


def validate_d2_rally_point(rally_ll, boundary, home1, home2, nfz_list=None,
                            margin_m: float = MIN_RALLY_FENCE_DIST_M,
                            rally_limit_km=None, d1_waypoints=None, d2_area=None):
    """Validate D2's ABORT rally point:
      - inside boundary, >= max(5 m, margin) inside fence
      - >= 20 m from both pads
      - outside all no-fly zones (+ margin)
      - >= 20 m sideways from every straight line between D1's positions and D1's pad
      - if d2_area given: every straight line from ANY point in D2's WHOLE area to R2
        must stay >= 20 m from D1's pad
      - within RALLY_LIMIT_KM
    """
    if not rally_ll or not boundary or not home1 or not home2:
        return False, "Missing rally point, boundary, or pad coordinates", None, None
    fr = nc.LocalFrame(*home1)
    rp = fr.ne(*rally_ll)
    h1 = fr.ne(*home1)
    h2 = fr.ne(*home2)
    b_ne = [fr.ne(*p) for p in boundary]
    d1 = math.dist(rp, h1)
    d2 = math.dist(rp, h2)
    d_pad = min(d1, d2)
    d_fence = nc.edge_dist(rp, b_ne)
    if not nc.inside(rp, b_ne):
        return False, "Rally point is OUTSIDE the boundary", d_pad, 0.0
    if d_pad < MIN_RALLY_PAD_DIST_M:
        return False, f"Rally point too close to pads ({d_pad:.1f} m < {MIN_RALLY_PAD_DIST_M:.0f} m)", d_pad, d_fence
    need_fence = max(MIN_RALLY_FENCE_DIST_M, margin_m)
    if d_fence < need_fence:
        return False, f"Rally point too close to fence ({d_fence:.1f} m < {need_fence:.0f} m)", d_pad, d_fence
    for idx, nf in enumerate(nfz_list or []):
        nf_ne = [fr.ne(*p) for p in nf]
        if len(nf_ne) >= 3 and (nc.inside(rp, nf_ne) or nc.edge_dist(rp, nf_ne) < NFZ_MARGIN_M):
            return False, f"Rally point inside/too close to no-fly zone #{idx + 1}", d_pad, d_fence
    if d1_waypoints:
        # Sample along D1 route segments too so every possible D1 position is covered
        d1_pts = []
        wps_ne = [fr.ne(*p) for p in d1_waypoints]
        d1_pts.extend(wps_ne)
        for a, b in zip(wps_ne, wps_ne[1:]):
            L = math.dist(a, b)
            steps = max(1, int(L // 15.0))
            for k in range(1, steps):
                u = k / steps
                d1_pts.append((a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])))
        d_corr = _min_dist_to_d1_corridor(rp, h1, d1_pts)
        if d_corr < MIN_RALLY_D1_PATH_DIST_M:
            return False, f"Too close to D1's way home ({d_corr:.1f} m < {MIN_RALLY_D1_PATH_DIST_M:.0f} m)", d_pad, d_fence
    if d2_area and len(d2_area) >= 3:
        d2_area_ne = [fr.ne(*p) for p in d2_area]
        d_h1_area = _d2_area_rally_clearance_to_h1(d2_area_ne, rp, h1)
        if d_h1_area < MIN_RALLY_PAD_DIST_M:
            return False, f"D2 area->R2 passes {d_h1_area:.1f} m from D1 pad (< {MIN_RALLY_PAD_DIST_M:.0f} m)", d_pad, d_fence
    if rally_limit_km is not None and d2 > rally_limit_km * 1000.0 - 5.0:
        return False, f"Rally point exceeds RALLY_LIMIT_KM ({d2:.0f} m vs {rally_limit_km * 1000:.0f} m)", d_pad, d_fence
    return True, f"OK ({d_pad:.1f} m from pads, {d_fence:.1f} m from fence)", d_pad, d_fence


def suggest_d2_rally_point(boundary, home1, home2, nfz_list=None, alt_m: float = D2_RALLY_ALT_M,
                           margin_m: float = MIN_RALLY_FENCE_DIST_M,
                           d1_waypoints=None, d2_waypoints=None, d2_area=None):
    """Suggest a valid clear rally point for D2:
      - >= 20 m from both pads & >= 20 m sideways from every D1 straight line home
      - if d2_area provided: every straight line from ANY point in D2's whole area to R2
        stays >= 20 m from D1's pad
      - >= max(5 m, margin) inside fence & outside NFZs
      - prefers D2's side of the field (closest to D2 centroid while near H2)
    Returns (lat, lon, D2_RALLY_ALT_M) or None if no spot fits.
    """
    if not boundary or not home1 or not home2:
        return None
    fr = nc.LocalFrame(*home1)
    h1 = fr.ne(*home1)
    h2 = fr.ne(*home2)
    b_ne = [fr.ne(*p) for p in boundary]
    min_n, max_n = min(p[0] for p in b_ne), max(p[0] for p in b_ne)
    min_e, max_e = min(p[1] for p in b_ne), max(p[1] for p in b_ne)
    d2_ctr = None
    if d2_waypoints:
        d2_ne = [fr.ne(*p) for p in d2_waypoints]
        d2_ctr = (sum(p[0] for p in d2_ne) / len(d2_ne), sum(p[1] for p in d2_ne) / len(d2_ne))
    d1_ctr = None
    if d1_waypoints:
        d1_ne = [fr.ne(*p) for p in d1_waypoints]
        d1_ctr = (sum(p[0] for p in d1_ne) / len(d1_ne), sum(p[1] for p in d1_ne) / len(d1_ne))

    best = None
    best_score = float("inf")
    step = 8.0
    n = min_n + margin_m
    while n <= max_n - margin_m:
        e = min_e + margin_m
        while e <= max_e - margin_m:
            cand_ll = fr.ll(n, e)
            ok, _, _, _ = validate_d2_rally_point(
                cand_ll, boundary, home1, home2, nfz_list, margin_m,
                d1_waypoints=d1_waypoints, d2_area=d2_area,
            )
            if ok:
                d_h2 = math.dist((n, e), h2)
                side_pen = 0.0
                if d2_ctr and d1_ctr:
                    if math.dist((n, e), d2_ctr) > math.dist((n, e), d1_ctr):
                        side_pen = 1000.0
                score = side_pen + d_h2
                if score < best_score:
                    best_score = score
                    best = (cand_ll[0], cand_ll[1], float(alt_m))
            e += step
        n += step
    return best


def suggest_pad_wait_points(boundary, home1, home2, nfz_list=None,
                            d1_waypoints=None, d2_waypoints=None, margin_m: float = 5.0,
                            d1_area=None, d2_area=None):
    """Round 3 Item 5 + Round 4 Item 2: Pick (w1, w2) pad wait points BEFORE take-off:
      - both inside fence by >= margin_m & outside NFZs
      - each >= 25 m from BOTH pads
      - >= 25 m from EACH OTHER
      - W1 on D1's side, >= 20 m from D2's WHOLE area polygon (if d2_area provided)
        and D1's straight line to W1 must NOT cross D2's area
      - D2's wait point >= 20 m sideways from every D1 straight line home
    Returns (dict {1: (lat, lon), 2: (lat, lon)} or None, ok: bool, msg: str).
    """
    if not boundary or not home1 or not home2:
        return None, False, "Missing boundary or pad coordinates"
    fr = nc.LocalFrame(*home1)
    h1 = fr.ne(*home1)
    h2 = fr.ne(*home2)
    b_ne = [fr.ne(*p) for p in boundary]
    nfzs_ne = [[fr.ne(*p) for p in nf] for nf in (nfz_list or []) if len(nf) >= 3]
    d1_area_ne = [fr.ne(*p) for p in d1_area] if (d1_area and len(d1_area) >= 3) else None
    d2_area_ne = [fr.ne(*p) for p in d2_area] if (d2_area and len(d2_area) >= 3) else None
    d1_pts = []
    if d1_waypoints:
        wps_ne = [fr.ne(*p) for p in d1_waypoints]
        d1_pts.extend(wps_ne)
        for a, b in zip(wps_ne, wps_ne[1:]):
            L = math.dist(a, b)
            steps = max(1, int(L // 15.0))
            for k in range(1, steps):
                u = k / steps
                d1_pts.append((a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])))

    min_n, max_n = min(p[0] for p in b_ne), max(p[0] for p in b_ne)
    min_e, max_e = min(p[1] for p in b_ne), max(p[1] for p in b_ne)
    cands = []
    step = 10.0
    n = min_n + margin_m
    while n <= max_n - margin_m:
        e = min_e + margin_m
        while e <= max_e - margin_m:
            p = (n, e)
            if (nc.inside(p, b_ne) and nc.edge_dist(p, b_ne) >= margin_m
                    and min(math.dist(p, h1), math.dist(p, h2)) >= MIN_PAD_WAIT_PAD_DIST_M):
                if all((not nc.inside(p, nf)) and nc.edge_dist(p, nf) >= NFZ_MARGIN_M for nf in nfzs_ne):
                    cands.append(p)
            e += step
        n += step
    if not cands:
        return None, False, "NO VALID PAD WAIT POINTS: field too small for >= 25 m from pads"

    d1_ref = fr.ne(*d1_waypoints[-1]) if d1_waypoints else h1
    d2_ref = fr.ne(*d2_waypoints[-1]) if d2_waypoints else h2
    # Round 4 Item 2: W1 MUST be on D1's side, >= 20 m from D2's WHOLE area,
    # and D1's straight line from D1's waypoints/area to W1 must not cross D2's area.
    w1_valid = list(cands)
    if d2_area_ne is not None:
        w1_filtered = []
        for p in cands:
            if _point_to_poly_clearance(p, d2_area_ne) < MIN_RALLY_PAD_DIST_M:
                continue
            if d1_area_ne is not None and not nc.inside(p, d1_area_ne):
                continue
            if _seg_crosses_poly(d1_ref, p, d2_area_ne):
                continue
            w1_filtered.append(p)
        if not w1_filtered:
            return None, False, "NO VALID D1 PAD WAIT: none is >= 20 m from D2's whole area on D1's side"
        w1_valid = w1_filtered
    w1_cands = sorted(w1_valid, key=lambda p: math.dist(p, h1) + 0.3 * math.dist(p, d1_ref))[:20]

    w2_valid = [
        p for p in cands
        if (not d1_pts or _min_dist_to_d1_corridor(p, h1, d1_pts) >= MIN_RALLY_D1_PATH_DIST_M)
    ]
    if not w2_valid:
        return None, False, "NO VALID D2 PAD WAIT: none is >= 20 m from D1's way home"
    w2_cands = sorted(w2_valid, key=lambda p: math.dist(p, h2) + 0.3 * math.dist(p, d2_ref))[:20]

    best_pair = None
    best_score = float("inf")
    for w1 in w1_cands:
        for w2 in w2_cands:
            if math.dist(w1, w2) < MIN_PAD_WAIT_SEP_M:
                continue
            sc = math.dist(w1, h1) + math.dist(w2, h2) + 0.25 * (math.dist(w1, d1_ref) + math.dist(w2, d2_ref))
            if sc < best_score:
                best_score = sc
                best_pair = (w1, w2)
    if best_pair is None:
        return None, False, "NO VALID PAD WAIT PAIR: cannot separate W1 and W2 by >= 25 m"
    w1_ll, w2_ll = fr.ll(*best_pair[0]), fr.ll(*best_pair[1])
    extra = (f", W1->D2area={_point_to_poly_clearance(best_pair[0], d2_area_ne):.0f} m"
             if d2_area_ne is not None else "")
    return (
        {1: w1_ll, 2: w2_ll},
        True,
        f"OK (W1-W2={math.dist(*best_pair):.0f} m, pads>={min(math.dist(best_pair[0], h1), math.dist(best_pair[1], h2)):.0f} m{extra})",
    )


def simulate_abort_separation(start1_ll_alt, start2_ll_alt, home1_ll, d2_rally_ll,
                              alt1: float = 25.0, alt2: float = 32.0,
                              speed_mps: float = 5.0, climb_mps: float = 2.5,
                              descend_mps: float = 0.7, loit1_s: float = 5.0,
                              loit2_s: float = 60.0, dt: float = 0.25):
    """Kinematic ABORT RTL path simulator checking E4d pass mark:
    D1 flies at alt1 to home1, loiters loit1_s, lands.
    D2 flies at alt2 to d2_rally, loiters loit2_s, lands.
    Returns dict(min_3d, min_horiz_low, violated, min_rec).
    """
    fr = nc.LocalFrame(*home1_ll)
    h1 = fr.ne(*home1_ll)
    r2 = fr.ne(*d2_rally_ll)

    def make_sim(start_lla, dest_ne, cruise_alt, loit_s):
        p = fr.ne(start_lla[0], start_lla[1])
        z = float(start_lla[2])
        return {"n": p[0], "e": p[1], "z": z, "dest": dest_ne,
                "cruise": cruise_alt, "phase": "climb" if z < cruise_alt - 0.3 else "cruise",
                "loit": loit_s, "done": False}

    def step(s):
        if s["done"]:
            return
        if s["phase"] == "climb":
            s["z"] = min(s["cruise"], s["z"] + climb_mps * dt)
            if s["z"] >= s["cruise"] - 0.05:
                s["phase"] = "cruise"
        elif s["phase"] == "cruise":
            dn, de = s["dest"][0] - s["n"], s["dest"][1] - s["e"]
            d = math.hypot(dn, de)
            if d <= speed_mps * dt:
                s["n"], s["e"] = s["dest"]
                s["phase"] = "loiter"
            else:
                s["n"] += dn / d * speed_mps * dt
                s["e"] += de / d * speed_mps * dt
            # Smoothly adjust to cruise alt if above/below
            if s["z"] < s["cruise"]:
                s["z"] = min(s["cruise"], s["z"] + climb_mps * dt)
        elif s["phase"] == "loiter":
            s["loit"] -= dt
            if s["loit"] <= 0:
                s["phase"] = "land"
        elif s["phase"] == "land":
            s["z"] = max(0.0, s["z"] - descend_mps * dt)
            if s["z"] <= 0.0:
                s["done"] = True

    s1 = make_sim(start1_ll_alt, h1, alt1, loit1_s)
    s2 = make_sim(start2_ll_alt, r2, alt2, loit2_s)
    min_3d = float("inf")
    min_horiz_low = float("inf")
    violated = False
    for _ in range(int(600 / dt)):
        step(s1)
        step(s2)
        dh = math.hypot(s1["n"] - s2["n"], s1["e"] - s2["e"])
        dv = abs(s1["z"] - s2["z"])
        d3 = math.hypot(dh, dv)
        if not (s1["done"] and s2["done"]):
            min_3d = min(min_3d, d3)
        if (not s1["done"]) and (not s2["done"]) and s1["z"] < 20.0 and s2["z"] < 20.0:
            min_horiz_low = min(min_horiz_low, dh)
            if dh < 20.0:
                violated = True
        if s1["done"] and s2["done"]:
            break
    return {
        "min_3d_m": min_3d,
        "min_horiz_both_below_20m": None if min_horiz_low == float("inf") else min_horiz_low,
        "violated": violated,
    }


def is_fleet_ready(eval1: list, eval2: list):
    all_items = eval1 + eval2
    green_cnt = sum(1 for item in all_items if item[2] == "GREEN")
    return (bool(all_items) and green_cnt == len(all_items)), green_cnt, len(all_items)


class CheckMonitor:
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
            t = threading.Thread(target=self._run_drone, args=(did,), daemon=True, name=f"CheckD{did}")
            t.start()
            self._threads.append(t)

    def refresh_params(self):
        for did, conn in list(self.conns.items()):
            st = self.states[did]
            if st.sysid is not None:
                self._request_params(conn, did, st.expected_sysid)

    def _request_params(self, conn, did: int, sysid: int):
        for name in PARAM_NAMES:
            try:
                with self.locks[did]:
                    conn.mav.param_request_read_send(sysid, 1, name.encode("ascii"), -1)
            except Exception:
                pass

    def _run_drone(self, did: int):
        import re
        from pymavlink import mavutil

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
            if msg is None or msg.get_type() == "BAD_DATA":
                continue

            mtype = msg.get_type()
            src_sys, src_comp = msg.get_srcSystem(), msg.get_srcComponent()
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
                            st.plan_ok, st.plan_info = True, body[8:].strip()
                        elif body in (
                            "plan is not a NIDAR search plan",
                            "no fence on the Pixhawk",
                            "fence is switched off",
                            "could not read the fence settings",
                            "plan could not be read again",
                            "no plan was loaded, watching only",
                        ) or body.startswith(("FENCE_ALT_MAX is too low", "FENCE_RADIUS is too small")):
                            st.plan_ok, st.plan_info = False, body
                        elif body == "bays closed":
                            st.bays_closed = True
                        elif body in ("servo outputs refused, no delivery", "servo outputs not ready, no delivery"):
                            st.bays_closed = False
                        elif body == "NO CAMERA PICTURES":
                            st.camera_alert = True
                        m_st = re_st.match(body)
                        if m_st:
                            fps = float(m_st.group(5))
                            st.cam_fps, st.last_st_time = fps, time.monotonic()
                            if fps > 0.0:
                                st.camera_alert = False
                        pl = parse_nidar_plan_body(body)
                        if pl is not None:
                            st.plan_ok = pl["has_plan"]
                            st.plan_wp_count = pl["wp_count"]
                            st.plan_alt_m = pl["alt_m"]
                            st.plan_csum = pl["csum"]
                            if pl["bays_closed"] is not None:
                                st.bays_closed = pl["bays_closed"]
                continue

            if src_comp != 1:
                continue

            now = time.monotonic()
            if mtype == "HEARTBEAT":
                if msg.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                    continue
                with st.lock:
                    st.last_heartbeat, st.sysid, st.wrong_sysid = now, src_sys, None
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
                pid = (msg.param_id if isinstance(msg.param_id, str)
                       else msg.param_id.decode("ascii", "ignore")).strip("\x00 ")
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


# ---------------------------------------------------------------------------
# service-rtk Stage 1: Connection classification, port persistence, FIND DRONES,
# Launch GPS validation/averaging, and >2 m launch drift detection (no Qt)
# ---------------------------------------------------------------------------
def is_local_sim_port(port: str) -> bool:
    """True only for local 127.0.0.1 / localhost UDP or TCP endpoints."""
    if not port:
        return False
    p = port.strip().lower()
    return (
        p.startswith(("udpin:127.0.0.1:", "udpout:127.0.0.1:", "udp:127.0.0.1:", "tcp:127.0.0.1:"))
        or p.startswith(("udpin:localhost:", "udpout:localhost:", "udp:localhost:", "tcp:localhost:"))
    )


HM30_NETWORK = ipaddress.ip_network("192.168.144.0/24")      # SIYI's fixed network (ground unit .12, air unit .11)


def is_hm30_network_port(port: str) -> bool:
    """True only if this GCS itself calls a fixed address on the HM30 network: udpout:IP:PORT or tcp:IP:PORT.
    Listening ports (udpin:, udp:) and host names are refused, because the sender behind them is not known."""
    parts = (port or "").strip().lower().split(":")
    if len(parts) != 3 or parts[0] not in ("udpout", "tcp"):
        return False
    if not (parts[2].isdecimal() and 0 < int(parts[2]) < 65536):
        return False
    try:
        ip = ipaddress.ip_address(parts[1])
    except ValueError:
        return False
    return ip in HM30_NETWORK and ip not in (HM30_NETWORK.network_address, HM30_NETWORK.broadcast_address)


FC_USB_VIDS = {0x2DAE, 0x1209, 0x0483, 0x26AC, 0x3162}
FC_KEYWORDS = ("pixhawk", "cube", "fmu", "ardupilot", "chibios", "px4", "holybro")
RADIO_KEYWORDS = ("hm30", "siyi", "sik", "rfd", "radio", "telemetry", "cp210", "ftdi", "ch340", "pl2303", "silicon labs")


def detect_usb_device_kind(port: str, description: str = "", hwid: str = "",
                           vid: int = None, pid: int = None) -> dict:
    """Item 1: Distinguish flight-controller USB from HM30/radio USB-UART by VID:PID & description.
    Never decides 'bench USB' purely from /dev/ttyUSB* or /dev/ttyACM*.
    """
    if not port:
        return {"kind": "disconnected", "looks_like_fc": False, "reason": "disconnected"}
    p = port.strip()
    if is_local_sim_port(p):
        return {"kind": "simulator", "looks_like_fc": False, "reason": "simulator (127.0.0.1)"}
    pl = p.lower()
    if pl.startswith(("udp", "tcp")):
        return {"kind": "network", "looks_like_fc": False, "reason": "network UDP/TCP"}

    # Parse VID:PID from hwid if vid not supplied (e.g. 'USB VID:PID=2DAE:1016 ...')
    if vid is None and hwid:
        m = re.search(r"VID:PID=([0-9a-fA-F]{4}):([0-9a-fA-F]{4})", hwid)
        if m:
            vid = int(m.group(1), 16)
            pid = int(m.group(2), 16)

    dl = f"{description or ''} {hwid or ''}".lower()
    if (vid in FC_USB_VIDS) or any(k in dl for k in FC_KEYWORDS):
        vid_s = f"{vid:04X}:{pid:04X}" if (vid is not None and pid is not None) else "FC USB"
        return {
            "kind": "flight_controller_usb",
            "looks_like_fc": True,
            "reason": f"Flight controller USB detected ({vid_s} {description or ''})".strip(),
        }
    if any(k in dl for k in RADIO_KEYWORDS):
        vid_s = f"{vid:04X}:{pid:04X}" if (vid is not None and pid is not None) else "UART"
        return {
            "kind": "radio_serial",
            "looks_like_fc": False,
            "reason": f"Radio / USB-UART adapter ({vid_s} {description or ''})".strip(),
        }
    return {
        "kind": "unknown_serial",
        "looks_like_fc": False,
        "reason": f"Serial port ({description or port}) — confirm HM30 radio if using HM30",
    }


def classify_connection(port: str, description: str = "", hwid: str = "",
                        vid: int = None, pid: int = None,
                        hm30_confirmed: bool = False) -> str:
    """Classify connection medium as 'simulator', 'radio', 'USB', 'network', or 'disconnected'."""
    info = detect_usb_device_kind(port, description, hwid, vid, pid)
    k = info["kind"]
    if k in ("disconnected", "simulator", "network"):
        return k
    if info["looks_like_fc"]:
        return "USB"
    if hm30_confirmed or any(w in (description or "").lower() for w in ("siyi", "hm30", "sik", "rfd", "telemetry", "radio")):
        return "radio"
    return "USB"


def is_usb_connection(port: str, description: str = "", hwid: str = "",
                      vid: int = None, pid: int = None,
                      hm30_confirmed: bool = False) -> bool:
    """True if bench USB (FC USB or unconfirmed serial port); False when confirmed HM30 radio."""
    return classify_connection(port, description, hwid, vid, pid, hm30_confirmed) == "USB"


def load_saved_ports(path: str = None) -> dict:
    """Load remembered per-drone port/baud settings from ~/.nidar_gcs/ports.json."""
    target = os.path.expanduser(path or PORTS_CONFIG_PATH)
    default = {
        "1": {"port": "/dev/ttyUSB0", "baud": DEFAULT_BAUD},
        "2": {"port": "/dev/ttyUSB1", "baud": DEFAULT_BAUD},
    }
    if not os.path.isfile(target):
        return default
    try:
        with open(target, encoding="utf-8") as fh:
            data = json.load(fh)
        for k in ("1", "2"):
            if k in data and isinstance(data[k], dict):
                default[k]["port"] = str(data[k].get("port") or default[k]["port"])
                default[k]["baud"] = int(data[k].get("baud") or DEFAULT_BAUD)
        return default
    except Exception:
        return default


def save_ports(ports_cfg: dict, path: str = None) -> bool:
    """Save per-drone port/baud settings cleanly without failing on permissions."""
    target = os.path.expanduser(path or PORTS_CONFIG_PATH)
    try:
        os.makedirs(os.path.dirname(target), exist_ok=True)
        payload = {
            str(k): {
                "port": str(v.get("port", "")),
                "baud": int(v.get("baud", DEFAULT_BAUD)),
            }
            for k, v in ports_cfg.items()
        }
        with open(target, "w", encoding="utf-8") as fh:
            json.dump(payload, fh, indent=2)
        return True
    except Exception:
        return False


def list_available_serial_ports() -> list:
    """Return list of dicts {device, description, hwid, vid, pid} using pyserial if installed."""
    try:
        from serial.tools import list_ports
        return [
            {
                "device": p.device,
                "description": p.description or "",
                "hwid": p.hwid or "",
                "vid": getattr(p, "vid", None),
                "pid": getattr(p, "pid", None),
            }
            for p in sorted(list_ports.comports(), key=lambda x: x.device)
        ]
    except Exception:
        return []


def probe_serial_ports(port_list=None, baud_list=(DEFAULT_BAUD, 57600), timeout_s=1.2,
                       conn_factory=None) -> list:
    """FIND DRONES: briefly listen on each candidate port/baud for a HEARTBEAT.

    Tests can pass `port_list` and `conn_factory` so real serial ports are NEVER opened.
    Returns list of dicts: {port, baud, description, sysid, autopilot, is_arducopter, status}.
    """
    from pymavlink import mavutil

    M = mavutil.mavlink
    if port_list is None:
        port_list = list_available_serial_ports()
    factory = conn_factory or (lambda port, baud: mavutil.mavlink_connection(port, baud=baud, source_system=254))
    results = []
    for entry in port_list:
        dev = entry["device"] if isinstance(entry, dict) else str(entry)
        desc = entry.get("description", "") if isinstance(entry, dict) else ""
        found = None
        for baud in baud_list:
            conn = None
            try:
                conn = factory(dev, baud)
                deadline = time.monotonic() + timeout_s
                while time.monotonic() < deadline:
                    msg = conn.recv_match(type="HEARTBEAT", blocking=True,
                                          timeout=min(0.25, max(0.02, deadline - time.monotonic())))
                    if msg is None or msg.get_type() == "BAD_DATA":
                        continue
                    if msg.get_srcComponent() != 1:
                        continue
                    sysid = int(msg.get_srcSystem())
                    ap = int(msg.autopilot)
                    is_ap = (ap == M.MAV_AUTOPILOT_ARDUPILOTMEGA)
                    found = {
                        "port": dev,
                        "baud": baud,
                        "description": desc,
                        "sysid": sysid,
                        "autopilot": ap,
                        "is_arducopter": is_ap,
                        "status": f"sysid {sysid} ({'ArduCopter' if is_ap else f'autopilot {ap}'})",
                    }
                    break
            except Exception as e:
                found = {
                    "port": dev, "baud": baud, "description": desc,
                    "sysid": None, "autopilot": None, "is_arducopter": False,
                    "status": f"open error: {e}",
                }
                break
            finally:
                if conn is not None:
                    try:
                        conn.close()
                    except Exception:
                        pass
            if found is not None:
                break
        if found is None:
            results.append({
                "port": dev, "baud": baud_list[0] if baud_list else DEFAULT_BAUD,
                "description": desc, "sysid": None, "autopilot": None,
                "is_arducopter": False, "status": "no heartbeat",
            })
        else:
            results.append(found)
    return results


_GPS_FIX_BY_NAME = {v: k for k, v in GPS_FIX_TYPES.items()}


def gps_fix_num_from_snap(snap: dict):
    """Extract numeric GPS fix_type from either DroneCheckState or DroneTelemetry snapshot."""
    if not snap:
        return None
    if snap.get("gps_fix_num") is not None:
        return int(snap["gps_fix_num"])
    gf = snap.get("gps_fix")
    if isinstance(gf, int):
        return gf
    if isinstance(gf, str):
        return _GPS_FIX_BY_NAME.get(gf.strip().upper())
    return None


def evaluate_gps_sample(snap: dict) -> tuple:
    """Validate one drone telemetry snapshot for launch-position GPS capture.

    Accepts ONLY: fresh (< 2 s), 3D fix or better (>= 3), >= 8 sats,
    disarmed (armed is False), not moving (speed_h <= 0.5 m/s), non-(0, 0).
    Returns (ok: bool, reason: str).
    """
    if not snap or snap.get("link_age_s") is None or snap["link_age_s"] > GPS_FRESH_S:
        return False, "NO GPS FIX - go outside (stale/no link)"
    fix = gps_fix_num_from_snap(snap)
    if fix is None or fix < 3:
        return False, "NO GPS FIX - go outside"
    sats = snap.get("satellites")
    if sats is None or sats < MIN_SATS:
        return False, f"NO GPS FIX - go outside ({sats or 0} sats < {MIN_SATS})"
    if snap.get("armed") is not False:
        return False, "Drone must be DISARMED to capture launch position"
    spd = snap.get("speed_h")
    if spd is not None and spd > GPS_MAX_SPEED_MPS:
        return False, f"Drone is moving ({spd:.1f} m/s > {GPS_MAX_SPEED_MPS:.1f} m/s)"
    lat, lon = snap.get("lat"), snap.get("lon")
    if lat is None or lon is None or (abs(lat) < 0.001 and abs(lon) < 0.001):
        return False, "NO GPS FIX - go outside (0, 0 position)"
    return True, GPS_FIX_TYPES.get(fix, f"FIX_{fix}")


def average_gps_samples(samples: list) -> dict:
    """Average valid (lat, lon, fix_num, sats) samples and compute max spread in m."""
    if not samples:
        raise ValueError("No valid GPS samples collected.")
    lat_m = sum(s["lat"] for s in samples) / len(samples)
    lon_m = sum(s["lon"] for s in samples) / len(samples)
    fr = nc.LocalFrame(lat_m, lon_m)
    spread = max(math.hypot(*fr.ne(s["lat"], s["lon"])) for s in samples)
    best_fix = max(s.get("fix_num", 3) for s in samples)
    min_sats = min(s.get("sats", 0) for s in samples)
    return {
        "lat": lat_m,
        "lon": lon_m,
        "spread_m": spread,
        "fix_type": best_fix,
        "fix_label": GPS_FIX_TYPES.get(best_fix, f"FIX_{best_fix}"),
        "sats": min_sats,
        "count": len(samples),
    }


def check_launch_drift(planned_homes: dict, live_positions: dict,
                       threshold_m: float = LAUNCH_DRIFT_MAX_M) -> tuple:
    """Return (changed: bool, msg: str) if any planned drone moved > threshold_m."""
    if not planned_homes:
        return False, ""
    moved = []
    for did in (1, 2):
        ph = planned_homes.get(did)
        lp = live_positions.get(did)
        if ph is None or lp is None or None in lp:
            continue
        if abs(lp[0]) < 0.001 and abs(lp[1]) < 0.001:
            continue
        fr = nc.LocalFrame(ph[0], ph[1])
        d = math.hypot(*fr.ne(lp[0], lp[1]))
        if d > threshold_m:
            moved.append(f"D{did} moved {d:.1f} m")
    if moved:
        return True, "LAUNCH POSITION CHANGED (" + ", ".join(moved) + ")"
    return False, ""
