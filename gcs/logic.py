"""Pure logic for the NIDAR GCS Plan and Check pages (no Qt dependency).

Reuses nidar_ardupilot/nidar_core.py, make_search_plan.py, and upload_plan.py
without modifying them. Keeps the QGroundControl .plan JSON format unchanged.
"""
import collections
from dataclasses import dataclass
import heapq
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

# Mission & planner safety constants
MIN_HALF_LANE_ONBOARD = 5.0       # matches onboard_mission.py default --min-half-lane
MIN_COVERAGE_PCT = 98.0           # block below 98%
WARN_MINUTES = 15.0               # warn above 15 min
MAX_MINUTES = 28.0                # block above 28 min
LAUNCH_SEP_M = 3.0                # Drone 1 / Drone 2 launch pad separation
CONCAVE_MARGIN_M = 2.0            # safety margin around concave boundary corners
NFZ_MARGIN_M = 3.0                # clearance around no-fly zones
DROP_ALT_M = 8.0                  # matches onboard_mission.py default --drop-alt
EST_KITS_PER_DRONE = 5
NOMINAL_ENDURANCE_MIN = 30.0      # Tattu 22Ah 6S pack ~30 min nominal endurance
ANGLE_STEP_DEG = 5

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
    alt1: float = 25.0
    alt2: float = 30.0
    speed: float = 5.0
    overlap: float = 20.0
    hfov: float = 53.0
    margin: float = 5.0
    hold: float = 20.0

    def validate(self):
        for name, (lo, hi) in LIMITS.items():
            val = getattr(self, name)
            if not isinstance(val, (int, float)) or math.isnan(val) or math.isinf(val):
                raise ValueError(f"{name}: invalid number")
            if val < lo or val > hi:
                raise ValueError(f"{name}: {val} outside safe range [{lo}, {hi}]")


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


def _seg_safe(a, b, poly_ne, nfz_ne_list, outer_margin=0.0, nfz_margin=0.0, step_m=2.0):
    """True if segment a-b stays inside poly_ne and outside all NFZs."""
    dist = math.dist(a, b)
    if dist < 1e-6:
        return True
    # Quick endpoint/intersection checks against polygon edges
    for i in range(len(poly_ne)):
        if _segs_properly_intersect(a, b, poly_ne[i - 1], poly_ne[i]):
            return False
    for nfz in nfz_ne_list:
        for i in range(len(nfz)):
            if _segs_properly_intersect(a, b, nfz[i - 1], nfz[i]):
                return False

    steps = max(2, int(math.ceil(dist / step_m)))
    for i in range(steps + 1):
        u = i / steps
        pt = (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u)
        if not nc.inside(pt, poly_ne):
            return False
        if outer_margin > 0.0 and 0 < i < steps and nc.edge_dist(pt, poly_ne) < outer_margin:
            return False
        for nfz in nfz_ne_list:
            if nc.inside(pt, nfz):
                return False
            if nfz_margin > 0.0 and nc.edge_dist(pt, nfz) < nfz_margin:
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
        m_out = 0.5 if allow_tight else self.outer_margin * 0.6
        if nc.edge_dist(pt, self.poly_ne) < m_out:
            return False
        m_nfz = 0.5 if allow_tight else self.nfz_margin * 0.6
        for nfz in self.nfz_ne_list:
            if nc.inside(pt, nfz) or nc.edge_dist(pt, nfz) < m_nfz:
                return False
        return True

    def _build_nodes(self):
        nodes = []
        for cand in _offset_corners(self.poly_ne, self.outer_margin, keep_inside=True):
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
        if mid_ok and _seg_safe(a, b, self.poly_ne, self.nfz_ne_list, outer_margin=0.0, nfz_margin=self.nfz_margin * 0.5):
            return [a, b]
        # Dijkstra on visibility graph: index 0=a, 1=b, 2..=obstacle/corner nodes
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
                             outer_margin=0.0, nfz_margin=self.nfz_margin * 0.5):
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


def _build_half_lanes(rot_poly, rot_nfzs, y0, y1, spacing, margin):
    """Builds lane runs between y0 and y1, splitting around NFZs and concave edges.

    Returns (lane_runs, actual_step), where lane_runs is a list of lanes, each a
    list of (xa, xb, y) segments in rotated (along, across) coordinates.
    """
    span = y1 - y0
    if span <= 0.1:
        return [], spacing
    count = max(1, math.ceil(span / spacing))
    step = span / count
    lane_runs = []
    for i in range(count):
        y = y0 + (i + 0.5) * step
        outer = _scanline_intervals(rot_poly, y)
        # Apply lane-end margin to outer polygon intervals
        segs = [(a + margin, b - margin) for a, b in outer if (b - a) > 2 * margin + 1.0]
        # Subtract no-fly zone intervals (padded by NFZ_MARGIN_M)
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

    # Find an adjacent pair of WHOLE (single-segment) lanes whose start is clean from home
    pair_idx = None
    best_score = None
    for k in range(len(non_empty) - 1):
        i0, r0 = non_empty[k]
        i1, r1 = non_empty[k + 1]
        if i1 != i0 + 1 or len(r0) != 1 or len(r1) != 1:
            continue
        xa0, xb0, y0 = r0[0]
        p0_a, p0_b = _unrot((xa0, y0), c, s), _unrot((xb0, y0), c, s)
        # Try both entry ends so lane 0 starts close to home
        for rev_dir in (False, True):
            start_pt = p0_b if rev_dir else p0_a
            dist_h = math.dist(home_ne, start_pt)
            straight_ok = _seg_safe(home_ne, start_pt, router.poly_ne, router.nfz_ne_list,
                                    outer_margin=0.0, nfz_margin=NFZ_MARGIN_M * 0.5)
            # Prefer straight home access and edge-most pairs (so sweep stays orderly)
            edge_bonus = 0.0 if (k == 0 or k == len(non_empty) - 2) else 500.0
            score = (0 if straight_ok else 10000.0) + edge_bonus + dist_h
            if best_score is None or score < best_score:
                best_score = score
                pair_idx = (k, rev_dir)

    ordered_runs = []
    if pair_idx is not None:
        k, rev0 = pair_idx
        _, r0 = non_empty[k]
        _, r1 = non_empty[k + 1]
        xa0, xb0, y0 = r0[0]
        xa1, xb1, y1 = r1[0]
        if not rev0:
            # lane 0: a->b, lane 1: b->a (classic lawnmower turn)
            ordered_runs.append((_unrot((xa0, y0), c, s), _unrot((xb0, y0), c, s)))
            ordered_runs.append((_unrot((xb1, y1), c, s), _unrot((xa1, y1), c, s)))
        else:
            ordered_runs.append((_unrot((xb0, y0), c, s), _unrot((xa0, y0), c, s)))
            ordered_runs.append((_unrot((xa1, y1), c, s), _unrot((xb1, y1), c, s)))
        first_pair_ok = True
        used = {k, k + 1}
        # Remaining lanes: sweep outward from the starting pair (right side, then left side)
        rem_order = list(range(k + 2, len(non_empty))) + list(range(k - 1, -1, -1))
    else:
        first_pair_ok = False
        used = set()
        rem_order = list(range(len(non_empty)))

    # Append remaining runs greedily by nearest endpoint, sweeping each lane in order
    curr = ordered_runs[-1][1] if ordered_runs else home_ne
    for idx in rem_order:
        if idx in used:
            continue
        _, runs = non_empty[idx]
        left = list(runs)
        while left:
            best_r = None
            best_d = float("inf")
            best_seg = None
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

    # Route safely between runs using visibility-graph router
    wps = []
    bad_count = 0
    for ri, (pa, pb) in enumerate(ordered_runs):
        if ri == 0:
            wps.append(pa)
            wps.append(pb)
        else:
            prev_pt = wps[-1]
            # Never insert a detour between the first pair of whole neighbouring lanes
            if ri == 1 and first_pair_ok:
                if not _seg_safe(prev_pt, pa, router.poly_ne, router.nfz_ne_list,
                                 outer_margin=0.0, nfz_margin=NFZ_MARGIN_M * 0.5):
                    bad_count += 1
                wps.append(pa)
                wps.append(pb)
            else:
                transit = router.route(prev_pt, pa)
                if transit is None:
                    bad_count += 1
                    wps.append(pa)
                else:
                    # transit[0] == prev_pt, transit[-1] == pa
                    wps.extend(transit[1:])
                wps.append(pb)

    return wps, first_pair_ok, bad_count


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
    # Convert sample of gaps/overlaps back to lat/lon for map rendering (cap list size)
    stride_g = max(1, len(gaps_ne) // 400)
    stride_o = max(1, len(overlaps_ne) // 400)
    return {
        "total_pts": total,
        "covered_pts": covered,
        "coverage_pct": cov_pct,
        "gap_count": len(gaps_ne),
        "overlap_count": len(overlaps_ne),
        "gap_pts_ll": [fr.ll(*p) for p in gaps_ne[::stride_g]],
        "overlap_pts_ll": [fr.ll(*p) for p in overlaps_ne[::stride_o]],
    }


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
    # Respect onboard_mission.py minimum spacing (2 * min_half_lane = 10 m)
    sp1_target = max(sp1_target, 2.0 * MIN_HALF_LANE_ONBOARD + 0.05)
    sp2_target = max(sp2_target, 2.0 * MIN_HALF_LANE_ONBOARD + 0.05)

    runs1, step1 = _build_half_lanes(rot_poly, rot_nfzs, lo, y_div, sp1_target, settings.margin)
    runs2, step2 = _build_half_lanes(rot_poly, rot_nfzs, y_div, hi, sp2_target, settings.margin)
    if not runs1 or not runs2:
        return None

    # Use half-constrained routers so detours stay inside each drone's own half
    router1 = SafeRouter(poly_ne, nfz_ne_list, CONCAVE_MARGIN_M, NFZ_MARGIN_M,
                         half_constraint=(c, s, y_div, -1))
    router2 = SafeRouter(poly_ne, nfz_ne_list, CONCAVE_MARGIN_M, NFZ_MARGIN_M,
                         half_constraint=(c, s, y_div, +1))
    wps1_ne, pair1_ok, bad1 = _order_and_route_lanes(runs1, c, s, router1, home1_ne)
    if bad1 > 0:
        wps1_ne, pair1_ok, bad1 = _order_and_route_lanes(runs1, c, s, router, home1_ne)
    wps2_ne, pair2_ok, bad2 = _order_and_route_lanes(runs2, c, s, router2, home2_ne)
    if bad2 > 0:
        wps2_ne, pair2_ok, bad2 = _order_and_route_lanes(runs2, c, s, router, home2_ne)
    if len(wps1_ne) < 3 or len(wps2_ne) < 3:
        return None

    # Check onboard_mission.py spacing formula on actual lat/lon waypoints
    wps1_ll = [fr.ll(*p) for p in wps1_ne]
    wps2_ll = [fr.ll(*p) for p in wps2_ne]
    ob_sp1 = onboard_computed_spacing(wps1_ll, boundary_ll)
    ob_sp2 = onboard_computed_spacing(wps2_ll, boundary_ll)
    sp1_ok = pair1_ok and abs(ob_sp1 - step1) <= 0.6
    sp2_ok = pair2_ok and abs(ob_sp2 - step2) <= 0.6

    # Check straight-line return from last search waypoint to home (Requirement 7)
    ret1_ok = _seg_safe(wps1_ne[-1], home1_ne, poly_ne, nfz_ne_list, outer_margin=0.0, nfz_margin=0.0)
    ret2_ok = _seg_safe(wps2_ne[-1], home2_ne, poly_ne, nfz_ne_list, outer_margin=0.0, nfz_margin=0.0)

    # Check every leg of [home] + wps + [home]
    def bad_segments_for(wps_ne, home_ne):
        full = [home_ne] + wps_ne + [home_ne]
        bad_s = []
        for i in range(1, len(full)):
            if not _seg_safe(full[i - 1], full[i], poly_ne, nfz_ne_list, outer_margin=0.0, nfz_margin=0.0):
                bad_s.append((fr.ll(*full[i - 1]), fr.ll(*full[i])))
        return bad_s

    bad_segs1 = bad_segments_for(wps1_ne, home1_ne)
    bad_segs2 = bad_segments_for(wps2_ne, home2_ne)

    t1 = _estimate_drone_times(wps1_ne, home1_ne, settings.alt1, settings.speed, settings.hold)
    t2 = _estimate_drone_times(wps2_ne, home2_ne, settings.alt2, settings.speed, settings.hold)
    makespan = max(t1["total_min"], t2["total_min"])

    area1 = _half_area_ha(rot_poly, rot_nfzs, lo, y_div)
    area2 = _half_area_ha(rot_poly, rot_nfzs, y_div, hi)

    return {
        "angle_deg": angle_deg,
        "angle_rad": a,
        "split_frac": split_frac,
        "y_div": y_div,
        "makespan_min": makespan,
        "bad_total": bad1 + bad2 + len(bad_segs1) + len(bad_segs2),
        "sp_ok_both": sp1_ok and sp2_ok,
        "ret_ok_both": ret1_ok and ret2_ok,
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


def make_dual_plans(boundary: list, home1: tuple, settings: PlanSettings,
                    out_dir: str = None, home2: tuple = None, nfz_list: list = None):
    """Optimizes lane angle (every 5 deg) and dividing line for shortest makespan.

    Enforces:
    - Same lane angle for both drones, dividing line parallel to lanes
    - First 2 lanes of each route are whole, neighbouring lanes (onboard spacing verified)
    - Safe visibility-graph routing around concave corners and no-fly zones
    - Two launch points 3 m apart with straight return-home check
    - 1 m grid mine() simulation (coverage, gaps, overlaps)
    - Plan JSON format unchanged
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
    router = SafeRouter(poly_ne, nfz_ne_list, CONCAVE_MARGIN_M, NFZ_MARGIN_M)

    # Search angles every 5 degrees and dividing line fractions around swath-balanced split
    sp1_est = nc.swath(settings.alt1, settings.hfov)
    sp2_est = nc.swath(settings.alt2, settings.hfov)
    bal = sp1_est / (sp1_est + sp2_est)  # ~0.45 for 25m vs 30m
    split_candidates = sorted({round(max(0.25, min(0.75, bal + d)), 2) for d in (-0.12, -0.06, 0.0, 0.06, 0.12)})

    candidates = []
    for angle_deg in range(0, 180, ANGLE_STEP_DEG):
        for frac in split_candidates:
            cand = _evaluate_candidate(
                fr, poly_ne, nfz_ne_list, router, boundary, home1_ne, home2_ne,
                angle_deg, frac, settings,
            )
            if cand is None:
                continue
            coarse_rank = (
                0 if cand["sp_ok_both"] else 1,
                cand["bad_total"],
                0 if cand["ret_ok_both"] else 1,
                cand["makespan_min"],
            )
            candidates.append((coarse_rank, cand))

    if not candidates:
        raise ValueError("Area is too small or blocked by no-fly zones for these settings.")

    # Pick the best candidate after checking fast 4 m mine() grid on top 20 valid candidates
    # (strongly preferring clean zero-gap / zero-overlap plans with shortest makespan)
    candidates.sort(key=lambda item: item[0])
    top_n = candidates[:20]
    best = None
    best_final_rank = None
    for coarse_rank, cand in top_n:
        cg = simulate_mine_grid(
            boundary, nfz_list, cand["wps1_ll"], cand["wps2_ll"],
            cand["ob_sp1"], cand["ob_sp2"], cand["angle_rad"], cand["y_div"],
            step_m=4.0,
        )
        final_rank = (
            coarse_rank[0],
            coarse_rank[1],
            coarse_rank[2],
            0 if (cg["gap_count"] == 0 and cg["overlap_count"] == 0) else 1,
            cg["gap_count"] + cg["overlap_count"],
            cand["makespan_min"],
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

    # Compute dividing line endpoints in lat/lon for map drawing
    c, s = math.cos(best["angle_rad"]), math.sin(best["angle_rad"])
    rot_poly = [_rot(p, c, s) for p in poly_ne]
    div_segs = _scanline_intervals(rot_poly, best["y_div"])
    div_lines_ll = [(fr.ll(*_unrot((a, best["y_div"]), c, s)),
                     fr.ll(*_unrot((b, best["y_div"]), c, s))) for a, b in div_segs]

    plans = {
        1: _build_qgc_plan(boundary, home1, best["wps1_ll"], settings.alt1, settings.speed, settings.hold),
        2: _build_qgc_plan(boundary, home2, best["wps2_ll"], settings.alt2, settings.speed, settings.hold),
    }

    # Build rich per-drone info dicts & block reasons
    block_reasons = []
    warnings = []
    if not best["sp1_ok"]:
        block_reasons.append(f"D1 onboard spacing mismatch ({best['ob_sp1']:.1f}m vs {best['step1']:.1f}m)")
    if not best["sp2_ok"]:
        block_reasons.append(f"D2 onboard spacing mismatch ({best['ob_sp2']:.1f}m vs {best['step2']:.1f}m)")
    if best["bad_segs1"] or best["bad_segs2"]:
        block_reasons.append("Route leaves boundary or enters no-fly zone")
    if not best["ret1_ok"]:
        block_reasons.append("D1 straight return to home crosses boundary/NFZ")
    if not best["ret2_ok"]:
        block_reasons.append("D2 straight return to home crosses boundary/NFZ")
    if grid["gap_count"] > 0:
        block_reasons.append(f"mine() grid has {grid['gap_count']} uncovered gap m²")
    if grid["overlap_count"] > 0:
        block_reasons.append(f"mine() grid has {grid['overlap_count']} dual-claimed overlap m²")
    if grid["coverage_pct"] < MIN_COVERAGE_PCT:
        block_reasons.append(f"Coverage {grid['coverage_pct']:.1f}% < {MIN_COVERAGE_PCT:.0f}%")
    if best["makespan_min"] > MAX_MINUTES:
        block_reasons.append(f"Total time {best['makespan_min']:.1f} min > {MAX_MINUTES:.0f} min limit")
    elif best["makespan_min"] > WARN_MINUTES:
        warnings.append(f"Total time {best['makespan_min']:.1f} min exceeds {WARN_MINUTES:.0f} min bonus mark")

    infos = {
        1: {
            "alt": settings.alt1,
            "speed": settings.speed,
            "area_ha": best["area1"],
            "lanes": best["lanes1"],
            "lane": best["step1"],
            "onboard_spacing": best["ob_sp1"],
            "spacing_ok": best["sp1_ok"],
            "first_pair_ok": best["pair1_ok"],
            "return_ok": best["ret1_ok"],
            "metres": best["t1"]["dist_m"],
            "search_min": best["t1"]["search_min"],
            "minutes": best["t1"]["total_min"],
            "batt_pct": best["t1"]["batt_pct"],
            "coverage_pct": grid["coverage_pct"],
            "waypoints": best["wps1_ll"],
            "bad": list(range(len(best["bad_segs1"]))),
            "bad_segments": best["bad_segs1"],
            "home": home1,
        },
        2: {
            "alt": settings.alt2,
            "speed": settings.speed,
            "area_ha": best["area2"],
            "lanes": best["lanes2"],
            "lane": best["step2"],
            "onboard_spacing": best["ob_sp2"],
            "spacing_ok": best["sp2_ok"],
            "first_pair_ok": best["pair2_ok"],
            "return_ok": best["ret2_ok"],
            "metres": best["t2"]["dist_m"],
            "search_min": best["t2"]["search_min"],
            "minutes": best["t2"]["total_min"],
            "batt_pct": best["t2"]["batt_pct"],
            "coverage_pct": grid["coverage_pct"],
            "waypoints": best["wps2_ll"],
            "bad": list(range(len(best["bad_segs2"]))),
            "bad_segments": best["bad_segs2"],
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

    return {
        "plans": plans,
        "infos": infos,
        "angle_deg": best["angle_deg"],
        "split_frac": best["split_frac"],
        "div_lines_ll": div_lines_ll,
        "makespan_min": best["makespan_min"],
        "grid": grid,
        "block_reasons": block_reasons,
        "warnings": warnings,
        "blocked": bool(block_reasons),
        "any_bad": bool(block_reasons),
        "bad_legs": {1: infos[1]["bad"], 2: infos[2]["bad"]},
        "home1": home1,
        "home2": home2,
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
    out = []
    age = snap["link_age_s"]
    params = snap["params"]

    if age is None:
        if snap["wrong_sysid"] is not None:
            out.append(("link", "Link", "RED", f"wrong sysid {snap['wrong_sysid']}"))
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
    if ra is None:
        out.append(("rtl_alt", "RTL_ALT", "GREY", "no data"))
    elif ra <= 0:
        out.append(("rtl_alt", "RTL_ALT", "RED", f"{ra:.0f} cm (must be > 0)"))
    elif ra_peer is None:
        out.append(("rtl_alt", "RTL_ALT", "GREY", f"{ra / 100:.0f} m (waiting for peer)"))
    elif int(round(ra)) == int(round(ra_peer)):
        out.append(("rtl_alt", "RTL_ALT", "RED", f"{ra / 100:.0f} m (SAME as peer!)"))
    else:
        out.append(("rtl_alt", "RTL_ALT", "GREEN",
                    f"{ra / 100:.0f} m (diff {abs(ra - ra_peer) / 100.0:.0f} m from peer)"))

    po = snap["plan_ok"]
    if po is None:
        out.append(("plan_ok", "Plan OK", "GREY", "no data"))
    else:
        out.append(("plan_ok", "Plan OK", "GREEN" if po else "RED",
                    snap["plan_info"] or ("OK" if po else "FAIL")))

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

    return out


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
