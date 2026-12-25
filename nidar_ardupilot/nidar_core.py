"""Shared maths for the NIDAR mission. No ROS, no MAVLink, easy to test."""
import math
import re
import statistics
import zipfile
import zlib

EARTH = 6378137.0

# MAVLink command numbers used in the plans
WAYPOINT, RTL, TAKEOFF, DELAY, SPEED, SERVO = 16, 20, 22, 93, 178, 183
LAND = 21
FRAME_REL, FRAME_MISSION = 3, 2     # 3 = height above home
DROP_ORDER = [0, 4, 1, 3, 2]        # front, back, 2nd front, 2nd back, middle


class LocalFrame:
    """Converts lat/lon to metres north/east of a reference point (flat earth,
    good to a few centimetres over a 10 hectare field)."""

    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = lat0, lon0
        self.kn = math.radians(1) * EARTH
        self.ke = self.kn * math.cos(math.radians(lat0))

    def ne(self, lat, lon):
        return ((lat - self.lat0) * self.kn, (lon - self.lon0) * self.ke)

    def ll(self, n, e):
        return (self.lat0 + n / self.kn, self.lon0 + e / self.ke)


# ---------------------------------------------------------------- geometry
def inside(p, poly):
    n, e = p
    hit = False
    for i in range(len(poly)):
        (n1, e1), (n2, e2) = poly[i], poly[i - 1]
        if (e1 > e) != (e2 > e) and n < (n2 - n1) * (e - e1) / (e2 - e1) + n1:
            hit = not hit
    return hit


def seg_dist(p, a, b):
    """Distance from point p to the line segment a-b."""
    dn, de = b[0] - a[0], b[1] - a[1]
    L2 = dn * dn + de * de
    t = 0 if L2 == 0 else ((p[0] - a[0]) * dn + (p[1] - a[1]) * de) / L2
    t = max(0, min(1, t))
    return math.dist(p, (a[0] + t * dn, a[1] + t * de))


def edge_dist(p, poly):
    return min(seg_dist(p, poly[i - 1], poly[i]) for i in range(len(poly)))


def path_inside(a, b, poly, margin=0.0):
    """True if the straight line a-b stays inside poly by at least margin."""
    steps = max(1, int(math.dist(a, b)))
    for i in range(steps + 1):
        p = (a[0] + (b[0] - a[0]) * i / steps, a[1] + (b[1] - a[1]) * i / steps)
        if not inside(p, poly) or edge_dist(p, poly) < margin:
            return False
    return True


def poly_area(poly):
    return abs(sum(poly[i - 1][0] * poly[i][1] - poly[i][0] * poly[i - 1][1]
                   for i in range(len(poly)))) / 2


def read_boundary(path):
    """Reads the organiser's area from .kml, .kmz or a lat,lon text file."""
    if path.lower().endswith('.kmz'):
        with zipfile.ZipFile(path) as z:
            name = next(n for n in z.namelist() if n.lower().endswith('.kml'))
            text = z.read(name).decode('utf-8', 'replace')
    else:
        with open(path, encoding='utf-8-sig', errors='replace') as f:
            text = f.read()
    if '<coordinates' in text:
        blocks = re.findall(r'<coordinates[^>]*>(.*?)</coordinates>', text, re.S)
        block = max(blocks, key=lambda b: len(b.split()))
        pts = [(float(c.split(',')[1]), float(c.split(',')[0]))
               for c in block.split()]
    else:
        pts = [tuple(float(v) for v in re.split(r'[,\s]+', ln.strip())[:2])
               for ln in text.splitlines() if re.match(r'\s*-?\d', ln)]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts.pop()
    if len(pts) < 3:
        raise SystemExit(f'{path}: need at least 3 boundary corners')
    return pts


# ---------------------------------------------------------------- search plan
def swath(alt, hfov_deg):
    return 2 * alt * math.tan(math.radians(hfov_deg) / 2)


def lanes(poly, spacing, margin, part, parts):
    """Back-and-forth lanes over one drone's share of the area.
    Lanes run along the longest side. Returns a list of (north, east)."""
    k = max(range(len(poly)), key=lambda i: math.dist(poly[i - 1], poly[i]))
    dn, de = poly[k][0] - poly[k - 1][0], poly[k][1] - poly[k - 1][1]
    a = math.atan2(de, dn)
    c, s = math.cos(a), math.sin(a)
    rot = [(n * c + e * s, -n * s + e * c) for n, e in poly]   # along, across
    lo, hi = min(p[1] for p in rot), max(p[1] for p in rot)
    w = (hi - lo) / parts
    y0, y1 = lo + part * w, lo + (part + 1) * w
    count = max(1, math.ceil((y1 - y0) / spacing))
    step = (y1 - y0) / count
    out = []
    for i in range(count):
        y = y0 + (i + 0.5) * step
        xs = sorted((x2 - x1) * (y - ya) / (yb - ya) + x1
                    for (x1, ya), (x2, yb) in
                    ((rot[j - 1], rot[j]) for j in range(len(rot)))
                    if (ya > y) != (yb > y))
        runs = [(xs[j] + margin, xs[j + 1] - margin)
                for j in range(0, len(xs) - 1, 2)
                if xs[j + 1] - xs[j] > 2 * margin + 1]
        if i % 2:
            runs = [(b, a_) for a_, b in reversed(runs)]
        for xa, xb in runs:
            out += [(xa * c - y * s, xa * s + y * c),
                    (xb * c - y * s, xb * s + y * c)]
    return out, step


def plan_checksum(wps_ll, alt_m):
    """Deterministic 8-char hex CRC32 of a search route (count, height, waypoints).

    Shared between onboard_mission.py and gcs/logic.py so CHECK can prove the
    exact planned route (not an older file or different height) is on the Pixhawk.
    """
    pts = [(round(float(lat) * 1e7), round(float(lon) * 1e7)) for lat, lon in wps_ll]
    payload = f"{len(pts)}|{float(alt_m):.1f}|" + ";".join(f"{a},{b}" for a, b in pts)
    return f"{zlib.crc32(payload.encode('ascii')) & 0xFFFFFFFF:08x}"


def share_key(session_code, flight_num):
    """Session and flight as one whole number that a MAVLink float carries exactly."""
    try:
        return int(session_code or '0', 36) % 1296 * 1000 + int(flight_num) % 1000
    except ValueError:
        return -1


def share_checksum(people):
    """One number over ALL shared people [(survivor id, lat * 1e7, lon * 1e7), ...] in the order sent."""
    return zlib.crc32(';'.join('%d,%d,%d' % tuple(p) for p in people).encode()) & 0x7FFFFFFF


def item(cmd, lat=0, lon=0, alt=0, p1=0, p2=0, p3=0, p4=0):
    frame = FRAME_REL if cmd in (WAYPOINT, TAKEOFF, LAND) else FRAME_MISSION
    return dict(cmd=cmd, frame=frame, p=[p1, p2, p3, p4], lat=lat, lon=lon, alt=alt)


# ---------------------------------------------------------------- camera
def pixel_to_ground(px, py, w, h, hfov_deg, roll, pitch, yaw, alt,
                    cam_pitch_deg=0.0, cam_yaw_deg=0.0):
    """Where on flat ground a pixel points, as metres (north, east) from the
    drone. Camera looks straight down with the top of the picture towards the
    nose; cam_pitch tilts it forward, cam_yaw turns it clockwise."""
    f = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
    x, y, z = -(py - h / 2) / f, (px - w / 2) / f, 1.0
    a = math.radians(cam_pitch_deg)
    x, z = x * math.cos(a) + z * math.sin(a), -x * math.sin(a) + z * math.cos(a)
    a = math.radians(cam_yaw_deg)
    x, y = x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    n = cp * cy * x + (sr * sp * cy - cr * sy) * y + (cr * sp * cy + sr * sy) * z
    e = cp * sy * x + (sr * sp * sy + cr * cy) * y + (cr * sp * sy - sr * cy) * z
    d = -sp * x + sr * cp * y + cr * cp * z
    if d < 0.35:            # ray close to the horizon: position is useless
        return None
    return n * alt / d, e * alt / d


class SurvivorTracker:
    """Groups detections that fall on the same spot of ground."""

    def __init__(self, radius=3.0, min_hits=5):
        self.radius, self.min_hits = radius, min_hits
        self.tracks = []
        self._next_id = 1

    def add(self, n, e, score, off_centre, t):
        best = min(self.tracks, default=None,
                   key=lambda k: math.dist(self.pos(k), (n, e)))
        if best is None or math.dist(self.pos(best), (n, e)) > self.radius:
            best = dict(hits=[], id=None)
            self.tracks.append(best)
        best['hits'].append((off_centre, n, e, score, t))
        if best['id'] is None and len({x[4] for x in best['hits']}) >= self.min_hits:
            best['id'] = self._next_id
            self._next_id += 1
        return best

    def add_frame(self, dets, t, same_box=1.0):
        """All people of ONE picture together: [(n, e, score, off_centre), ...].

        Two boxes in one picture are two people (unless closer than same_box
        metres: that is one person boxed twice), so they never share a track.
        This lets radius be wide enough for geotag error between two lanes
        without joining neighbours. Returns one track per box."""
        people, owner = [], []
        for d in dets:
            i = next((i for i, p in enumerate(people)
                      if math.dist(p[:2], d[:2]) < same_box), None)
            if i is None:
                people.append(d)
                i = len(people) - 1
            elif d[2] > people[i][2]:
                people[i] = d
            owner.append(i)
        spots = [(k, self.pos(k)) for k in self.tracks]
        near = []
        for i, p in enumerate(people):
            for j, (k, q) in enumerate(spots):
                d = math.dist(q, p[:2])
                if d <= self.radius:
                    # A known survivor wins over a spot seen only once or twice
                    near.append((k['id'] is None, d, i, j))
        got, used = {}, set()
        for _, _, i, j in sorted(near):
            if i not in got and j not in used:
                got[i] = spots[j][0]
                used.add(j)
        for i, (n, e, score, off) in enumerate(people):
            if i not in got:
                got[i] = dict(hits=[], id=None)
                self.tracks.append(got[i])
            k = got[i]
            k['hits'].append((off, n, e, score, t))
            if k['id'] is None and len({x[4] for x in k['hits']}) >= self.min_hits:
                k['id'] = self._next_id
                self._next_id += 1
        return [got[i] for i in owner]

    @staticmethod
    def pos(track):
        """Median of the most central third: least lens and tilt error."""
        h = sorted(track['hits'])[:max(3, len(track['hits']) // 3)]
        return statistics.median(x[1] for x in h), statistics.median(x[2] for x in h)

    def sure(self, track):
        """0 to 1: how certain this is a person. Average of the best score in each of the
        min_hits best pictures, so one lucky picture cannot win and extra passes do not count."""
        best = {}
        for h in track['hits']:
            best[h[4]] = max(h[3], best.get(h[4], 0))
        top = sorted(best.values(), reverse=True)[:self.min_hits]
        return sum(top) / len(top)

    def confirmed(self):
        """Seen in enough different pictures, ordered by permanent confirmation ID."""
        good = [k for k in self.tracks
                if len({x[4] for x in k['hits']}) >= self.min_hits]
        for k in good:
            if k.get('id') is None:
                k['id'] = self._next_id
                self._next_id += 1
        good.sort(key=lambda k: k['id'])
        return [dict(id=k['id'], n=self.pos(k)[0], e=self.pos(k)[1], hits=len(k['hits']),
                     score=max(x[3] for x in k['hits']), sure=self.sure(k)) for k in good]


# ---------------------------------------------------------------- delivery
def order_targets(start, targets):
    """Nearest next. Good enough for five stops."""
    left, out, here = list(targets), [], start
    while left:
        t = min(left, key=lambda q: math.dist(here, (q['n'], q['e'])))
        left.remove(t)
        out.append(t)
        here = (t['n'], t['e'])
    return out


def pad_landing_items(frame, wait_pt_ll, pad_ll, fly_alt, hold_s, use_rtl_on_timeout=False):
    """Safe one-at-a-time normal landing: hold at wait_pt (>=25 m from pads) at
    travel height for hold_s seconds.
      - D1 (use_rtl_on_timeout=False): [WAIT(hold_s), PAD_OVER, LAND]
      - D2 (use_rtl_on_timeout=True):  [WAIT(hold_s), RTL(->rally), PAD_OVER, LAND]
    D2 NEVER lands on the pad without PAD_CLEAR (which jumps straight to PAD_OVER).
    Returns (items, pad_over_offset_from_start)."""
    wlat, wlon = wait_pt_ll
    plat, plon = pad_ll
    if use_rtl_on_timeout:
        return [
            item(WAYPOINT, wlat, wlon, fly_alt, p1=hold_s),
            item(RTL),
            item(WAYPOINT, plat, plon, fly_alt, p1=1),
            item(LAND, plat, plon, 0),
        ]
    return [
        item(WAYPOINT, wlat, wlon, fly_alt, p1=hold_s),
        item(WAYPOINT, plat, plon, fly_alt, p1=1),
        item(LAND, plat, plon, 0),
    ]


def delivery_items(frame, targets, fly_alt, drop_alt, speed, first_servo, open_pwm,
                   start_bay=0, include_rtl=True, landing_tail=None):
    """Bay 1 is on output first_servo, bay 2 on the next one, and so on.
    ArduPilot runs a servo command as soon as the stop before it is finished."""
    items = [item(SPEED, p1=1, p2=speed)]
    for k, t in enumerate(targets):
        bay_idx = start_bay + k
        if bay_idx >= len(DROP_ORDER):
            break
        lat, lon = frame.ll(t['n'], t['e'])
        items += [item(WAYPOINT, lat, lon, fly_alt, p1=1),
                  item(WAYPOINT, lat, lon, drop_alt, p1=3),
                  item(SERVO, p1=first_servo + DROP_ORDER[bay_idx], p2=open_pwm),
                  item(DELAY, p1=2, p2=-1, p3=-1, p4=-1),
                  item(WAYPOINT, lat, lon, fly_alt)]
    if landing_tail is not None:
        return items + list(landing_tail)
    return items + ([item(RTL)] if include_rtl else [])


def delivery_seconds(start, home, targets, fly_alt, drop_alt, speed):
    t, here = 0.0, start
    for q in targets:
        t += math.dist(here, (q['n'], q['e'])) / speed + 5
        t += (fly_alt - drop_alt) * (1 / 1.0 + 1 / 1.5) + 8
        here = (q['n'], q['e'])
    return t + math.dist(here, home) / speed + fly_alt / 0.8 + 15
