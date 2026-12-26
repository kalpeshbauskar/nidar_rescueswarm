"""PDF flight report made from the log files of one GCS session. Reads files only, never talks to a drone.

    python3 -m gcs.flight_report                      newest session that has a flight
    python3 -m gcs.flight_report logs/20261225_175407

It shows only what was recorded. A value that was not recorded is printed as NOT RECORDED, never as good."""
import argparse
import glob
import json
import math
import os
import pwd
import shutil
import sys
import time
from datetime import datetime
from xml.sax.saxutils import escape

try:
    import reportlab  # noqa: F401
except ImportError:
    sys.exit("the program part reportlab is missing. Install it with: pip install reportlab")
from reportlab.graphics.shapes import Circle, Drawing, Line, PolyLine, Rect, String
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.pdfbase.pdfmetrics import stringWidth
from reportlab.platypus import KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

NO_FLIGHT = 2                       # exit code: the session has no flight
GCS_SYSID = 254
BATTERY_MAH = 22000                 # the battery of both drones
PERIOD_GAP_S = 60.0                 # no data for longer than this = the recording was interrupted
TOOK_OFF_M = 1.0
GAP_S = 2.0                         # no data for longer than this = a gap
FALL_MS, SPIN_DPS = 3.0, 150.0      # falling faster / turning faster than this is not normal flying here
VIBE_CHECK, VIBE_BAD = 30.0, 60.0   # m/s/s, ArduPilot guidance
EKF_CHECK, EKF_BAD = 0.5, 0.8       # 0.8 = default FS_EKF_THRESH
MOTOR_SPREAD_US = 120.0             # same limit as the warning on the FLY page
BAD, CHECK, INFO = "PROBLEM", "CHECK", "NOTE"

INK, SOFT, GRID, PANEL = (colors.HexColor(c) for c in ("#191919", "#666666", "#DDDDDD", "#F4F6F8"))
SERIES = [colors.HexColor(c) for c in ("#257de0", "#f47230", "#00b894", "#f2a600")]
LEVEL = {BAD: colors.HexColor("#B91C1C"), CHECK: colors.HexColor("#B45309"), INFO: colors.HexColor("#0369A1"),
         "OK": colors.HexColor("#047857")}
W = A4[0] - 30 * mm - 12            # the page frame keeps 6 points free on each side

P = ParagraphStyle("p", fontName="Helvetica", fontSize=9, leading=12, textColor=INK)
SMALL = ParagraphStyle("s", parent=P, fontSize=7.5, leading=9.5)
SOFTP = ParagraphStyle("soft", parent=SMALL, textColor=SOFT)
H1 = ParagraphStyle("h1", parent=P, fontName="Helvetica-Bold", fontSize=18, leading=22)
H2 = ParagraphStyle("h2", parent=P, fontName="Helvetica-Bold", fontSize=12, leading=15, spaceBefore=9, spaceAfter=4, keepWithNext=1)


# ---------------------------------------------------------------- reading the files
def local(ts: str) -> datetime:
    return datetime.fromisoformat(ts).astimezone()


def read_lines(path: str):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            for line in f:
                try:
                    yield json.loads(line)
                except ValueError:          # the last line can be half written
                    continue
    except OSError:
        return


def load_flights(session: str, periods: dict = None) -> list:
    """Every arm-to-disarm part of the telemetry log: {drone, rows, closed}.
    periods is filled with {drone: [[first, last time with data], ...]}, disarmed time too."""
    old = sorted(glob.glob(os.path.join(session, "telemetry.jsonl.*")), key=lambda f: -int(f.rsplit(".", 1)[1]))
    flights, now = [], {}
    for f in old + [os.path.join(session, "telemetry.jsonl")]:
        for x in read_lines(f):
            did = x.get("drone_id")
            if x.get("mode") is None:
                continue
            x.pop("trail", None)
            x["t"] = local(x["ts_utc"])
            if periods is not None and x.get("link_ok"):
                p = periods.setdefault(did, [])
                if p and 0 <= (x["t"] - p[-1][1]).total_seconds() <= PERIOD_GAP_S:
                    p[-1][1] = x["t"]
                else:
                    p.append([x["t"], x["t"]])
            if x.get("armed"):
                if did not in now:
                    now[did] = {"drone": did, "rows": [], "closed": False}
                    flights.append(now[did])
                now[did]["rows"].append(x)
            elif did in now:
                now.pop(did)["closed"] = True
    return sorted(flights, key=lambda f: f["rows"][0]["t"])


def load_records(folder: str) -> list:
    out = []
    for p in glob.glob(os.path.join(folder, "D*_*.json")):
        try:
            with open(p, encoding="utf-8") as f:
                r = json.load(f)
            r["t"] = datetime.strptime(r["start"], "%Y-%m-%d %H:%M:%S").astimezone()
            out.append(r)
        except (OSError, ValueError, KeyError):
            continue
    return out


def load_params(did: int, when: datetime, commands: list, folder: str) -> tuple:
    """(settings at that time, text about their source): newest backup before `when` plus later changes in the log."""
    best = None
    for p in glob.glob(os.path.join(folder, f"drone{did}_backup_*.json")):
        try:
            t = datetime.strptime(os.path.basename(p)[len(f"drone{did}_backup_"):-5], "%Y%m%d_%H%M%S").astimezone()
        except ValueError:
            continue
        if t <= when and (best is None or t > best[0]):
            best = (t, p)
    if best is None:
        return {}, "no backup from before the flight: settings NOT RECORDED"
    try:
        with open(best[1], encoding="utf-8") as f:
            params = dict(json.load(f).get("params") or {})
    except (OSError, ValueError):
        return {}, "the backup could not be read: settings NOT RECORDED"
    n = 0
    for c in commands:
        if c["action"] == "PARAM_SET" and c["drone_id"] == did and c["status"] == "OK" and best[0] < c["t"] <= when:
            name, _, val = c["detail"].partition("=")
            try:
                params[name.strip()] = float(val)
                n += 1
            except ValueError:
                pass
    return params, f"backup of {best[0]:%d %b %Y %H:%M}" + (f" and {n} later change(s) made in the GCS" if n else "")


# ---------------------------------------------------------------- numbers
def vals(rows, key, i=None):
    """[(row, value)] of the rows that have this value."""
    out = []
    for r in rows:
        v = r.get(key)
        if v is not None and i is not None:
            v = v[i] if len(v) > i else None
        if v is not None:
            out.append((r, v))
    return out


def top(pairs, f=max):
    return f(pairs, key=lambda p: p[1]) if pairs else (None, None)


def metres(lat, lon, home):
    return ((lon - home[1]) * 111320 * math.cos(math.radians(home[0])), (lat - home[0]) * 111320)


def measure(f: dict):
    """Adds everything the report shows about one flight."""
    rows = f["rows"]
    t0 = f["t0"] = rows[0]["t"]
    for r in rows:
        r["s"] = (r["t"] - t0).total_seconds()
    f["seconds"] = rows[-1]["s"]
    air = [r for r in rows if (r.get("rel_alt_m") or 0) > TOOK_OFF_M]
    f["took_off"] = bool(air)
    f["air_s"] = air[-1]["s"] - air[0]["s"] if air else 0.0
    # Home is set again at every arming and can arrive a moment later: the last one is right for the whole flight
    homes = [(r["home_lat"], r["home_lon"]) for r in rows if r.get("home_lat")]
    f["home"] = homes[-1] if homes else None
    f["track"] = [(r, *metres(r["lat"], r["lon"], f["home"])) for r in rows if r.get("lat")] if homes else []
    f["dist"] = max((math.hypot(x, y) for _r, x, y in f["track"]), default=None)
    f["max_alt"], f["max_spd"] = top(vals(rows, "rel_alt_m")), top(vals(rows, "speed_h"))
    f["fall"], f["climb"] = top(vals(rows, "climb_rate"), min), top(vals(rows, "climb_rate"))
    f["min_v"], f["max_a"] = top(vals(rows, "battery_v"), min), top(vals(rows, "battery_a"))
    f["v0"] = next((v for _r, v in vals(rows, "battery_v")), None)
    f["v1"] = next((v for _r, v in reversed(vals(rows, "battery_v"))), None)
    f["pct0"] = next((v for _r, v in vals(rows, "battery_pct")), None)
    f["pct1"] = next((v for _r, v in reversed(vals(rows, "battery_pct"))), None)
    amps = [a for _r, a in vals(air, "battery_a")]
    f["avg_a"] = sum(amps) / len(amps) if amps else None
    f["mah"] = sum((a["battery_a"] or 0) * min(GAP_S, max(0.0, b["s"] - a["s"])) for a, b in zip(rows, rows[1:])) / 3.6 \
        if amps or vals(rows, "battery_a") else None
    # turning speed over about one second, from the heading; the short jitter of single values does not count
    spin, j = (None, 0.0), 0
    head = vals(rows, "heading_deg")
    for i, (r, h) in enumerate(head):
        while r["s"] - head[j][0]["s"] > 1.2:
            j += 1
        dt = r["s"] - head[j][0]["s"]
        if dt >= 0.6:
            turned = sum(abs((head[k + 1][1] - head[k][1] + 180) % 360 - 180) for k in range(j, i))
            if turned / dt > spin[1]:
                spin = (r, turned / dt)
    f["spin"] = spin
    f["gaps"] = [(a, b["s"] - a["s"]) for a, b in zip(rows, rows[1:]) if b["s"] - a["s"] > GAP_S]
    f["modes"] = []
    for r in rows:
        if not f["modes"] or f["modes"][-1][1] != r["mode"]:
            f["modes"].append((r, r["mode"]))
    f["fixes"] = {}
    for r in rows:
        f["fixes"][r.get("gps_fix")] = f["fixes"].get(r.get("gps_fix"), 0) + 1
    f["sats"] = top(vals(rows, "satellites"), min)
    f["vib"] = max((top(vals(rows, "vib", i)) for i in range(3)), key=lambda p: p[1] if p[1] is not None else -1)
    clips = [sum(v) for _r, v in vals(rows, "clips")]
    f["clips"] = clips[-1] - clips[0] if clips else None
    f["ekf"] = max((top(vals(rows, "ekf", i)) for i in range(3)), key=lambda p: p[1] if p[1] is not None else -1)
    m = [v for _r, v in vals(air, "motors") if len(v) == 4]
    f["motor_avg"] = [sum(x[i] for x in m) / len(m) for i in range(4)] if m else None


def judge(f: dict, params: dict) -> list:
    """[(level, text)] for one flight. Only from recorded values."""
    out = []
    at = lambda r: f"{r['t']:%H:%M:%S}"
    last = f["rows"][-1]
    if not f["closed"]:
        alt = last.get("rel_alt_m")
        out.append((BAD, f"The data ends at {at(last)} while the drone was still ARMED"
                         + (f" (height {alt:.1f} m)" if alt is not None else "") + ". No landing was recorded."))
    r, v = f["spin"]
    if r and v > SPIN_DPS:
        out.append((BAD, f"Fast spin: {v:.0f} degrees per second at {at(r)}."))
    r, v = f["fall"]
    if r and v < -FALL_MS:
        out.append((BAD, f"Fast fall: {-v:.1f} m/s down at {at(r)}."))
    for m in f["messages"]:
        if m["source"].endswith("_MSG") and (m.get("severity") if m.get("severity") is not None else 9) <= 3:
            out.append((BAD, f"The drone reported at {m['t']:%H:%M:%S}: {m['text']}"))
    r, v = f["max_a"]
    if r and f["avg_a"] and v > 2 * f["avg_a"]:
        out.append((BAD if v > 4 * f["avg_a"] else CHECK,
                    f"Current peak {v:.0f} A at {at(r)}, {r['s']:.0f} s after arming (average in the air {f['avg_a']:.0f} A)."))
    low, crit = params.get("BATT_LOW_VOLT") or 0, params.get("BATT_CRT_VOLT") or 0
    r, v = f["min_v"]
    if r and low and v < low:
        out.append((BAD if v < crit else CHECK, f"Battery went down to {v:.1f} V at {at(r)}; the low limit is {low:.1f} V."))
    rad = params.get("FENCE_RADIUS") or 0
    if params.get("FENCE_ENABLE") and int(params.get("FENCE_TYPE") or 0) & 2 and rad and f["dist"] and f["dist"] > 0.8 * rad:
        out.append((CHECK, f"Flew {f['dist']:.0f} m from home; the fence is at {rad:.0f} m."))
    if f["gaps"]:
        g = max(f["gaps"], key=lambda x: x[1])
        out.append((CHECK, f"{len(f['gaps'])} gap(s) without data, the longest {g[1]:.1f} s at {at(g[0])}."))
    if f["sats"][1] is not None and f["sats"][1] < 10:
        out.append((CHECK, f"Only {f['sats'][1]} satellites at {at(f['sats'][0])}."))
    r, v = f["vib"]
    if v is not None and v > VIBE_CHECK:
        out.append((BAD if v > VIBE_BAD else CHECK, f"Vibration {v:.0f} m/s² at {at(r)} (good is below {VIBE_CHECK:.0f})."))
    if f["clips"]:
        out.append((CHECK, f"The accelerometer was overloaded {f['clips']} time(s) (clipping)."))
    r, v = f["ekf"]
    if v is not None and v > EKF_CHECK:
        out.append((BAD if v > EKF_BAD else CHECK, f"Position estimate error (EKF) {v:.2f} at {at(r)} (good is below {EKF_CHECK})."))
    if f["motor_avg"] and max(f["motor_avg"]) - min(f["motor_avg"]) > MOTOR_SPREAD_US:
        hi = f["motor_avg"].index(max(f["motor_avg"])) + 1
        out.append((CHECK, f"Motors not balanced: motor {hi} works hardest, difference "
                           f"{max(f['motor_avg']) - min(f['motor_avg']):.0f} us (limit {MOTOR_SPREAD_US:.0f})."))
    return out


SETTINGS = [
    ("ARMING_CHECK", "Checks before arming", lambda v: v == 1, "should be 1 (all checks)"),
    ("FS_THR_ENABLE", "Transmitter lost failsafe", lambda v: v != 0, "is OFF"),
    ("FS_GCS_ENABLE", "Ground station lost failsafe", lambda v: v != 0, "is OFF"),
    ("SYSID_MYGCS", "Ground station number", lambda v: v == GCS_SYSID, f"should be {GCS_SYSID} (our GCS)"),
    ("FENCE_ENABLE", "Fence", lambda v: v == 1, "is OFF"),
    ("FENCE_RADIUS", "Fence radius (m)", None, ""), ("FENCE_ALT_MAX", "Fence height (m)", None, ""),
    ("FENCE_ACTION", "Fence action (1 = return home)", None, ""),
    ("RTL_ALT", "Return home height (cm)", None, ""),
    ("BATT_CAPACITY", "Battery capacity (mAh)", lambda v: v == BATTERY_MAH, f"should be {BATTERY_MAH} (our battery)"),
    ("BATT_LOW_VOLT", "Battery low (V)", lambda v: v > 0, "is not set"),
    ("BATT_FS_LOW_ACT", "Action at battery low (2 = return home)", lambda v: v != 0, "is OFF"),
    ("BATT_CRT_VOLT", "Battery critical (V)", lambda v: v > 0, "is not set"),
    ("BATT_FS_CRT_ACT", "Action at battery critical (1 = land)", lambda v: v != 0, "is OFF"),
    ("FS_EKF_ACTION", "Action at position estimate failure (1 = land)", lambda v: v != 0, "is OFF"),
]


def num(v, fmt=".1f", unit=""):
    return "NOT RECORDED" if v is None else f"{v:{fmt}}{unit}"


def mmss(s):
    return f"{int(s) // 60}:{int(s) % 60:02d}"


# ---------------------------------------------------------------- drawing
def text(d, x, y, s, size=7, color=SOFT, anchor="start", bold=False):
    d.add(String(x, y, s, fontSize=size, fillColor=color, textAnchor=anchor,
                 fontName="Helvetica-Bold" if bold else "Helvetica"))


def nice_step(span, n):
    raw = max(span, 1e-9) / n
    mag = 10 ** math.floor(math.log10(raw))
    return next(k * mag for k in (1, 2, 2.5, 5, 10) if k * mag >= raw * 0.999)


def chart(title, series, seconds, w, h=28 * mm, limit=None, zero=False, min_span=1.0):
    """series: [(name, [(row, value)], colour)]. One axis; a hole in the data stays a hole in the line."""
    d = Drawing(w, h)
    text(d, 0, h - 8, title, 8, INK, bold=True)
    pts = [v for _n, p, _c in series for _r, v in p]
    if not pts:
        d.add(Rect(0, 0, w, h - 14, fillColor=PANEL, strokeColor=None))
        text(d, w / 2, (h - 14) / 2 - 3, "NOT RECORDED", 8, SOFT, "middle")
        return d
    if len(series) > 1:
        x = w
        for name, _p, c in reversed(series):
            x -= stringWidth(name, "Helvetica", 7)
            text(d, x, h - 8, name, 7, INK)
            d.add(Line(x - 11, h - 5.5, x - 3, h - 5.5, strokeColor=c, strokeWidth=2))
            x -= 19
    ref = [limit[0]] if limit else []
    lo, hi = min(pts + ref + ([0] if zero else [])), max(pts + ref)
    if hi - lo < min_span:
        lo, hi = ((lo + hi - min_span) / 2, (lo + hi + min_span) / 2) if not zero else (lo, lo + min_span)
    step = nice_step(hi - lo, 3)
    lo, hi = math.floor(lo / step + 1e-6) * step, math.ceil(hi / step - 1e-6) * step
    x0, y0, x1, y1 = 26, 11, w - 4, h - 16
    X = lambda s: x0 + (x1 - x0) * s / max(seconds, 1.0)
    Y = lambda v: y0 + (y1 - y0) * (v - lo) / (hi - lo)
    for i in range(int(round((hi - lo) / step)) + 1):
        v = lo + i * step
        d.add(Line(x0, Y(v), x1, Y(v), strokeColor=GRID, strokeWidth=0.5))
        text(d, x0 - 3, Y(v) - 2.4, f"{v:g}" if abs(v) > 1e-9 else "0", 6.5, SOFT, "end")
    ts = next(k for k in (5, 10, 20, 30, 60, 120, 300, 600, 1200, 3600) if k * 9 >= seconds or k == 3600)
    for k in range(int(seconds // ts) + 1):
        text(d, X(k * ts), 2, mmss(k * ts), 6.5, SOFT, "middle")
    if limit:
        d.add(Line(x0, Y(limit[0]), x1, Y(limit[0]), strokeColor=LEVEL[BAD], strokeWidth=0.8, strokeDashArray=[3, 2]))
        text(d, x0 + 3, Y(limit[0]) + 2, limit[1], 6.5, INK)
    for _n, p, c in series:
        part = []
        for i, (r, v) in enumerate(p):
            if part and r["s"] - p[i - 1][0]["s"] > GAP_S:
                if len(part) >= 4:
                    d.add(PolyLine(part, strokeColor=c, strokeWidth=1.2, fillColor=None))
                part = []
            part += [X(r["s"]), Y(v)]
        if len(part) >= 4:
            d.add(PolyLine(part, strokeColor=c, strokeWidth=1.2, strokeLineJoin=1, fillColor=None))
    return d


def track_map(f, params, size):
    d = Drawing(size, size)
    text(d, 0, size - 8, "Path seen from above", 8, INK, bold=True)
    box = size - 14
    d.add(Rect(0, 0, size, box, fillColor=PANEL, strokeColor=None))
    if len(f["track"]) < 2:
        text(d, size / 2, box / 2, "NOT RECORDED", 8, SOFT, "middle")
        return d
    fence = params.get("FENCE_RADIUS") if params.get("FENCE_ENABLE") and int(params.get("FENCE_TYPE") or 0) & 2 else None
    far = max(5.0, f["dist"])
    show_fence = bool(fence) and fence < far * 3
    reach = max(far, fence if show_fence else 0) * 1.12
    k = min(size, box) / 2 / reach
    cx, cy = size / 2, box / 2
    if show_fence:
        d.add(Circle(cx, cy, fence * k, fillColor=None, strokeColor=LEVEL[BAD], strokeWidth=0.8, strokeDashArray=[3, 2]))
        text(d, cx, cy + fence * k - 8, f"fence {fence:.0f} m", 6.5, INK, "middle")
    line = [c for _r, x, y in f["track"] for c in (cx + x * k, cy + y * k)]
    d.add(PolyLine(line, strokeColor=SERIES[0], strokeWidth=1.3, strokeLineJoin=1, fillColor=None))
    white = colors.white
    d.add(Circle(cx, cy, 4, fillColor=INK, strokeColor=white, strokeWidth=1))
    text(d, cx - 6, cy - 8, "HOME", 6.5, INK, "end", bold=True)
    d.add(Circle(line[-2], line[-1], 4, fillColor=SERIES[1], strokeColor=white, strokeWidth=1))
    label = "LANDED" if f["closed"] else "LAST DATA"
    end = line[-2] > size * 0.7
    text(d, line[-2] + (-6 if end else 6), line[-1] + 4, label, 6.5, INK, "end" if end else "start", bold=True)
    bar = nice_step(reach, 2)
    d.add(Line(8, 8, 8 + bar * k, 8, strokeColor=INK, strokeWidth=1.2))
    text(d, 8, 11, f"{bar:g} m", 6.5, INK)
    text(d, size - 8, box - 10, "N ^", 7, INK, "end", bold=True)
    return d


def table(data, widths, head=True, style=SMALL):
    bold = ParagraphStyle("b", parent=style, fontName="Helvetica-Bold")
    rows = [[c if not isinstance(c, str) else Paragraph(escape(c), bold if head and i == 0 else style) for c in r]
            for i, r in enumerate(data)]
    t = Table(rows, colWidths=[W * x / sum(widths) for x in widths], repeatRows=1 if head else 0)
    t.setStyle(TableStyle([
        ("VALIGN", (0, 0), (-1, -1), "TOP"), ("LINEBELOW", (0, 0), (-1, -1), 0.4, GRID),
        ("TOPPADDING", (0, 0), (-1, -1), 2.5), ("BOTTOMPADDING", (0, 0), (-1, -1), 2.5),
        ("LEFTPADDING", (0, 0), (-1, -1), 4), ("RIGHTPADDING", (0, 0), (-1, -1), 4)]
        + ([("BACKGROUND", (0, 0), (-1, 0), PANEL)] if head else [])))
    return t


def level_text(level):
    return Paragraph(level, ParagraphStyle("l", parent=SMALL, fontName="Helvetica-Bold", textColor=LEVEL[level]))


def findings_table(rows):
    return table([[level_text(lv), who, tx] for lv, who, tx in rows], [11, 13, 76], head=False, style=P)


# ---------------------------------------------------------------- the report
def build(session: str, out_path: str, records_dir: str, backup_dir: str) -> dict:
    periods = {}
    flights = load_flights(session, periods)
    commands = [dict(c, t=local(c["ts_utc"])) for c in read_lines(os.path.join(session, "commands.jsonl"))]
    messages = [dict(m, t=local(m["ts_utc"])) for m in read_lines(os.path.join(session, "messages.jsonl"))]
    records = load_records(records_dir)
    keep = []
    for f in flights:
        measure(f)
        a = f["rows"][0]["t"]
        inside = lambda t: -1.0 <= (t - a).total_seconds() <= f["seconds"] + 2.0
        f["commands"] = [c for c in commands if c["drone_id"] == f["drone"] and inside(c["t"])]
        f["messages"] = [m for m in messages if m.get("drone_id") == f["drone"] and m.get("raw_type") != "COMMAND_ACK"
                         and inside(m["t"])]
        f["record"] = next((r for r in records if r["drone"] == f["drone"] and abs((r["t"] - a).total_seconds()) <= 4), None)
        near = [c for c in commands if c["drone_id"] == f["drone"] and c["action"] == "SVC_CMD_209"
                and -5 <= (c["t"] - a).total_seconds() <= f["seconds"] + 2]
        if f["record"] is None and not f["took_off"] and near:
            continue                                    # a motor test reports ARMED too
        keep.append(f)
    if not keep:
        raise LookupError("no flight in this session")
    day = keep[-1]["t0"].date()
    flights = [f for f in keep if f["t0"].date() == day]
    ids = sorted({f["drone"] for f in flights})
    try:
        with open(os.path.join(session, "session.json"), encoding="utf-8") as fh:
            sim = bool(json.load(fh).get("simulator"))
    except (OSError, ValueError):
        sim = False
    sim = sim or any((f["record"] or {}).get("simulator") for f in flights)

    found, settings = [], {}
    for n, f in enumerate(flights, 1):
        f["n"] = n
        f["params"], f["params_from"] = load_params(f["drone"], f["t0"], commands, backup_dir)
        settings[f["drone"]] = (f["params"], f["params_from"])
        f["found"] = judge(f, f["params"])
        found += [(lv, f"Flight {n} (D{f['drone']})", tx) for lv, tx in f["found"]]
    for did, (par, _src) in settings.items():
        if not par:
            found.append((CHECK, f"Drone {did}", "Settings NOT RECORDED: no backup from before the flight."))
        for name, _label, good, why in SETTINGS:
            if par and good and name in par and not good(par[name]):
                found.append((CHECK, f"Drone {did}", f"Setting {name} = {par[name]:g} {why}."))
        mine = [f for f in flights if f["drone"] == did]
        if not any("RTK" in str(k) for f in mine for k in f["fixes"]):
            found.append((INFO, f"Drone {did}", "RTK was not used: the GPS never reported RTK FLOAT or RTK FIXED."))
        low = par.get("BATT_LOW_VOLT") or 0
        wrong = [f for f in mine if f["pct1"] is not None and f["pct1"] <= 5 and low and f["v1"] and f["v1"] > low + 0.5]
        if wrong:
            f = wrong[-1]
            used, cap = sum(x["mah"] or 0 for x in mine if x["n"] <= f["n"]), par.get("BATT_CAPACITY") or 0
            pcts = [p for x in mine if x["n"] <= f["n"] for p in (x["pct0"], x["pct1"]) if p is not None]
            same = all(b <= a for a, b in zip(pcts, pcts[1:]))      # it never went up: one battery, not changed
            found.append((CHECK, f"Drone {did}", f"Battery percent showed {f['pct1']} % although the battery still had {f['v1']:.1f} V"
                          + (f", after about {used:.0f} mAh" if same else "") + f". The percent is calculated with BATT_CAPACITY = {cap:.0f} mAh"
                          + ("." if cap == BATTERY_MAH else f", but the battery has {BATTERY_MAH} mAh.")))
        missing = [w for w, k in (("vibration", "vib"), ("EKF error", "ekf"), ("motor outputs", "motor_avg"))
                   if all((f[k][1] if isinstance(f[k], tuple) else f[k]) is None for f in mine)]
        if missing:
            found.append((CHECK, f"Drone {did}", "NOT RECORDED: " + ", ".join(missing)
                          + ". So this report cannot say if they were good. See the .BIN log on the SD card."))
    order = {BAD: 0, CHECK: 1, INFO: 2}
    found.sort(key=lambda r: order[r[0]])
    n_bad, n_check = (sum(1 for r in found if r[0] == lv) for lv in (BAD, CHECK))

    s = []
    s.append(Paragraph(f"NIDAR flight report{' - SIMULATOR' if sim else ''}", H1))
    s.append(Paragraph(f"{day:%A, %d %B %Y} &nbsp;|&nbsp; Drone {' and '.join(map(str, ids))} &nbsp;|&nbsp; "
                       f"{flights[0]['t0']:%H:%M} to {flights[-1]['rows'][-1]['t']:%H:%M} local time", P))
    s.append(Spacer(1, 6))
    col, verdict = ((LEVEL[BAD], f"{n_bad} PROBLEM(S) FOUND") if n_bad else
                    (LEVEL[CHECK], f"{n_check} THING(S) TO CHECK") if n_check else
                    (LEVEL["OK"], "NO PROBLEM FOUND IN THE RECORDED DATA"))
    v = Table([[Paragraph(verdict, ParagraphStyle("v", parent=P, fontName="Helvetica-Bold", fontSize=13, leading=16,
                                                  textColor=colors.white))]], colWidths=[W])
    v.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), col), ("LEFTPADDING", (0, 0), (-1, -1), 10),
                           ("TOPPADDING", (0, 0), (-1, -1), 7), ("BOTTOMPADDING", (0, 0), (-1, -1), 8)]))
    s += [v, Spacer(1, 8)]

    def best(key, fn=max):
        xs = [f[key][1] if isinstance(f[key], tuple) else f[key] for f in flights]
        xs = [x for x in xs if x is not None]
        return fn(xs) if xs else None
    flown = [f for f in flights if f["took_off"]]
    tiles = [("Flights in the air", str(len(flown))), ("Time in the air", mmss(sum(f["air_s"] for f in flights))),
             ("Highest", num(best("max_alt"), ".1f", " m")), ("Farthest", num(best("dist"), ".0f", " m")),
             ("Lowest battery", num(best("min_v", min), ".1f", " V")), ("Highest current", num(best("max_a"), ".0f", " A"))]
    big = ParagraphStyle("big", parent=P, fontName="Helvetica-Bold", fontSize=14, leading=18)
    t = Table([[[Paragraph(a, SOFTP), Paragraph(b, big)] for a, b in tiles]], colWidths=[W / 6] * 6)
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, -1), PANEL), ("INNERGRID", (0, 0), (-1, -1), 2, colors.white)]))
    s.append(t)

    s.append(Paragraph("What needs attention", H2))
    s.append(findings_table(found) if found else Paragraph("Nothing found in the recorded data.", P))

    s.append(Paragraph("All flights", H2))
    data = [["No.", "Drone", "Armed", "Armed time", "In the air", "Highest", "Farthest", "Battery start / lowest", "Used", "Modes", "End"]]
    for f in flights:
        data.append([str(f["n"]), f"D{f['drone']}", f"{f['t0']:%H:%M:%S}", mmss(f["seconds"]),
                     mmss(f["air_s"]) if f["took_off"] else "did not take off", num(f["max_alt"][1], ".1f", " m"),
                     num(f["dist"], ".0f", " m"), f"{num(f['v0'], '.1f')} / {num(f['min_v'][1], '.1f', ' V')}",
                     num(f["mah"], ".0f", " mAh"), " > ".join(m for _r, m in f["modes"]),
                     "disarmed" if f["closed"] else "STILL ARMED"])
    s.append(table(data, [5, 7, 11, 9, 10, 9, 10, 14, 11, 13, 12]))
    s.append(Spacer(1, 4))
    for did in ids:
        when = ", ".join(f"{a:%H:%M} to {b:%H:%M}" for a, b in periods.get(did, []) if a.date() == day or b.date() == day)
        s.append(Paragraph(f"<b>Drone {did}: data was recorded only from {when or 'NOT RECORDED'}.</b> "
                           "A flight at another time, or flown without this GCS connected, is NOT in this report.", P))
    s.append(Paragraph("Height is above the take-off point, from the air pressure and GPS of the drone; it can drift 1 to 3 m. Used mAh is calculated from the current about 4 times per second, so it is approximate. "
                       "Times are the clock of the GCS computer.", SOFTP))

    s += mission_part(session)

    s.append(KeepTogether([
        Paragraph("To fill in by hand (the GCS cannot know this)", H2),
        table([["Pilot", "", "Observer", ""], ["Place and weather, wind", "", "Battery number", ""],
               ["Take-off weight", "", "Damage after landing", ""], ["Aim of the flight", "", "Aim reached?", ""],
               ["Notes", "", "", ""]], [18, 32, 18, 32], head=False, style=P)]))

    for f in flights:
        s += flight_page(f)

    s += [PageBreak(), Paragraph("Settings on the drone at the last flight", H2)]
    for did, (par, src) in settings.items():
        s.append(Paragraph(f"<b>Drone {did}</b>: {escape(src)}", P))
        if par:
            rows = [["Setting", "Meaning", "Value", "Result"]]
            for name, label, good, why in SETTINGS:
                v = par.get(name)
                res = "NOT RECORDED" if v is None else "" if good is None else "OK" if good(v) else level_text(CHECK)
                rows.append([name, label, "--" if v is None else f"{v:g}", res])
            s += [table(rows, [24, 42, 16, 18]), Spacer(1, 8)]
    fw = sorted({(m["drone_id"], m["text"]) for m in messages if m["source"].endswith("_MSG")
                 and m["text"].startswith(("ArduCopter V", "Pixhawk", "Frame:")) and m["t"] <= flights[-1]["rows"][-1]["t"]})
    if fw:
        s += [Paragraph("Autopilot", H2)] + [Paragraph(f"Drone {d}: {escape(x)}", P) for d, x in fw if d in ids]
    s += [Paragraph("Limits used in this report", H2),
          Paragraph(f"Fast fall over {FALL_MS:.0f} m/s; fast spin over {SPIN_DPS:.0f} degrees per second; vibration over "
                    f"{VIBE_CHECK:.0f} (check) and {VIBE_BAD:.0f} m/s² (problem); EKF error over {EKF_CHECK} and {EKF_BAD}; "
                    f"motor difference over {MOTOR_SPREAD_US:.0f} us; current peak over 2 times (check) and 4 times (problem) "
                    "the average; distance over 80 % of the fence radius.", P),
          Paragraph("The GCS receives only a few values per second. A shorter peak can be missed. For an accident always "
                    "read the .BIN log from the SD card of the drone.", P),
          Paragraph(f"Made {datetime.now():%d %b %Y %H:%M} from {escape(os.path.abspath(session))}", SOFTP)]

    def foot(c, doc):
        c.saveState()
        c.setFont("Helvetica", 7.5)
        c.setFillColor(SOFT)
        c.drawString(15 * mm, 9 * mm, f"NIDAR flight report, {day:%d %b %Y}{', SIMULATOR' if sim else ''}")
        c.drawRightString(A4[0] - 15 * mm, 9 * mm, f"Page {doc.page}")
        c.restoreState()
    SimpleDocTemplate(out_path, pagesize=A4, leftMargin=15 * mm, rightMargin=15 * mm, topMargin=14 * mm, bottomMargin=16 * mm,
                      title=f"NIDAR flight report {day:%d %b %Y}", author="NIDAR GCS").build(s, onFirstPage=foot, onLaterPages=foot)
    return {"name": f"NIDAR_report_D{'_D'.join(map(str, ids))}_{flights[0]['t0']:%Y%m%d_%H%M}{'_SIMULATOR' if sim else ''}.pdf",
            "simulator": sim, "day": f"{day:%d %b %Y}", "flights": len(flights), "problems": n_bad, "checks": n_check, "found": found,
            "periods": {d: [[f"{a:%H:%M}", f"{b:%H:%M}"] for a, b in p] for d, p in periods.items()}}


def flight_charts(f, facts) -> list:
    rows, sec, par, s = f["rows"], f["seconds"], f["params"], []
    size = 68 * mm
    ft = table(facts, [48, 52], head=False)
    ft._argW = [(W - size - 5 * mm) * x for x in (0.46, 0.54)]
    pair = Table([[track_map(f, par, size), ft]], colWidths=[size + 5 * mm, W - size - 5 * mm])
    pair.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "TOP"), ("LEFTPADDING", (0, 0), (-1, -1), 0), ("RIGHTPADDING", (0, 0), (-1, -1), 0)]))
    s += [pair, Spacer(1, 6)]
    low = par.get("BATT_LOW_VOLT")
    s += [chart("Height above home (m)", [("", vals(rows, "rel_alt_m"), SERIES[0])], sec, W, zero=True),
          chart("Battery (V)", [("", vals(rows, "battery_v"), SERIES[0])], sec, W, limit=(low, f"low limit {low:g} V") if low and f["min_v"][1] and f["min_v"][1] < low + 1.5 else None),
          chart("Current (A)", [("", vals(rows, "battery_a"), SERIES[0])], sec, W, zero=True)]
    names = ("left/right", "front/back", "up/down")
    if f["vib"][1] is not None:
        s.append(chart("Vibration (m/s²)", [(names[i], vals(rows, "vib", i), SERIES[i]) for i in range(3)], sec, W, zero=True, min_span=10.0,
                       limit=(VIBE_CHECK, "check") if f["vib"][1] > VIBE_CHECK * 0.6 else None))
    if vals(rows, "motors", 0):
        s.append(chart("Motor outputs (us)", [(f"motor {i + 1}", vals(rows, "motors", i), SERIES[i]) for i in range(4)], sec, W, min_span=100.0))
    none = [n for n, k in (("vibration", "vib"), ("motor outputs", "motors")) if not vals(rows, k)]
    if none:
        s.append(Paragraph(f"NOT RECORDED: {' and '.join(none)}.", SOFTP))
    return s


def flight_page(f) -> list:
    rows, sec = f["rows"], f["seconds"]
    armed_by = (f["record"] or {}).get("armed_by")
    s = [PageBreak() if f["took_off"] or f["n"] == 1 else Spacer(1, 10), Paragraph(f"Flight {f['n']} - Drone {f['drone']} - {f['t0']:%H:%M:%S} to {rows[-1]['t']:%H:%M:%S}", H2),
         Paragraph(f"Armed by: {escape({'pilot': 'pilot (transmitter)', 'single_flight': 'GCS, SINGLE FLIGHT page'}.get(armed_by, armed_by or 'NOT RECORDED'))}", P), Spacer(1, 4)]
    fixes = ", ".join(f"{k or 'none'} {100 * n / len(rows):.0f} %" for k, n in sorted(f["fixes"].items(), key=lambda x: -x[1]))
    pct = "NOT RECORDED" if f["pct0"] is None else f"{f['pct0']} % to {f['pct1']} %"
    facts = [["Armed / in the air", f"{mmss(sec)} / {mmss(f['air_s'])}"], ["Highest / farthest", f"{num(f['max_alt'][1], '.1f', ' m')} / {num(f['dist'], '.1f', ' m')}"],
             ["Fastest", num(f["max_spd"][1], ".1f", " m/s")],
             ["Return home (RTL) used", ", ".join(f"at {r['t']:%H:%M:%S}" for r, m in f["modes"] if "RTL" in str(m)) or "no"],
             ["Climb / descent", f"{num(f['climb'][1], '.1f')} / {num(f['fall'][1], '.1f', ' m/s')}"],
             ["Battery start, lowest, end", f"{num(f['v0'], '.1f')}, {num(f['min_v'][1], '.1f')}, {num(f['v1'], '.1f', ' V')}"],
             ["Battery percent shown", pct],
             ["Current average / highest", f"{num(f['avg_a'], '.0f') if f['took_off'] else '--'} / {num(f['max_a'][1], '.0f', ' A')}"], ["Used", num(f["mah"], ".0f", " mAh")],
             ["GPS", fixes], ["Fewest satellites", num(f["sats"][1], "d")], ["Highest vibration", num(f["vib"][1], ".0f", " m/s²")],
             ["Highest EKF error", num(f["ekf"][1], ".2f")],
             ["Motors 1 to 4 average", ", ".join(f"{x:.0f}" for x in f["motor_avg"]) + " us" if f["motor_avg"] else "NOT RECORDED"]]
    if not f["took_off"]:                 # on the ground only: no map and no charts
        s.append(table([facts[i] for i in (0, 5, 7, 9)], [30, 70], head=False))
    else:
        s += flight_charts(f, facts)
    if f["found"]:
        s.append(KeepTogether([Paragraph("What needs attention in this flight", H2),
                               table([[level_text(lv), tx] for lv, tx in f["found"]], [12, 88], head=False, style=P)]))
    ev = [(f["rows"][0]["t"], "ARMED")] + [(r["t"], f"Mode {m}") for r, m in f["modes"]]
    ev += [(m["t"], f"Drone: {m['text']}" if m["source"].endswith("_MSG") else m["text"].split("\n")[0]) for m in f["messages"]]
    ev += [(c["t"], f"GCS command {c['action']}: {c['status']} {c['detail'].splitlines()[0][:140] if c['detail'] else ''}") for c in f["commands"]]
    ev.append((rows[-1]["t"], "DISARMED" if f["closed"] else "LAST DATA, STILL ARMED"))
    ev.sort(key=lambda e: e[0])
    s += [Paragraph("What happened, in order", H2),
          table([["Time", "After arming", "Event"]] + [[f"{t:%H:%M:%S}", f"{max(0, (t - f['t0']).total_seconds()):.0f} s", x] for t, x in ev[:200]],
                [12, 13, 75])]
    if len(ev) > 200:
        s.append(Paragraph(f"{len(ev) - 200} more lines are in messages.jsonl.", SOFTP))
    return s


def mission_part(session: str) -> list:
    """Survivors, kits and rule-book numbers, from final_report.json that SAVE REPORT writes."""
    try:
        with open(os.path.join(session, "final_report.json"), encoding="utf-8") as fh:
            r = json.load(fh)
    except (OSError, ValueError):
        return []
    if not (r.get("survivors") or r.get("kits_delivered") or r.get("events") or r.get("planned_area_ha") or r.get("total_time_s")):
        return []
    pct, area = r.get("searched_pct"), r.get("planned_area_ha")
    s = [Paragraph("Rescue mission", H2), table([
        ["Total time", mmss(r["total_time_s"]), "15 min bonus / 30 min limit",
         f"{'YES' if r['within_15m_bonus'] else 'NO'} / {'OK' if r['within_30m_limit'] else 'EXCEEDED'}"],
        ["Area searched", "NOT RECORDED" if pct is None else f"{pct:.0f} % of {area:.2f} ha", "People found", str(r["people_found"])],
        ["Kits dropped", str(r["total_kits_dropped"]), "Manual interventions", str(r["manual_interventions"])],
        ["Failsafes / aborts", f"{r['failsafe_events']} / {r['abort_events']}", "Link losses", str(r["link_losses"])]],
        [20, 30, 28, 22], head=False, style=P)]
    if r.get("survivors"):
        s += [Spacer(1, 5), table([["Person", "Position", "Status", "Seen twice?"]] + [
            [x["label"], f"{x['lat']:.6f}, {x['lon']:.6f}", x["status"], ", ".join(x.get("dup_with") or [])] for x in r["survivors"]], [15, 40, 25, 20])]
    if r.get("kits_delivered"):
        s += [Spacer(1, 5), table([["Kit", "For", "Drop time (UTC)"]] + [
            [f"D{k['drone_id']} kit {k.get('kit_num') or ''}", str(k["label"]), k["time_text"]] for k in r["kits_delivered"]], [30, 35, 35])]
    if r.get("events"):
        s += [Spacer(1, 5), table([["Time", "Drone", "Type", "What"]] + [
            [f"{local(e['ts_utc']):%H:%M:%S}", f"D{e['drone']}" if e["drone"] else "D1+D2", e["kind"], e["what"]] for e in r["events"]], [12, 10, 18, 60])]
    return s


# ---------------------------------------------------------------- where the file goes
def is_wsl() -> bool:
    try:
        with open("/proc/version", encoding="utf-8") as f:
            return "microsoft" in f.read().lower()
    except OSError:
        return False


def linux_downloads(home: str) -> str:
    """The Downloads folder of the Linux desktop. Its name can be in another language: user-dirs.dirs says it."""
    try:
        with open(os.path.join(home, ".config", "user-dirs.dirs"), encoding="utf-8") as f:
            for line in f:
                if line.strip().startswith("XDG_DOWNLOAD_DIR="):
                    path = line.split("=", 1)[1].strip().strip('"').replace("$HOME", home)
                    if os.path.isabs(path) and os.path.realpath(path) != os.path.realpath(home):
                        return path
    except OSError:
        pass
    return os.path.join(home, "Downloads")


def download_folders() -> list:
    """Where the PDF goes. Linux: Downloads. Windows with WSL: the Windows Downloads folder first, then the Linux one.
    NIDAR_REPORT_DIR replaces both. With a changed HOME (all tests) nothing is written outside that HOME."""
    if os.environ.get("NIDAR_REPORT_DIR"):
        return [os.environ["NIDAR_REPORT_DIR"]]
    home, me = os.path.expanduser("~"), pwd.getpwuid(os.getuid())
    out = [linux_downloads(home)]
    # Only under WSL: a Linux computer can also have a Windows disk at /mnt/c
    if is_wsl() and os.path.realpath(home) == os.path.realpath(me.pw_dir):
        skip = ("default", "default user", "public", "all users", "defaultapppool")
        win = [p for p in glob.glob("/mnt/c/Users/*/Downloads")
               if p.split("/")[4].lower() not in skip and os.access(p, os.W_OK)]
        same = [p for p in win if p.split("/")[4].lower() == me.pw_name.lower()]
        if same or len(win) == 1:
            out.insert(0, (same or win)[0])
    return out


def deliver(src: str, folder: str, name: str) -> str:
    """Copy into the folder. If the old copy is open in a PDF reader, Windows locks it: then use a new name."""
    os.makedirs(folder, exist_ok=True)
    tmp = os.path.join(folder, f".{name}.tmp")
    shutil.copyfile(src, tmp)
    dst = os.path.join(folder, name)
    try:
        os.replace(tmp, dst)
    except OSError:
        dst = os.path.join(folder, f"{name[:-4]}_{time.strftime('%H%M%S')}.pdf")
        os.replace(tmp, dst)
    return dst


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", nargs="?", help="session folder; without it the newest one with a flight")
    ap.add_argument("--log-dir", default="logs")
    ap.add_argument("--out", help="folder for the PDF (default: Downloads)")
    ap.add_argument("--keep-sim", action="store_true", help="a simulator report stays in the session folder")
    a = ap.parse_args(argv)
    home = os.path.expanduser("~/.nidar_gcs")
    todo = [a.session] if a.session else sorted(glob.glob(os.path.join(os.path.expanduser(a.log_dir), "2*/")), reverse=True)
    for session in todo:
        pdf = os.path.join(session, "flight_report.pdf")
        try:
            info = build(session, pdf + ".tmp", os.path.join(home, "flights"), os.path.join(home, "backups"))
        except LookupError:
            continue
        os.replace(pdf + ".tmp", pdf)
        info["path"] = os.path.abspath(pdf)
        if not (a.keep_sim and info["simulator"]):
            saved, errors = [], []
            for folder in [a.out] if a.out else download_folders():
                try:
                    saved.append(deliver(pdf, folder, info["name"]))
                except OSError as e:                # one folder is enough
                    errors.append(str(e))
            if saved:
                info["path"], info["copies"] = saved[0], saved
            else:
                info["copy_error"] = "; ".join(errors)
        print(json.dumps(info))
        return 0
    print(json.dumps({"error": "no flight recorded"}))
    return NO_FLIGHT


if __name__ == "__main__":
    sys.exit(main())
