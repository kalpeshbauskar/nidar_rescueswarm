"""Pure-Python logic for live flight telemetry, battery cell safety, vibration,
motor balance, failsafe banner, pre-arm plain-English translation, mission timer,
and radio link load (no Qt dependency).

ArduPilot Vibration reference:
  https://ardupilot.org/copter/docs/common-measuring-vibration.html
  - < 30 m/s^2: normally acceptable
  - >= 30 m/s^2: may experience altitude/position estimation issues (WATCH)
  - >= 60 m/s^2: nearly always causes altitude/position hold problems (ACT NOW)
"""
import json
import math
import os
import shutil
import time

from gcs import error_help
from gcs import logic
from gcs import single_flight_logic as sfl

BATTERY_CFG_PATH = os.path.expanduser("~/.nidar_gcs/battery_cfg.json")
MISSION_TIMER_STATE_PATH = os.path.expanduser("~/.nidar_gcs/mission_timer.json")

DEFAULT_CELL_COUNT = 6
MIN_CELL_RESTING_V = 4.0       # < 4.0 V/cell at rest -> BATTERY NOT FULL (locks real takeoff)
VIB_WARN_MS2 = 30.0            # ArduPilot Measuring Vibration docs
VIB_CRIT_MS2 = 60.0            # ArduPilot Measuring Vibration docs
MOTOR_IMBALANCE_US = 120.0     # max - min PWM across active motors (steady hover trim spread)
MOTOR_IMBALANCE_MIN_S = 4.0    # averaged/sustained over >= 4 s in steady flight
STEADY_ATT_DEG = 8.0           # |roll| and |pitch| < 8 deg
STEADY_YAW_DPS = 15.0          # |yaw_rate| < 15 deg/s

BONUS_LIMIT_S = 15 * 60.0
MISSION_LIMIT_S = 30 * 60.0
TIMER_YELLOW_S = 13 * 60.0
TIMER_RED_S = 27 * 60.0

# Per-message staleness thresholds (~3x expected interval)
STALE_THRESHOLDS_S = {
    "heartbeat": 3.0,      # 1 Hz -> 3 s
    "position": 1.5,       # 5 Hz -> ~0.6-1.5 s
    "attitude": 1.5,       # 3 Hz -> ~1-1.5 s
    "vfr_hud": 2.0,        # 2 Hz -> ~1.5-2 s
    "gps_raw": 4.0,        # 1 Hz -> 4 s
    "gps2_raw": 4.0,
    "ekf": 4.0,            # 1 Hz -> 4 s
    "rc": 3.0,             # 1 Hz -> 3 s
    "servo": 4.0,          # 1 Hz -> 4 s
    "vibration": 4.0,      # 1 Hz -> 4 s
    "battery": 6.0,        # 0.5-1 Hz -> 6 s
    "wind": 8.0,           # 0.5 Hz -> 8 s
    "landed_state": 2.5,   # 2 Hz -> 2.5 s
    "sys_status": 4.0,     # 1 Hz -> 4 s
    # home_position stays valid until it changes or link is lost
}

# Status severity colors (always paired with a word: GOOD, WATCH, ACT NOW, NO DATA)
STATUS_GOOD = "GOOD"
STATUS_WATCH = "WATCH"
STATUS_ACT = "ACT NOW"
STATUS_NODATA = "NO DATA"

STATUS_HEX = {
    STATUS_GOOD: "#4ADE80",
    STATUS_WATCH: "#fbbf24",
    STATUS_ACT: "#FCA5A5",
    STATUS_NODATA: "#B6C2CF",
}


def is_msg_fresh(msg_ts: dict, kind: str, now_mono: float = None, link_ok: bool = True) -> bool:
    """True iff `kind` was received within its per-message staleness window."""
    if not link_ok:
        return False
    if kind == "home":
        return (msg_ts or {}).get("home") is not None
    ts = (msg_ts or {}).get(kind)
    if ts is None:
        return False
    lim = STALE_THRESHOLDS_S.get(kind, 3.0)
    now = time.monotonic() if now_mono is None else now_mono
    return (now - float(ts)) <= lim


def gps_sats_text(ss: dict, now_mono: float = None) -> str:
    """"GPS1 14 | GPS2 12", each from its own fresh message. "--" = not received (or no second GPS)."""
    link = bool((ss.get("telemetry") or {}).get("link_ok"))
    out = []
    for name, kind, key in (("GPS1", "gps_raw", "gps1_sats"), ("GPS2", "gps2_raw", "gps2_sats")):
        n = ss.get(key) if is_msg_fresh(ss.get("msg_ts"), kind, now_mono, link) else None
        out.append(f"{name} {n if n is not None else '--'}")
    return " | ".join(out)


def gps_used_text(ss: dict) -> str:
    """"USES GPS2", only when the drone has two GPS units."""
    c = ss.get("gps_used")
    if not c or ss.get("gps2_sats") is None:
        return ""
    return f"USES {c['used']}" + ("" if c["sure"] else " (estimate)")


def gps_full_text(ss: dict, now_mono: float = None) -> str:
    """Both units with fix, satellites and HDOP, and the one that the drone uses."""
    link = bool((ss.get("telemetry") or {}).get("link_ok"))
    out = []
    for n, kind in ((1, "gps_raw"), (2, "gps2_raw")):
        u = (ss.get("gps_units") or {}).get(n)
        if u and is_msg_fresh(ss.get("msg_ts"), kind, now_mono, link):
            fix, sats, hdop = u
            out.append(f"GPS{n}: {logic.GPS_FIX_TYPES.get(fix, f'FIX_{fix}')}, {'--' if sats is None else sats} sats, "
                       f"HDOP {'--' if hdop is None else f'{hdop:.2f}'}")
    used = gps_used_text(ss)
    return " | ".join(out) + (f" | the drone {used.replace('USES', 'uses')}" if used else "")


def load_battery_cells(path: str = BATTERY_CFG_PATH) -> dict:
    try:
        with open(path, "r", encoding="utf-8") as fh:
            d = json.load(fh)
        return {1: int(d.get("1", DEFAULT_CELL_COUNT)), 2: int(d.get("2", DEFAULT_CELL_COUNT))}
    except Exception:
        return {1: DEFAULT_CELL_COUNT, 2: DEFAULT_CELL_COUNT}


def cells_for(did: int, cells: dict, is_simulator: bool, params: dict) -> int:
    """Cell count to judge the pack with. ONLY a proven simulator may differ from the operator's setting:
    SITL has its own pack (SIM_BATT_VOLTAGE, 12.6 V = 3 full cells)."""
    if is_simulator:
        v = float((params or {}).get("SIM_BATT_VOLTAGE") or 12.6)
        return max(1, int(round(v / 4.2)))
    return int((cells or {}).get(did, DEFAULT_CELL_COUNT))


def save_battery_cells(cells: dict, path: str = BATTERY_CFG_PATH) -> bool:
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as fh:
            json.dump({"1": int(cells.get(1, DEFAULT_CELL_COUNT)),
                       "2": int(cells.get(2, DEFAULT_CELL_COUNT))}, fh, indent=2)
        return True
    except Exception:
        return False


def evaluate_battery_safety(
    *,
    voltage_v,
    pct,
    cells: int,
    armed: bool,
    min_voltage_v,
    batt_low_volt_param=None,
    batt_ok_fresh: bool = True,
) -> dict:
    """Evaluate battery status for pre-arm (resting) and in-flight.
    - Before arming: < 4.0 V/cell -> ACT NOW 'BATTERY NOT FULL' (blocks real takeoff even if %==100).
    - Checks % vs voltage disagreement.
    - In flight: compares against BATT_LOW_VOLT (suppressing takeoff sag via min/sustained check in caller).
    """
    if not batt_ok_fresh or voltage_v is None:
        return {
            "status": STATUS_NODATA, "label": "--",
            "not_full_block": True, "disagree": False,
            "detail": "--",
        }
    v = float(voltage_v)
    c = max(1, int(cells or DEFAULT_CELL_COUNT))
    vpc = v / c
    low_v = float(batt_low_volt_param) if (batt_low_volt_param is not None and float(batt_low_volt_param) > 0) else (3.5 * c)

    # Check % vs voltage agreement
    disagree = False
    if pct is not None:
        p = float(pct)
        if (p >= 90.0 and vpc < 3.95) or (p <= 20.0 and vpc >= 3.95):
            disagree = True

    if vpc > sfl.MAX_CELL_V:
        msg = f"CELL COUNT WRONG: {v:.2f}V is {vpc:.2f}V/cell for {c}S"
        return {"status": STATUS_ACT, "label": msg, "not_full_block": True, "disagree": disagree,
                "detail": f"ACT NOW: {msg}"}

    if not armed:
        if vpc < MIN_CELL_RESTING_V:
            msg = f"BATTERY NOT FULL ({v:.2f}V = {vpc:.2f}V/cell < {MIN_CELL_RESTING_V:.1f}V/cell)"
            if disagree and pct is not None:
                msg += f" | % ({pct:.0f}%) disagrees with voltage"
            return {
                "status": STATUS_ACT, "label": msg,
                "not_full_block": True, "disagree": disagree,
                "detail": f"ACT NOW: {msg}",
            }
        if disagree:
            return {
                "status": STATUS_WATCH,
                "label": f"% ({pct:.0f}%) and voltage ({v:.2f}V) disagree",
                "not_full_block": False, "disagree": True,
                "detail": f"WATCH: {v:.2f}V ({vpc:.2f}V/cell) vs {pct:.0f}%",
            }
        pct_s = f"{pct:.0f}% " if pct is not None else ""
        return {
            "status": STATUS_GOOD,
            "label": f"{pct_s}{v:.2f}V ({vpc:.2f}V/cell)",
            "not_full_block": False, "disagree": False,
            "detail": f"GOOD: {pct_s}{v:.2f}V ({vpc:.2f}V/cell)",
        }

    # In flight
    min_s = f" (min {min_voltage_v:.2f}V)" if min_voltage_v is not None else ""
    if v <= low_v:
        return {
            "status": STATUS_ACT,
            "label": f"{v:.2f}V <= BATT_LOW_VOLT {low_v:.1f}V{min_s}",
            "not_full_block": False, "disagree": disagree,
            "detail": f"ACT NOW: {v:.2f}V{min_s}",
        }
    if v <= low_v + 0.6:
        return {
            "status": STATUS_WATCH,
            "label": f"{v:.2f}V near BATT_LOW_VOLT {low_v:.1f}V{min_s}",
            "not_full_block": False, "disagree": disagree,
            "detail": f"WATCH: {v:.2f}V{min_s}",
        }
    pct_s = f"{pct:.0f}% " if pct is not None else ""
    return {
        "status": STATUS_GOOD,
        "label": f"{pct_s}{v:.2f}V{min_s}",
        "not_full_block": False, "disagree": disagree,
        "detail": f"GOOD: {pct_s}{v:.2f}V{min_s}",
    }


def estimate_flight_time_left_s(
    *,
    armed: bool,
    had_flight: bool,
    airborne_s: float,
    battery_v,
    avg_current_a,
    batt_pct,
    batt_capacity_mah,
    mah_used=None,
    dist_home_m: float = 0.0,
    cruise_speed_ms: float = 5.0,
    flight_elapsed_s: float = 0.0,
) -> tuple:
    """Estimate flight time left (seconds) keeping return+land+20% reserve.
    Uses measured current AND % burn rate, returning the LOWER estimate.
    Returns (est_s_or_None, label_str)."""
    if not armed or not had_flight or airborne_s < 5.0:
        return None, "--"
    if battery_v is None or avg_current_a is None or float(avg_current_a) <= 1.0:
        return None, "--"
    cap = float(batt_capacity_mah or 22000.0)
    cur_a = float(avg_current_a)
    cur_ma = cur_a * 1000.0

    # Estimate remaining mAh from consumed mAh (or % if consumed missing)
    rem_mah = None
    if mah_used is not None and float(mah_used) >= 0.0:
        rem_mah = max(0.0, cap - float(mah_used))
    elif batt_pct is not None:
        rem_mah = max(0.0, cap * (float(batt_pct) / 100.0))
    if rem_mah is None:
        return None, "--"

    # Reserve: 20% of pack + time to fly home + 30 s descent/land
    reserve_mah = 0.20 * cap
    ret_s = (float(dist_home_m) / max(1.0, float(cruise_speed_ms))) + 30.0
    ret_mah = (ret_s / 3600.0) * cur_ma
    usable_mah = max(0.0, rem_mah - reserve_mah - ret_mah)
    est_curr_s = (usable_mah / cur_ma) * 3600.0

    est_s = est_curr_s
    # Also compute % burn-rate estimate if pct dropped measurably, and take the LOWER one
    if batt_pct is not None and flight_elapsed_s > 15.0:
        pct_f = float(batt_pct)
        used_pct = max(0.0, 100.0 - pct_f)
        if used_pct >= 2.0:
            rate_pct_per_s = used_pct / flight_elapsed_s
            usable_pct = max(0.0, pct_f - 20.0 - (ret_s * rate_pct_per_s))
            est_pct_s = usable_pct / rate_pct_per_s
            est_s = min(est_curr_s, est_pct_s)

    mins, secs = divmod(int(max(0.0, est_s)), 60)
    return est_s, f"{mins:02d}:{secs:02d} estimate"


def find_motor_channels(params: dict) -> list:
    """Find motor output indices (1..16) from SERVOn_FUNCTION 33..36 (Motor1..Motor4)."""
    if not params:
        return []
    motors = []
    for ch in range(1, 17):
        fn = params.get(f"SERVO{ch}_FUNCTION")
        if fn is not None and int(round(float(fn))) in (33, 34, 35, 36):
            motors.append((int(round(float(fn))), ch))
    motors.sort(key=lambda x: x[0])
    return [ch for _fn, ch in motors]


def evaluate_motor_balance(
    servo_outputs: list,
    motor_channels: list,
    avg_spread_us,
    imbalance_dur_s: float,
    servo_fresh: bool = True,
) -> dict:
    """Evaluate motor PWM outputs and sustained steady-flight spread warning."""
    if not servo_fresh or not servo_outputs or not motor_channels:
        return {"status": STATUS_NODATA, "text": "--", "spread_us": None}
    vals = []
    for ch in motor_channels:
        idx = ch - 1
        if 0 <= idx < len(servo_outputs) and servo_outputs[idx] is not None:
            vals.append(int(servo_outputs[idx]))
    if len(vals) < 2:
        return {"status": STATUS_NODATA, "text": "--", "spread_us": None}
    spread = float(avg_spread_us) if avg_spread_us is not None else float(max(vals) - min(vals))
    if imbalance_dur_s >= MOTOR_IMBALANCE_MIN_S and spread > MOTOR_IMBALANCE_US:
        return {
            "status": STATUS_WATCH,
            "text": f"WATCH: {vals} (diff {spread:.0f} us)",
            "spread_us": spread,
        }
    return {
        "status": STATUS_GOOD,
        "text": f"GOOD: {vals} (diff {spread:.0f} us)",
        "spread_us": spread,
    }


def evaluate_vibration(vib, baseline_clips, vib_fresh: bool = True) -> dict:
    """Evaluate vibration against ArduPilot 30/60 m/s^2 thresholds & new clipping."""
    if not vib_fresh or not vib or len(vib) < 6:
        return {"status": STATUS_NODATA, "text": "--", "new_clip": False}
    vx, vy, vz, c0, c1, c2 = float(vib[0]), float(vib[1]), float(vib[2]), int(vib[3]), int(vib[4]), int(vib[5])
    peak = max(vx, vy, vz)
    new_clip = False
    if baseline_clips is not None:
        new_clip = (c0 > baseline_clips[0]) or (c1 > baseline_clips[1]) or (c2 > baseline_clips[2])

    clip_s = f"clip {c0}/{c1}/{c2}"
    if peak >= VIB_CRIT_MS2:
        return {
            "status": STATUS_ACT,
            "text": f"ACT NOW: X={vx:.1f} Y={vy:.1f} Z={vz:.1f} m/s^2 ({clip_s})",
            "new_clip": new_clip,
        }
    if peak >= VIB_WARN_MS2 or new_clip:
        why = "NEW CLIPPING" if new_clip else f">= {VIB_WARN_MS2:.0f} m/s^2"
        return {
            "status": STATUS_WATCH,
            "text": f"WATCH ({why}): X={vx:.1f} Y={vy:.1f} Z={vz:.1f} m/s^2 ({clip_s})",
            "new_clip": new_clip,
        }
    return {
        "status": STATUS_GOOD,
        "text": f"GOOD: X={vx:.1f} Y={vy:.1f} Z={vz:.1f} m/s^2 ({clip_s})",
        "new_clip": False,
    }


def _point_to_segment_dist_m(lat: float, lon: float, p1: tuple, p2: tuple) -> float:
    lat0 = lat
    cos_lat = math.cos(math.radians(lat0))
    px = 0.0
    py = 0.0
    ax = (float(p1[1]) - lon) * 111320.0 * cos_lat
    ay = (float(p1[0]) - lat) * 111320.0
    bx = (float(p2[1]) - lon) * 111320.0 * cos_lat
    by = (float(p2[0]) - lat) * 111320.0
    abx, aby = bx - ax, by - ay
    denom = abx * abx + aby * aby
    if denom <= 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / denom))
    cx, cy = ax + t * abx, ay + t * aby
    return math.hypot(px - cx, py - cy)


def compute_fence_clearances(
    lat, lon, rel_alt_m, home_lat, home_lon, params: dict, fence_poly: list = None
) -> tuple:
    """Return (nearest_fence_side_m_or_None, alt_left_m_or_None)."""
    alt_left = None
    fence_alt = (params or {}).get("FENCE_ALT_MAX")
    if rel_alt_m is not None and fence_alt is not None and float(fence_alt) > 0:
        alt_left = float(fence_alt) - float(rel_alt_m)

    side_m = None
    if lat is not None and lon is not None:
        dists = []
        if fence_poly and len(fence_poly) >= 3:
            for i in range(len(fence_poly)):
                d = _point_to_segment_dist_m(float(lat), float(lon), fence_poly[i], fence_poly[(i + 1) % len(fence_poly)])
                dists.append(d)
        ftype = int((params or {}).get("FENCE_TYPE") or 0)
        frad = float((params or {}).get("FENCE_RADIUS") or 0.0)
        if (ftype & 2) and frad > 0 and home_lat is not None and home_lon is not None:
            dlat = (float(lat) - float(home_lat)) * 111320.0
            dlon = (float(lon) - float(home_lon)) * 111320.0 * math.cos(math.radians(float(lat)))
            dists.append(max(0.0, frad - math.hypot(dlat, dlon)))
        if dists:
            side_m = min(dists)
    return side_m, alt_left


def bearing_and_arrow(lat1: float, lon1: float, lat2: float, lon2: float) -> tuple:
    """Distance (m), bearing (deg 0..360), and 8-way compass arrow from p1 to p2."""
    dlat = (float(lat2) - float(lat1)) * 111320.0
    dlon = (float(lon2) - float(lon1)) * 111320.0 * math.cos(math.radians(0.5 * (float(lat1) + float(lat2))))
    dist = math.hypot(dlat, dlon)
    brg = (math.degrees(math.atan2(dlon, dlat)) + 360.0) % 360.0
    arrows = ("↑", "↗", "→", "↘", "↓", "↙", "←", "↖")
    arrow = arrows[int((brg + 22.5) // 45) % 8]
    return dist, brg, arrow


def translate_prearm_message(raw: str) -> tuple:
    """Translate an ArduCopter PreArm message into (plain_english, what_to_do)."""
    txt = (raw or "").strip()
    known = error_help.explain_drone_text(txt)
    if known:
        return known
    low = txt.lower()
    if "compass" in low or "mag" in low:
        return ("Compass / magnetometer check failed", "Move away from metal/power lines or calibrate compass on SERVICE page.")
    if "gps" in low or "hdop" in low or "position estimate" in low:
        return ("GPS / EKF position not ready", "Wait outdoors for 3D fix, low HDOP, and EKF convergence.")
    if "accel" in low or "ins" in low or "imu" in low:
        return ("Accelerometer / IMU calibration or health issue", "Keep drone still; calibrate accelerometer on SERVICE page.")
    if "baro" in low:
        return ("Barometer sensor issue", "Check air pressure sensor / reboot flight controller.")
    if "battery" in low or "batt" in low or "volt" in low:
        return ("Battery voltage or capacity check failed", "Check battery charge (>= 4.0 V/cell) and power module settings.")
    if "fence" in low:
        return ("Geofence check failed", "Verify drone is inside fence, fence is uploaded, and FENCE_ALT_MAX is above home.")
    if "rc" in low or "radio" in low or "throttle" in low:
        return ("RC transmitter not ready or throttle not low", "Turn on RC transmitter, lower throttle stick, and check RC calibration.")
    if "safety" in low:
        return ("Hardware safety switch is still engaged", "Press and hold the hardware safety switch on the drone until solid.")
    if "logging" in low or "sd" in low:
        return ("Flight controller SD card / logging issue", "Check that a working microSD card is inserted in the flight controller.")
    if "ekf" in low or "ahrs" in low:
        return ("EKF / attitude estimator still aligning", "Keep drone level and still for 10-15 s until EKF settles.")
    return (txt, "Fix the reported condition before arming.")


def classify_failsafe_banner(
    *,
    did: int,
    real_mode: str,
    armed: bool,
    statustexts_mono: list,
    proximity_alert,
    now_mono: float = None,
) -> dict:
    """Part B9: Inspect recent failsafe events and compare with the drone's REAL mode.
    If a failsafe triggered and the drone did not enter RTL/SMART_RTL/LAND/ALT_HOLD,
    report 'NO REACTION - PILOT TAKE OVER'."""
    now = time.monotonic() if now_mono is None else now_mono
    mode_u = (real_mode or "--").upper()
    reactive_modes = sfl.FAILSAFE_MODES

    if proximity_alert is not None and did == 1:
        dh, dv = proximity_alert
        return {
            "key": "PROX",
            "drone_id": 0,
            "what": f"DRONES TOO CLOSE ({dh:.1f} m horiz, {dv:.1f} m vert)",
            "doing": f"D1={mode_u}",
            "time_str": time.strftime("%H:%M:%S"),
        }

    for ts, txt in reversed(statustexts_mono or ()):
        if (now - float(ts)) > 8.0:
            break
        if not sfl.is_active_failsafe_text(txt) and "low battery" not in (txt or "").lower() and "gps glitch" not in (txt or "").lower():
            continue          # e.g. "Radio Failsafe Cleared"
        tl = (txt or "").lower()
        if "cleared" in tl:
            continue
        kind = None
        if "battery failsafe" in tl or "low battery" in tl:
            kind = "LOW BATTERY FAILSAFE"
        elif "radio failsafe" in tl:
            kind = "LOST RADIO FAILSAFE"
        elif "gcs failsafe" in tl:
            kind = "LOST GCS FAILSAFE"
        elif "fence" in tl and ("breach" in tl or "failsafe" in tl):
            kind = "FENCE BREACH FAILSAFE"
        elif "ekf failsafe" in tl or "gps glitch" in tl or "failsafe: ekf" in tl:
            kind = "EKF / GPS TROUBLE FAILSAFE"
        elif "failsafe" in tl:
            kind = (txt or "").strip().upper()

        if kind is not None:
            if armed and mode_u not in reactive_modes and "continuing" in tl:
                doing = f"Drone CONTINUES in {mode_u} (its FS_OPTIONS setting)"
            elif armed and mode_u not in reactive_modes and (now - float(ts)) < 1.0:
                doing = f"waiting for the drone's reaction (mode={mode_u})"
            elif armed and mode_u not in reactive_modes:
                doing = f"NO REACTION - PILOT TAKE OVER (mode={mode_u})"
            else:
                doing = f"Drone in {mode_u}"
            return {
                "key": f"D{did}:{kind}:{float(ts):.1f}",     # a NEW failsafe alarms again after CONFIRM
                "drone_id": did,
                "what": kind,
                "doing": doing,
                "time_str": time.strftime("%H:%M:%S"),
            }
    return None


def save_mission_timer_state(state: dict, path: str = MISSION_TIMER_STATE_PATH) -> bool:
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(state, fh, indent=2)
        return True
    except Exception:
        return False


def load_mission_timer_state_if_active(
    any_drone_armed: bool, current_flight_sig: str = None, path: str = MISSION_TIMER_STATE_PATH
) -> dict:
    """Requirement 10: Restore saved mission time ONLY if a drone is still armed and it is the same flight."""
    if not any_drone_armed:
        return None
    try:
        with open(path, "r", encoding="utf-8") as fh:
            st = json.load(fh)
        if not st or not st.get("mission_started_wall") or st.get("mission_stopped_wall") is not None:
            return None
        age = time.time() - float(st["mission_started_wall"])
        if not 0.0 <= age <= MISSION_LIMIT_S + 600.0:
            return None         # yesterday's flight, not this one
        if current_flight_sig and st.get("flight_sig") and st.get("flight_sig") != current_flight_sig:
            return None
        return st
    except Exception:
        return None


def size_text(n: int) -> str:
    return f"{n / 1024 ** 3:.2f} GB" if n >= 1024 ** 3 else f"{n / 1024 ** 2:.1f} MB"


def free_disk_space_text(path: str) -> tuple:
    """Return (free_bytes, human_text)."""
    try:
        usage = shutil.disk_usage(os.path.expanduser(path))
        free_b = usage.free
        if free_b >= 1024 ** 3:
            return free_b, f"{free_b / (1024 ** 3):.1f} GB"
        return free_b, f"{free_b / (1024 ** 2):.0f} MB"
    except Exception:
        return 0, "--"


def evaluate_grouped_checks(
    did: int,
    *,
    service_snap: dict,
    legacy_checks: list,
    cells: int,
    is_simulator: bool,
    rec_status: dict,
    now_mono: float = None,
) -> tuple:
    """Build grouped CHECK page items for one drone.
    Returns (all_green: bool, groups: list[(group_title, [(key, label, status_word, detail_text)])]).
    Uses STATUS_GOOD / STATUS_WATCH / STATUS_ACT / STATUS_NODATA with colour + word + units."""
    now = time.monotonic() if now_mono is None else now_mono
    tel = (service_snap or {}).get("telemetry") or {}
    params = (service_snap or {}).get("params") or {}
    msg_ts = (service_snap or {}).get("msg_ts") or {}
    link_ok = bool(tel.get("link_ok"))
    armed = bool(tel.get("armed"))

    # Legacy check lookup
    leg = {k: (st, det) for k, _lbl, st, det in (legacy_checks or ())}

    def _from_leg(k: str, title: str):
        st, det = leg.get(k, ("GREY", "--"))
        sl = (st or "").lower()
        if sl == "green":
            return (k, title, STATUS_GOOD, f"GOOD: {det}")
        if sl == "yellow":
            return (k, title, STATUS_WATCH, f"WATCH: {det}")
        if sl == "red":
            return (k, title, STATUS_ACT, f"ACT NOW: {det}")
        return (k, title, STATUS_NODATA, "--")

    # 1. Position group
    sats_req = 8 if is_simulator else 10
    gps_fresh = is_msg_fresh(msg_ts, "gps_raw", now, link_ok)
    if not gps_fresh:
        pos_fix = ("pos_fix", "GPS Fix", STATUS_NODATA, "--")
        pos_sats = ("pos_sats", f"Satellites (>={sats_req})", STATUS_NODATA, "--")
        pos_hdop = ("pos_hdop", "HDOP (unitless)", STATUS_NODATA, "--")
    else:
        gf = tel.get("gps_fix") or "--"
        gf_ok = gf.upper() in sfl.GOOD_GPS_FIXES
        pos_fix = ("pos_fix", "GPS Fix", STATUS_GOOD if gf_ok else STATUS_ACT,
                   f"{'GOOD' if gf_ok else 'ACT NOW'}: {gf}  [{gps_full_text(service_snap, now)}]")
        sats = tel.get("satellites")
        if sats is None:
            pos_sats = ("pos_sats", f"Satellites (>={sats_req})", STATUS_NODATA, "--")
        else:
            ok_s = int(sats) >= sats_req
            pos_sats = ("pos_sats", f"Satellites (>={sats_req})", STATUS_GOOD if ok_s else STATUS_ACT,
                        f"{'GOOD' if ok_s else 'ACT NOW'}: {int(sats)} sats (need >={sats_req})  [{gps_sats_text(service_snap, now)}]")
        hdop = service_snap.get("hdop")
        hdop_lim = float(params.get("GPS_HDOP_GOOD") or 140.0) / 100.0
        if hdop is None:
            pos_hdop = ("pos_hdop", "HDOP (unitless)", STATUS_NODATA, "--")
        else:
            ok_h = float(hdop) <= hdop_lim
            pos_hdop = ("pos_hdop", "HDOP (unitless)", STATUS_GOOD if ok_h else STATUS_ACT,
                        f"{'GOOD' if ok_h else 'ACT NOW'}: {float(hdop):.2f} (<= {hdop_lim:.2f})")

    ekf_fresh = is_msg_fresh(msg_ts, "ekf", now, link_ok)
    if not ekf_fresh:
        pos_ekf = ("pos_ekf", "EKF Variance", STATUS_NODATA, "--")
    else:
        ev = max(
            float(service_snap.get("ekf_vel_var") or 0.0),
            float(service_snap.get("ekf_pos_var") or 0.0),
            float(service_snap.get("ekf_compass_var") or 0.0),
        )
        eth = float(params.get("FS_EKF_THRESH") or 0.8)
        ok_e = ev < eth
        pos_ekf = ("pos_ekf", "EKF Variance", STATUS_GOOD if ok_e else STATUS_ACT,
                   f"{'GOOD' if ok_e else 'ACT NOW'}: {ev:.2f} (< {eth:.2f})")

    home_ok = is_msg_fresh(msg_ts, "home", now, link_ok) and service_snap.get("home_lat") is not None
    pos_home = ("pos_home", "Home Set", STATUS_GOOD if home_ok else (STATUS_ACT if link_ok else STATUS_NODATA),
                f"GOOD: {service_snap.get('home_lat'):.5f}, {service_snap.get('home_lon'):.5f}" if home_ok
                else ("ACT NOW: Home not set yet" if link_ok else "--"))

    # 2. Sensors group (Gyro, Accel, Compass, Baro, Vibration — NO lidar)
    sys_fresh = is_msg_fresh(msg_ts, "sys_status", now, link_ok)
    pres = int(service_snap.get("sensors_present") or 0)
    enab = int(service_snap.get("sensors_enabled") or 0)
    hlth = int(service_snap.get("sensors_health") or 0)
    sensor_rows = []
    for bit, sname in ((1 << 0, "Gyro"), (1 << 1, "Accelerometer"), (1 << 2, "Compass"), (1 << 3, "Barometer")):
        if not sys_fresh:
            sensor_rows.append((f"sen_{sname.lower()}", sname, STATUS_NODATA, "--"))
        elif not (pres & bit) or not (enab & bit):
            sensor_rows.append((f"sen_{sname.lower()}", sname, STATUS_NODATA, "--"))
        elif hlth & bit:
            sensor_rows.append((f"sen_{sname.lower()}", sname, STATUS_GOOD, "GOOD: OK"))
        else:
            sensor_rows.append((f"sen_{sname.lower()}", sname, STATUS_ACT, "ACT NOW: UNHEALTHY"))

    vib_ev = evaluate_vibration(
        service_snap.get("vibration"), service_snap.get("baseline_clips"),
        is_msg_fresh(msg_ts, "vibration", now, link_ok),
    )
    sensor_rows.append(("sen_vib", "Vibration", vib_ev["status"], vib_ev["text"]))

    # 3. Power group
    batt_fresh = is_msg_fresh(msg_ts, "battery", now, link_ok)
    batt_ev = evaluate_battery_safety(
        voltage_v=tel.get("battery_v"),
        pct=tel.get("battery_pct"),
        cells=cells,
        armed=armed,
        min_voltage_v=service_snap.get("min_voltage_v"),
        batt_low_volt_param=params.get("BATT_LOW_VOLT"),
        batt_ok_fresh=batt_fresh,
    )
    c_volts = service_snap.get("cell_voltages") or []
    if c_volts and batt_fresh:
        lo = min(c_volts) / 1000.0
        cst_ = STATUS_GOOD if (lo >= MIN_CELL_RESTING_V or (armed and lo >= 3.7)) else STATUS_ACT
        cell_row = ("pwr_cell", "Lowest Cell", cst_, f"{cst_}: {lo:.2f} V (of {len(c_volts)} measured)")
    elif batt_fresh and tel.get("battery_v") is not None:
        # No cell monitor on this drone: say so, and judge the average. A weak single cell stays unseen.
        cell_row = ("pwr_cell", "Average Cell (NO cell monitor)", batt_ev["status"],
                    f"{batt_ev['status']}: {float(tel['battery_v']) / max(1, cells):.2f} V average")
    else:
        cell_row = ("pwr_cell", "Lowest Cell", STATUS_NODATA, "--")
    power_rows = [
        ("pwr_volt", f"Battery ({cells}S)", batt_ev["status"], batt_ev["detail"]),
        cell_row,
    ]

    # 4. Control group
    rc_fresh = is_msg_fresh(msg_ts, "rc", now, link_ok)
    chans = service_snap.get("rc_channels") or []
    rc_live = rc_fresh and len(chans) >= 4 and all(800 <= int(c or 0) <= 2200 for c in chans[:4])
    rc_row = ("ctl_rc", "Radio Controller", STATUS_GOOD if rc_live else (STATUS_ACT if link_ok else STATUS_NODATA),
              "GOOD: Live sticks (ch1-4 OK)" if rc_live else ("ACT NOW: No live RC signal" if link_ok else "--"))

    thr_fs = params.get("FS_THR_ENABLE")
    rc_fs_row = (
        "ctl_rcfs", "Radio Failsafe",
        STATUS_NODATA if not link_ok or thr_fs is None else (STATUS_GOOD if float(thr_fs) > 0 else STATUS_ACT),
        "--" if (not link_ok or thr_fs is None) else (
            f"GOOD: Enabled (FS_THR_ENABLE={int(thr_fs)})" if float(thr_fs) > 0 else "ACT NOW: OFF (FS_THR_ENABLE=0)"
        ),
    )

    # Safety switch: ArduCopter enables the MOTOR_OUTPUTS bit only while the switch does not block the motors
    pre_texts = list(service_snap.get("prearm_messages") or ())
    mot_bit = 1 << 15
    if not sys_fresh or not (pres & mot_bit):
        safety_row = ("ctl_safety", "Safety Switch", STATUS_NODATA, "--")
    elif enab & mot_bit:
        safety_row = ("ctl_safety", "Safety Switch", STATUS_GOOD, "GOOD: Motors allowed (off or no switch)")
    else:
        safety_row = ("ctl_safety", "Safety Switch", STATUS_ACT, "ACT NOW: Safety switch blocks the motors")
    mode_row = (
        "ctl_mode", "Flight Mode",
        STATUS_NODATA if not is_msg_fresh(msg_ts, "heartbeat", now, link_ok) else STATUS_GOOD,
        "--" if not is_msg_fresh(msg_ts, "heartbeat", now, link_ok) else f"GOOD: {tel.get('mode') or '--'}",
    )

    # 5. Safety group (includes Requirement 11: GCS failsafe off = YELLOW warning with plain explanation)
    batt_fs = params.get("BATT_FS_LOW_ACT")
    batt_fs_row = (
        "saf_battfs", "Low Battery Action",
        STATUS_NODATA if (not link_ok or batt_fs is None) else (STATUS_GOOD if float(batt_fs) > 0 else STATUS_ACT),
        "--" if (not link_ok or batt_fs is None) else (
            f"GOOD: Action={int(batt_fs)}" if float(batt_fs) > 0 else "ACT NOW: OFF (BATT_FS_LOW_ACT=0)"
        ),
    )
    gcs_fs = params.get("FS_GCS_ENABLE")
    if not link_ok or gcs_fs is None:
        gcs_fs_row = ("saf_gcsfs", "Lost GCS Link Action", STATUS_NODATA, "--")
    elif float(gcs_fs) <= 0:
        gcs_fs_row = (
            "saf_gcsfs", "Lost GCS Link Action", STATUS_WATCH if is_simulator else STATUS_ACT,
            f"{'WATCH' if is_simulator else 'ACT NOW'}: GCS failsafe is OFF (FS_GCS_ENABLE=0) — drone will NOT return home if laptop link drops",
        )
    else:
        gcs_fs_row = (
            "saf_gcsfs", "Lost GCS Link Action", STATUS_GOOD,
            f"GOOD: {sfl.describe_gcs_link_loss_behavior(params).replace('LINK LOST ACTION ', '')}",
        )

    safety_rows = [
        _from_leg("fence", "Fence Loaded & On"),
        _from_leg("fence_alt", "FENCE_ALT_MAX"),
        _from_leg("rtl_alt", "RTL Height"),
        batt_fs_row,
        gcs_fs_row,
    ]

    # 6. Recording group
    log_bit = 1 << 24   # MAV_SYS_STATUS_LOGGING
    if not sys_fresh:
        sd_row = ("rec_sd", "Drone SD / Log", STATUS_NODATA, "--")
    elif not (pres & log_bit):
        sd_row = ("rec_sd", "Drone SD / Log", STATUS_NODATA, "-- (drone does not report logging)")
    elif hlth & log_bit:
        sd_row = ("rec_sd", "Drone SD / Log", STATUS_GOOD, "GOOD: Drone logging OK")
    else:
        sd_row = ("rec_sd", "Drone SD / Log", STATUS_ACT, "ACT NOW: Drone SD / logging unhealthy")

    rec_ok = bool((rec_status or {}).get("active"))
    rec_err = (rec_status or {}).get("write_error")
    laptop_row = (
        "rec_laptop", "Laptop Recording",
        STATUS_ACT if rec_err else (STATUS_GOOD if rec_ok else STATUS_WATCH),
        f"ACT NOW: Write failed ({rec_err})" if rec_err else ("GOOD: Writing session logs" if rec_ok else "WATCH: Waiting for log write"),
    )

    # 7. Mission group
    mission_rows = [
        _from_leg("link", "Link"),
        _from_leg("wpnav_speed", "WPNAV_SPEED"),
        _from_leg("rtl_loit", "RTL_LOIT_TIME"),
        _from_leg("plan_ok", "Plan OK"),
        _from_leg("rally_pt", "ABORT Rally"),
        _from_leg("pad_wait", "Pad Wait Pt"),
        _from_leg("bays", "Bays Closed"),
        _from_leg("camera", "Camera"),
        _from_leg("rtk", "RTK Corrections"),
    ]

    # 8. Pre-Arm group (from SYS_STATUS bit 1<<28 + plain-English PreArm messages)
    prearm_bit = 1 << 28
    if not sys_fresh:
        pa_rows = [("pa_sys", "SYS_STATUS Pre-Arm", STATUS_NODATA, "--")]
    else:
        pa_ok = bool((enab & prearm_bit) and (hlth & prearm_bit)) and len(pre_texts) == 0
        if pa_ok:
            pa_rows = [("pa_sys", "SYS_STATUS Pre-Arm", STATUS_GOOD, "GOOD: Pre-arm checks passed")]
        else:
            if pre_texts:
                pa_rows = []
                for idx, raw in enumerate(pre_texts[-4:]):
                    plain, todo = translate_prearm_message(raw)
                    pa_rows.append((f"pa_{idx}", f"Pre-Arm #{idx + 1}", STATUS_ACT, f"ACT NOW: {plain} -> {todo}"))
            else:
                pa_rows = [("pa_sys", "SYS_STATUS Pre-Arm", STATUS_ACT, "ACT NOW: Pre-arm failed (click RE-CHECK PRE-ARM)")]

    groups = [
        ("Position", [pos_fix, pos_sats, pos_hdop, pos_ekf, pos_home]),
        ("Sensors", sensor_rows),
        ("Power", power_rows),
        ("Control", [rc_row, rc_fs_row, safety_row, mode_row]),
        ("Safety", safety_rows),
        ("Recording", [sd_row, laptop_row]),
        ("Mission", mission_rows),
        ("Pre-Arm (SYS_STATUS)", pa_rows),
    ]

    if not is_simulator:
        ac, mg = params.get("ARMING_CHECK"), params.get("SYSID_MYGCS")
        for key, title, val, want in (("saf_arming", "ARMING_CHECK", ac, 1.0),
                                      ("saf_mygcs", "SYSID_MYGCS", mg, float(sfl.GCS_SYSID))):
            if not link_ok or val is None:
                safety_rows.append((key, title, STATUS_NODATA, "--"))
            else:
                w = STATUS_GOOD if float(val) == want else STATUS_ACT
                safety_rows.append((key, title, w, f"{w}: {float(val):g} (need {want:g})"))

    # READY needs a measured, not-red result in EVERY row. WATCH rows are named next to READY.
    all_green = all(st not in (STATUS_ACT, STATUS_NODATA) for _g, rows in groups for _k, _lbl, st, _det in rows)
    return all_green, groups

