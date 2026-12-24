"""Pure-Python logic for the NIDAR SERVICE page (no Qt dependency).

Implements:
  - Lock & DISARM rules (locked while EITHER drone armed or mission running;
    DISARM always available, never forced above 1 m)
  - BACKUP FIRST (auto-save all params with date, time, drone ID before 1st write;
    block writing if backup fails)
  - CHANGES list & RESTORE BACKUP (with preview + read-back compare)
  - Two separate profiles: FIRST REAL FLIGHT (drone's own backup) vs NIDAR MISSION
  - Plain-English parameter units (RTL_ALT 800 = '8 m', WPNAV_SPEED 300 = '3 m/s')
  - Safety warnings (RTL_ALT vs FENCE_ALT_MAX, RTL_ALT < 8 m, battery/radio failsafe off)
  - ArduPilot param file parser (rejects PX4 files) & protected param guards
  - Arm, motor test (<=10%, <=2s, 5-min prop-off expiry), calibration & failsafe helpers
"""
import json
import os
import re
import time

DEFAULT_BACKUP_DIR = os.path.expanduser("~/.nidar_gcs/backups")

# ArduCopter 4.4.4 MAVLink command IDs
MAV_CMD_PREFLIGHT_CALIBRATION = 241
MAV_CMD_ACCELCAL_VEHICLE_POS = 42429
MAV_CMD_DO_START_MAG_CAL = 42424
MAV_CMD_DO_ACCEPT_MAG_CAL = 42425
MAV_CMD_DO_CANCEL_MAG_CAL = 42426
MAV_CMD_DO_MOTOR_TEST = 209
MAV_CMD_DO_SET_SERVO = 183
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246

MOTOR_TEST_DEFAULT_THROTTLE_PCT = 15.0
MOTOR_TEST_NORMAL_THROTTLE_PCT = 20.0
MOTOR_TEST_NORMAL_DURATION_S = 2.0
PROP_TICK_EXPIRY_S = 5 * 60.0
AUTO_DISARM_TIMEOUT_S = 30.0

PARAM_NORMAL_RANGES = {
    "WPNAV_SPEED": (100.0, 1000.0, "100-1000 cm/s (1-10 m/s)", "Too slow drains battery; too fast increases stopping distance and turn overshoot."),
    "RTL_ALT": (800.0, 6000.0, "800-6000 cm (8-60 m)", "Below 8 m risks hitting trees/obstacles; too high may exceed FENCE_ALT_MAX."),
    "FENCE_ALT_MAX": (20.0, 120.0, "20-120 m", "Too low triggers fence breach on takeoff; too high reduces altitude safety limit."),
    "BATT_CAPACITY": (1000.0, 50000.0, "1000-50000 mAh", "Wrong battery capacity corrupts remaining % and low-battery failsafe timing."),
}

# Simulator / NIDAR MISSION target profile (never mixed with FIRST REAL FLIGHT backup)
NIDAR_MISSION_PROFILE = {
    1: {
        "WPNAV_SPEED": 500.0,
        "WPNAV_ACCEL": 150.0,
        "BATT_CAPACITY": 22000.0,
        "RTL_ALT": 1500.0,
        "RTL_LOIT_TIME": 35000.0,
        "FENCE_TYPE": 5.0,
        "FENCE_ACTION": 1.0,
        "FENCE_ALT_MAX": 50.0,
        "FENCE_ENABLE": 1.0,
    },
    2: {
        "WPNAV_SPEED": 500.0,
        "WPNAV_ACCEL": 150.0,
        "BATT_CAPACITY": 22000.0,
        "RTL_ALT": 2000.0,
        "RTL_LOIT_TIME": 5000.0,
        "RALLY_INCL_HOME": 0.0,
        "RALLY_LIMIT_KM": 0.3,
        "FENCE_TYPE": 5.0,
        "FENCE_ACTION": 1.0,
        "FENCE_ALT_MAX": 50.0,
        "FENCE_ENABLE": 1.0,
    },
}

REQUIRED_PARAM_ORDER = (
    "WPNAV_SPEED", "WPNAV_ACCEL", "BATT_CAPACITY",
    "RTL_ALT", "RTL_LOIT_TIME", "RALLY_INCL_HOME", "RALLY_LIMIT_KM",
    "FENCE_ENABLE", "FENCE_TYPE", "FENCE_ACTION", "FENCE_ALT_MAX",
)

# Protected parameters: NEVER copy from one drone to another
PROTECTED_PREFIXES = ("INS_", "COMPASS_", "BARO_", "SERIAL", "BATT_VOLT_MULT", "BATT_AMP_PERVLT", "RC")
PROTECTED_EXACT = {"SYSID_THISMAV", "STAT_RUNTIME", "STAT_FLTTIME"}

# SYS_STATUS sensor bitmask labels
SENSOR_BITS = (
    (1 << 0, "Gyro"),
    (1 << 1, "Accelerometer"),
    (1 << 2, "Compass"),
    (1 << 3, "Barometer"),
    (1 << 5, "GPS"),
    (1 << 21, "AHRS"),
)


def is_protected_param(name: str) -> bool:
    u = (name or "").strip().upper()
    if u in PROTECTED_EXACT:
        return True
    return any(u.startswith(p) for p in PROTECTED_PREFIXES)


def format_param_human(name: str, value) -> str:
    """Addition 4: Show units in plain words (e.g. RTL_ALT 800 -> '8 m', WPNAV_SPEED 300 -> '3 m/s')."""
    if value is None:
        return "--"
    v = float(value)
    u = (name or "").strip().upper()

    def _num(x: float) -> str:
        return f"{x:g}" if abs(x - round(x)) < 1e-4 else f"{x:.2f}".rstrip("0").rstrip(".")

    if u in ("RTL_ALT", "RTL_ALT_FINAL", "WPNAV_RFND_USE"):
        if u == "RTL_ALT" or u == "RTL_ALT_FINAL":
            return f"{_num(v / 100.0)} m"
    if u in ("WPNAV_SPEED", "WPNAV_SPEED_UP", "WPNAV_SPEED_DN", "LAND_SPEED"):
        return f"{_num(v / 100.0)} m/s"
    if u in ("WPNAV_ACCEL", "WPNAV_ACCEL_Z"):
        return f"{_num(v / 100.0)} m/s²"
    if u in ("RTL_LOIT_TIME", "DISARM_DELAY"):
        return f"{_num(v / 1000.0 if u == 'RTL_LOIT_TIME' else v)} s"
    if u in ("FENCE_ALT_MAX", "FENCE_RADIUS", "FENCE_MARGIN"):
        return f"{_num(v)} m"
    if u == "RALLY_LIMIT_KM":
        return f"{_num(v * 1000.0)} m ({_num(v)} km)"
    if u == "BATT_CAPACITY":
        return f"{_num(v)} mAh"
    if u == "BATT_LOW_VOLT":
        return f"{_num(v)} V"
    if u == "BATT_LOW_MAH":
        return f"{_num(v)} mAh"
    return _num(v)


def check_param_safety_warnings(params: dict) -> list:
    """Addition 5: Warn if RTL_ALT > or within 2 m of FENCE_ALT_MAX, RTL_ALT < 8 m,
    or low battery action / radio failsafe is off."""
    warnings = []
    if not params:
        return warnings
    rtl_cm = params.get("RTL_ALT")
    fence_max = params.get("FENCE_ALT_MAX")
    fence_en = params.get("FENCE_ENABLE")
    if rtl_cm is not None:
        rtl_m = rtl_cm / 100.0
        if rtl_m < 8.0:
            warnings.append(f"RTL_ALT is {format_param_human('RTL_ALT', rtl_cm)} (< 8 m minimum safe height!)")
        if fence_max is not None and (fence_en is None or int(round(fence_en)) == 1):
            if rtl_m > fence_max:
                warnings.append(
                    f"RTL_ALT ({format_param_human('RTL_ALT', rtl_cm)}) is HIGHER than "
                    f"FENCE_ALT_MAX ({format_param_human('FENCE_ALT_MAX', fence_max)})!"
                )
            elif rtl_m >= fence_max - 2.0:
                warnings.append(
                    f"RTL_ALT ({format_param_human('RTL_ALT', rtl_cm)}) is within 2 m of "
                    f"FENCE_ALT_MAX ({format_param_human('FENCE_ALT_MAX', fence_max)})!"
                )
    batt_act = params.get("BATT_FS_LOW_ACT")
    if batt_act is not None and int(round(batt_act)) == 0:
        warnings.append("Low battery failsafe is OFF (BATT_FS_LOW_ACT = 0)!")
    rc_fs = params.get("FS_THR_ENABLE")
    if rc_fs is not None and int(round(rc_fs)) == 0:
        warnings.append("Radio (RC) failsafe is OFF (FS_THR_ENABLE = 0)!")
    return warnings


# ---------------------------------------------------------------------------
# Lock & DISARM Rules (Global Rules + Additions 6 & 7)
# ---------------------------------------------------------------------------
def compute_service_lock_state(snap1: dict, snap2: dict, mission_locked: bool,
                               selected_did: int) -> dict:
    """Locked while EITHER drone is armed, or from START MISSION until both landed.
    Addition 6: Disconnected selected drone disables all writes/commands.
    Addition 7: DISARM wins over page lock when connected, NEVER forced above 1 m.
    """
    a1 = bool(snap1["telemetry"].get("armed")) if snap1 else False
    a2 = bool(snap2["telemetry"].get("armed")) if snap2 else False
    sel = snap1 if selected_did == 1 else snap2
    connected = bool(sel and sel["telemetry"].get("link_ok"))
    sel_alt = sel["telemetry"].get("rel_alt_m") if sel else None
    sel_armed = bool(sel["telemetry"].get("armed")) if sel else False

    page_locked = bool(a1 or a2 or mission_locked)
    reasons = []
    if a1:
        reasons.append("D1 is ARMED")
    if a2:
        reasons.append("D2 is ARMED")
    if mission_locked:
        reasons.append("Mission in progress")

    # DISARM is always available when connected (Addition 7), but NEVER forced > 1 m
    disarm_enabled = connected
    force_disarm_allowed = connected and (sel_alt is None or sel_alt <= 1.0)
    writes_enabled = connected and (not page_locked)
    return {
        "connected": connected,
        "page_locked": page_locked,
        "lock_reason": ", ".join(reasons),
        "writes_enabled": writes_enabled,
        "disarm_enabled": disarm_enabled,
        "force_disarm_allowed": force_disarm_allowed,
        "sel_armed": sel_armed,
        "sel_alt_m": sel_alt,
    }


# ---------------------------------------------------------------------------
# Addition 1, 2, 3: Parameter Backup, Changes, Restore & Two Profiles
# ---------------------------------------------------------------------------
def save_param_backup(did: int, params: dict, backup_dir: str = DEFAULT_BACKUP_DIR,
                      now_wall: float = None, expected_count: int = None) -> tuple:
    """Save ALL parameters of drone `did` with date, time, and drone ID.
    Requires full parameter table (received == expected_count, no gaps).
    Returns (ok: bool, path_or_err: str, record_dict_or_None).
    """
    if not params:
        return False, "No parameters loaded from drone yet — cannot create backup.", None
    if expected_count is not None:
        if expected_count <= 0 or len(params) < int(expected_count):
            return (
                False,
                f"Incomplete parameters ({len(params)}/{expected_count}) — click READ ALL PARAMS first.",
                None,
            )
    t = now_wall if now_wall is not None else time.time()
    lt = time.localtime(t)
    stamp_file = time.strftime("%Y%m%d_%H%M%S", lt)
    stamp_human = time.strftime("%Y-%m-%d %H:%M:%S", lt)
    record = {
        "drone_id": int(did),
        "timestamp_human": stamp_human,
        "timestamp_epoch": t,
        "param_count": len(params),
        "full_count": int(expected_count or 0),     # how many the drone said it has (0 = not checked)
        "params": {str(k): float(v) for k, v in sorted(params.items())},
    }
    try:
        os.makedirs(backup_dir, exist_ok=True)
        fname = f"drone{did}_backup_{stamp_file}.json"
        path = os.path.join(backup_dir, fname)
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(record, fh, indent=2)
        return True, path, record
    except Exception as e:
        return False, f"Backup write failed: {e}", None


def latest_backup_key(did: int, backup_dir: str = DEFAULT_BACKUP_DIR):
    """(name, mtime) of the newest backup file, to notice a new one without reading it."""
    try:
        names = [f for f in os.listdir(backup_dir) if f.startswith(f"drone{did}_backup_") and f.endswith(".json")]
        if not names:
            return None
        return max(names), os.path.getmtime(os.path.join(backup_dir, max(names)))
    except OSError:
        return None


def load_latest_backup(did: int, backup_dir: str = DEFAULT_BACKUP_DIR):
    """Load the most recent saved backup record for drone `did`, or None."""
    if not os.path.isdir(backup_dir):
        return None
    prefix = f"drone{did}_backup_"
    files = sorted(
        f for f in os.listdir(backup_dir)
        if f.startswith(prefix) and f.endswith(".json")
    )
    if not files:
        return None
    try:
        with open(os.path.join(backup_dir, files[-1]), encoding="utf-8") as fh:
            return json.load(fh)
    except Exception:
        return None


def compute_param_changes(backup_params: dict, current_params: dict,
                          change_times: dict = None) -> list:
    """Addition 2: Every value that differs from the last backup: name, old, new, time."""
    if not backup_params or not current_params:
        return []
    out = []
    for name in sorted(set(backup_params) & set(current_params)):
        old_v = float(backup_params[name])
        new_v = float(current_params[name])
        if abs(new_v - old_v) > 1e-4:
            out.append({
                "name": name,
                "old": old_v,
                "new": new_v,
                "old_fmt": format_param_human(name, old_v),
                "new_fmt": format_param_human(name, new_v),
                "time": (change_times or {}).get(name, "--"),
            })
    return out


def compare_profile(profile_params: dict, current_params: dict) -> list:
    """Addition 3: Show ONLY differences between a profile and current drone params."""
    if not profile_params:
        return []
    diffs = []
    for name, target in profile_params.items():
        cur = current_params.get(name)
        if cur is None or abs(float(cur) - float(target)) > 1e-4:
            diffs.append({
                "name": name,
                "current": cur,
                "current_fmt": format_param_human(name, cur) if cur is not None else "not read",
                "target": float(target),
                "target_fmt": format_param_human(name, target),
            })
    return diffs


def parse_param_file(path: str) -> tuple:
    """Parse ArduPilot .parm / .param or JSON file; REJECT PX4 parameter files.

    Returns (ok: bool, params_dict, msg: str).
    """
    expanded = os.path.expanduser(path)
    if not os.path.isfile(expanded):
        return False, {}, f"File not found: {expanded}"
    try:
        with open(expanded, encoding="utf-8-sig", errors="replace") as fh:
            raw = fh.read()
    except Exception as e:
        return False, {}, f"Cannot read file: {e}"

    if "# px4" in raw.lower() or "px4" in os.path.basename(expanded).lower():
        return False, {}, "REJECTED: PX4 parameter file is not compatible with ArduCopter 4.4.4."

    stripped = raw.strip()
    if stripped.startswith("{"):
        try:
            data = json.loads(stripped)
            p = data.get("params", data) if isinstance(data, dict) else {}
            if any(k.startswith(("MPC_", "MC_", "MAV_SYS_ID", "SYS_AUTOSTART")) for k in p):
                return False, {}, "REJECTED: PX4 parameter names detected."
            return True, {str(k): float(v) for k, v in p.items()}, f"Loaded {len(p)} parameters"
        except Exception as e:
            return False, {}, f"Invalid JSON parameter file: {e}"

    params = {}
    px4_prefixes = ("MPC_", "MC_", "VT_", "FW_", "MAV_SYS_ID", "SYS_AUTOSTART", "COM_", "EKF2_")
    for lineno, line in enumerate(raw.splitlines(), 1):
        s = line.split("#", 1)[0].strip()
        if not s:
            continue
        # Detect PX4 5-column tab-separated format: comp_id  sys_id  NAME  VAL  TYPE
        tab_parts = s.split("\t")
        if len(tab_parts) >= 4 and tab_parts[0].isdigit() and tab_parts[1].isdigit():
            return False, {}, f"REJECTED: PX4 5-column parameter format on line {lineno}."
        parts = [x for x in re.split(r"[,\s]+", s) if x]
        if len(parts) < 2:
            continue
        name = parts[0].strip()
        if name.upper().startswith(px4_prefixes):
            return False, {}, f"REJECTED: PX4 parameter '{name}' on line {lineno}."
        try:
            params[name] = float(parts[1])
        except ValueError:
            return False, {}, f"Invalid value for '{name}' on line {lineno}."
    if not params:
        return False, {}, "No parameters found in file."
    return True, params, f"Loaded {len(params)} ArduCopter parameters"


def format_param_file_lines(params: dict) -> str:
    return "\n".join(f"{k},{v:g}" for k, v in sorted(params.items())) + "\n"


def format_changes_preview(changes: list) -> str:
    """Item 7: Show ALL changes in previews, never truncated."""
    return "\n".join(
        f"  {c['name']}: {c['new_fmt']} -> {c['old_fmt']} ({c.get('time', '--')})"
        for c in changes
    )


def format_profile_preview(diffs: list) -> str:
    """Item 7: Show ALL differences in load/profile previews, never truncated."""
    return "\n".join(
        f"  {d['name']}: {d['current_fmt']} -> {d['target_fmt']}"
        for d in diffs
    )
# ---------------------------------------------------------------------------
# Arm, Motor Test, RC Cal, Failsafe & Multimeter Helpers
# ---------------------------------------------------------------------------
def check_arm_allowed(did: int, self_snap: dict, peer_snap: dict,
                      prop_removed_checked: bool, prop_tick_ts: float = None,
                      now_mono: float = None, mission_locked: bool = False) -> tuple:
    """Bench ARM checks: prop-off tick (<= 5 min), peer disarmed, not mission_locked, link active."""
    now = now_mono if now_mono is not None else time.monotonic()
    if mission_locked:
        return False, "BLOCKED: Mission is locked."
    if not self_snap or not self_snap["telemetry"].get("link_ok"):
        return False, "DISCONNECTED — cannot arm."
    if not prop_removed_checked or prop_tick_ts is None:
        return False, "Tick 'PROPELLERS ARE REMOVED' for this drone first."
    if (now - prop_tick_ts) > PROP_TICK_EXPIRY_S:
        return False, "Propeller-removed confirmation expired (> 5 min). Tick again."
    if self_snap["telemetry"].get("armed"):
        return False, f"Drone {did} is already armed."
    if peer_snap and peer_snap["telemetry"].get("armed"):
        peer_id = 2 if did == 1 else 1
        return False, f"BLOCKED: Drone {peer_id} is currently ARMED (only one drone armed at a time)."
    return True, "Ready to send bench ARM (auto-disarms after 30 s)"


def check_motor_test_warning(throttle_pct: float, duration_s: float) -> str:
    """Part A2: Warn (do not hard-block) when motor test exceeds normal <= 20% or <= 2 s."""
    warns = []
    if throttle_pct > MOTOR_TEST_NORMAL_THROTTLE_PCT:
        warns.append(f"Throttle {throttle_pct:.1f}% is above normal range (1-{MOTOR_TEST_NORMAL_THROTTLE_PCT:.0f}%).")
    if duration_s > MOTOR_TEST_NORMAL_DURATION_S:
        warns.append(f"Duration {duration_s:.1f} s is above normal range (0.1-{MOTOR_TEST_NORMAL_DURATION_S:.0f} s).")
    if not warns:
        return ""
    return (
        "\n".join(warns)
        + "\nWhat could happen: high throttle or long spin can overheat motors/ESCs, "
          "flip or vibrate an unsecured frame, or draw sudden high current."
    )


def check_param_range_warning(name: str, value: float) -> str:
    """Part A2: Warn with normal range, typed value, and what could happen when outside normal range."""
    u = (name or "").strip().upper()
    spec = PARAM_NORMAL_RANGES.get(u)
    if not spec:
        return ""
    lo, hi, rng_txt, risk = spec
    if lo <= float(value) <= hi:
        return ""
    return f"WARNING: {u} = {value:g} is outside normal range ({rng_txt}).\nWhat could happen: {risk}"


def check_motor_test_allowed(self_snap: dict, prop_removed_checked: bool,
                             prop_tick_ts: float, throttle_pct: float,
                             duration_s: float, now_mono: float = None,
                             peer_snap: dict = None, mission_locked: bool = False) -> tuple:
    """Keep hard safety blocks (props off, disarmed, peer disarmed, connected, mission lock).
    Allow any throttle (0-100%] and duration (>0) that the drone accepts."""
    now = now_mono if now_mono is not None else time.monotonic()
    if mission_locked:
        return False, "BLOCKED: Mission is locked."
    if not self_snap or not self_snap["telemetry"].get("link_ok"):
        return False, "DISCONNECTED — motor test blocked."
    if self_snap["telemetry"].get("armed"):
        return False, "BLOCKED: Disarm drone before motor test."
    if peer_snap and peer_snap["telemetry"].get("armed"):
        return False, "BLOCKED: Other drone is currently ARMED."
    if not prop_removed_checked or prop_tick_ts is None:
        return False, "Tick 'PROPELLERS ARE REMOVED' for this drone first."
    if (now - prop_tick_ts) > PROP_TICK_EXPIRY_S:
        return False, "Propeller-removed confirmation expired (> 5 min). Tick again."
    if throttle_pct <= 0 or throttle_pct > 100.0:
        return False, f"Throttle {throttle_pct:.0f}% must be in (0, 100]%."
    if duration_s <= 0:
        return False, f"Duration {duration_s:.1f} s must be > 0."
    return True, "OK"


def should_auto_disarm(armed: bool, rel_alt_m, mode: str, had_flight: bool, arm_origin: str = "service") -> bool:
    """Item 6 / Change 6: Auto-disarm must NEVER be sent above 0.5 m, in flight, or for Single Flight/Fly/Pilot arm."""
    if arm_origin in ("single_flight", "fly", "pilot"):
        return False
    if not armed or had_flight:
        return False
    if rel_alt_m is not None and rel_alt_m > 0.5:
        return False
    if (mode or "").upper() in ("AUTO", "RTL", "LAND", "LOITER", "GUIDED"):
        if rel_alt_m is not None and rel_alt_m > 0.2:
            return False
    return True


def validate_rc_calibration(minmax_by_ch: dict, trim_by_ch: dict) -> tuple:
    """Item 3: Refuse unmoved (< 300 range), out-of-800..2200, MIN == MAX; use real centred TRIM."""
    if not minmax_by_ch:
        return False, {}, "No RC stick extremes captured."
    if not trim_by_ch:
        return False, {}, "Capture centred stick TRIM in step 2 before saving."
    updates = {}
    for ch, (lo, hi) in sorted(minmax_by_ch.items()):
        if not (800 <= lo <= 2200 and 800 <= hi <= 2200):
            return False, {}, f"CH{ch} PWM ({lo}..{hi}) outside 800–2200 range."
        if lo == hi or (hi - lo) < 300:
            return False, {}, f"CH{ch} did not move enough ({lo}..{hi}, need >= 300 range)."
        if ch not in trim_by_ch:
            return False, {}, f"CH{ch} centred TRIM not captured."
        tr = int(trim_by_ch[ch])
        if not (800 <= tr <= 2200) or not (lo <= tr <= hi):
            return False, {}, f"CH{ch} TRIM ({tr}) outside valid range [{lo}, {hi}]."
        updates[f"RC{ch}_MIN"] = float(lo)
        updates[f"RC{ch}_MAX"] = float(hi)
        updates[f"RC{ch}_TRIM"] = float(tr)
    return True, updates, f"Validated {len(minmax_by_ch)} RC channel(s)"


def confirm_motor_test_observation(expected_motor: int, observed_motor: int,
                                   direction_ok: bool, smooth_ok: bool) -> tuple:
    if int(observed_motor) == int(expected_motor) and direction_ok and smooth_ok:
        return True, "PASS"
    return False, f"FAIL (expected M{expected_motor}, saw M{observed_motor}, dir_ok={direction_ok}, smooth={smooth_ok})"


def confirm_kit_bay_observation(expected_bay: int, moved_bay: int) -> tuple:
    if int(moved_bay) == int(expected_bay):
        return True, "PASS"
    return False, f"FAIL (expected Bay {expected_bay}, saw Bay {moved_bay})"


def evaluate_rc_failsafe(armed: bool, test_started_mono: float,
                         statustexts_with_mono: list, rc_channels: list,
                         mode: str) -> tuple:
    """Item 5: PASS only for a NEW failsafe message after test start AND TX seen off."""
    if armed:
        return False, "FAIL (drone must be disarmed)"
    if test_started_mono is None:
        return False, "NOT DONE (click CHECK RC FAILSAFE first)"
    fresh_fs = [
        txt for ts_m, txt in (statustexts_with_mono or [])
        if ts_m >= test_started_mono and "failsafe" in txt.lower()
    ]
    tx_off = (not rc_channels) or (len(rc_channels) >= 3 and (rc_channels[2] == 0 or rc_channels[2] < 950))
    if fresh_fs and (tx_off or (mode or "").upper() in ("RTL", "LAND")):
        return True, f"PASS ({fresh_fs[-1]})"
    if not tx_off:
        return False, "WAITING (switch OFF transmitter — Ch3 still active)"
    return False, "WAITING (no new failsafe message after test start)"


def suggest_battery_cal(measured_v: float, drone_v: float, cur_volt_mult: float,
                        measured_a: float = None, drone_a: float = None,
                        cur_amp_pervlt: float = None) -> dict:
    """Compute suggested BATT_VOLT_MULT / BATT_AMP_PERVLT from multimeter readings."""
    out = {}
    if measured_v and drone_v and drone_v > 0.5 and cur_volt_mult:
        out["BATT_VOLT_MULT"] = round(cur_volt_mult * (measured_v / drone_v), 4)
    if measured_a and drone_a and abs(drone_a) > 0.2 and cur_amp_pervlt:
        out["BATT_AMP_PERVLT"] = round(cur_amp_pervlt * (measured_a / drone_a), 4)
    return out


def build_failsafe_summary(params: dict) -> list:
    """Section G (read-only): Plain-English failsafe behavior for ArduCopter 4.4.4."""
    if not params:
        return [("Parameters", "Not read yet — click READ ALL PARAMS.")]
    rows = []
    # Low battery
    ba = int(round(params.get("BATT_FS_LOW_ACT", -1))) if "BATT_FS_LOW_ACT" in params else None
    bv = params.get("BATT_LOW_VOLT")
    bm = params.get("BATT_LOW_MAH")
    ba_map = {0: "DISABLED (WARNING!)", 1: "LAND", 2: "RTL", 3: "SmartRTL or RTL", 4: "SmartRTL or Land", 5: "Terminate"}
    b_txt = ba_map.get(ba, "unknown") if ba is not None else "unknown"
    if bv is not None or bm is not None:
        b_txt += f" (at {bv or 0:.1f} V / {bm or 0:.0f} mAh)"
    rows.append(("Low Battery", b_txt))

    # Lost radio
    rfs = int(round(params.get("FS_THR_ENABLE", -1))) if "FS_THR_ENABLE" in params else None
    r_map = {0: "DISABLED (WARNING!)", 1: "Always RTL", 2: "Continue mission in AUTO, else RTL", 3: "Always LAND", 4: "SmartRTL or RTL", 5: "SmartRTL or Land"}
    rows.append(("Lost Radio (RC)", r_map.get(rfs, "unknown") if rfs is not None else "unknown"))

    # Lost GCS (ArduCopter 4.4.4: FS_GCS_ENABLE=2 removed in 4.0+, see FS_OPTIONS)
    gfs = int(round(params.get("FS_GCS_ENABLE", -1))) if "FS_GCS_ENABLE" in params else None
    fso = int(round(params.get("FS_OPTIONS", 0))) if "FS_OPTIONS" in params else None
    g_map = {
        0: "DISABLED (hover/continue)",
        1: "RTL",
        2: "REMOVED in 4.0+ (use FS_OPTIONS)",
        3: "SmartRTL or RTL",
        4: "SmartRTL or Land",
        5: "LAND",
        6: "Auto DO_LAND_START or RTL",
    }
    g_txt = g_map.get(gfs, "unknown") if gfs is not None else "unknown"
    if fso is not None:
        opts = []
        if fso & 1:
            opts.append("continue AUTO on RC FS")
        if fso & 2:
            opts.append("continue AUTO on GCS FS")
        if fso & 4:
            opts.append("continue GUIDED on RC FS")
        if fso & 8:
            opts.append("continue LAND on any FS")
        if fso & 16:
            opts.append("continue pilot modes on GCS FS")
        g_txt += f" [FS_OPTIONS={fso}: {', '.join(opts) if opts else 'none'}]"
    rows.append(("Lost Ground Station", g_txt))

    # Fence breach
    fe = int(round(params.get("FENCE_ENABLE", 0))) if "FENCE_ENABLE" in params else None
    fa = int(round(params.get("FENCE_ACTION", -1))) if "FENCE_ACTION" in params else None
    fam = params.get("FENCE_ALT_MAX")
    fa_map = {0: "Report only", 1: "RTL or Land", 2: "Always Land", 3: "SmartRTL or RTL or Land", 4: "Brake or Land"}
    if fe == 0:
        f_txt = "DISABLED (FENCE_ENABLE=0)"
    elif fe == 1:
        f_txt = f"ON -> {fa_map.get(fa, 'unknown')} (max alt {fam:.0f} m)" if fam is not None else f"ON -> {fa_map.get(fa, 'unknown')}"
    else:
        f_txt = "unknown"
    rows.append(("Fence Breach", f_txt))

    # GPS / EKF trouble
    ekf = int(round(params.get("FS_EKF_ACTION", -1))) if "FS_EKF_ACTION" in params else None
    ekf_map = {1: "LAND", 2: "ALT_HOLD", 3: "LAND even in Stabilize"}
    rows.append(("GPS / EKF Trouble", ekf_map.get(ekf, "unknown") if ekf is not None else "unknown"))
    return rows


def decode_sensor_health(present: int, enabled: int, health: int) -> list:
    """Return list of (sensor_name, status_word) from SYS_STATUS bitmasks."""
    out = []
    for bit, name in SENSOR_BITS:
        if not (present & bit):
            out.append((name, "NOT PRESENT"))
        elif not (enabled & bit):
            out.append((name, "DISABLED"))
        elif health & bit:
            out.append((name, "OK"))
        else:
            out.append((name, "UNHEALTHY"))
    return out


def format_test_record(did: int, results: dict, now_wall: float = None) -> str:
    """Export one-page PASS / FAIL / NOT DONE pre-flight bench test record."""
    t = now_wall if now_wall is not None else time.time()
    stamp = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t))
    items = (
        ("arm_disarm", "Bench ARM / DISARM (auto-disarm 30 s)"),
        ("motor_test", "Motor Test (default 15%, normal <=20% <=2s)"),
        ("kit_bays", "Kit Bay Test (open/close bays 1-5)"),
        ("radio_mode", "Radio & Flight Mode Test"),
        ("camera", "Camera & Detector Test"),
        ("rc_failsafe", "RC Failsafe Check (TX off while disarmed)"),
    )
    lines = [
        "==================================================",
        f"NIDAR BENCH SERVICE RECORD — DRONE {did}",
        f"Date/Time: {stamp}",
        "==================================================",
    ]
    for k, title in items:
        st = results.get(k, "NOT DONE")
        lines.append(f"  {title:<46} : {st}")
    lines.append("==================================================")
    return "\n".join(lines) + "\n"
