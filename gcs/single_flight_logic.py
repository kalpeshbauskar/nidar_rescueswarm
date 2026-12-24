"""Pure logic for SINGLE DRONE FLIGHT page (no Qt):
- Real-drone ARM / TAKE OFF lock gate with visible YYYY-MM-DD HH:MM:SS timestamps
- Automatic confirmation resets on reconnect, param change, landing/disarm, 5-min expiry
- PILOT HAS CONTROL vs FAILSAFE classification
- Safe takeoff-failure fallback (DISARM only when confirmed ON_GROUND, else LAND; LAND if DISARM refused)
- Real WAV alarm playback & sound-device check (never silent QApplication.beep)
"""
from dataclasses import dataclass
from datetime import datetime
import math
import os
import shutil
import struct
import subprocess
import time
import wave

from gcs import service_logic as sl

UNLOCK_EXPIRY_S = 300.0          # 5 minutes
LINK_GOOD_MIN_S = 60.0           # 60 s continuous radio link required
LINK_ALARM_AGE_S = 2.0           # > 2.0 s without data triggers alarm
MIN_BATTERY_PCT = 80.0           # strictly > 80%
MIN_SATELLITES = 10
MIN_TAKEOFF_M = 3.0
MAX_TAKEOFF_M = 10.0
DEFAULT_TAKEOFF_M = 5.0

GOOD_GPS_FIXES = ("3D FIX", "DGPS", "RTK FLOAT", "RTK FIXED")
FAILSAFE_KEYWORDS = ("failsafe", "battery failsafe", "radio failsafe", "gcs failsafe", "ekf failsafe")
ALARM_WAV_PATH = "/tmp/nidar_gcs_alarm.wav"


def now_timestamp_str() -> str:
    """Return local date and time as YYYY-MM-DD HH:MM:SS."""
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def is_timestamp_today(ts_str: str, today_str: str = None) -> bool:
    """True iff ts_str is a valid YYYY-MM-DD HH:MM:SS from today."""
    if not ts_str or len(ts_str) < 10:
        return False
    today = today_str or datetime.now().strftime("%Y-%m-%d")
    return ts_str[:10] == today


@dataclass
class DroneConfirmationState:
    sticks_ts: str = None
    loiter_ts: str = None
    unlock_ts: str = None
    unlock_mono: float = None
    conn_epoch: int = 0
    had_flight_seen: bool = False
    was_armed: bool = False

    def reset(self):
        self.sticks_ts = None
        self.loiter_ts = None
        self.unlock_ts = None
        self.unlock_mono = None


def check_and_expire_confirmations(
    state: DroneConfirmationState,
    *,
    conn_epoch: int,
    armed: bool,
    had_flight: bool,
    param_changed: bool = False,
    now_mono: float = None,
) -> str:
    """Reset confirmations on reconnect, param change, landing/disarm, or 5-min expiry.
    Returns reason string if reset occurred, else ''."""
    now_m = time.monotonic() if now_mono is None else now_mono
    reason = ""
    if conn_epoch != state.conn_epoch:
        state.conn_epoch = conn_epoch
        if state.sticks_ts or state.loiter_ts or state.unlock_ts:
            reason = "reconnected"
        state.reset()
        state.had_flight_seen = False
        state.was_armed = bool(armed)
        return reason

    if param_changed:
        if state.sticks_ts or state.loiter_ts or state.unlock_ts:
            reason = "parameter changed"
        state.reset()
        return reason

    # Landing / disarm after flight ends unlock & confirmations
    if (state.was_armed and not armed and (had_flight or state.had_flight_seen)):
        state.had_flight_seen = False
        state.was_armed = False
        if state.unlock_ts is not None:
            state.unlock_ts = None
            state.unlock_mono = None
            return "landed/disarmed"

    state.was_armed = bool(armed)
    if had_flight:
        state.had_flight_seen = True

    if state.unlock_mono is not None and (now_m - state.unlock_mono) > UNLOCK_EXPIRY_S:
        state.unlock_ts = None
        state.unlock_mono = None
        return "5-minute unlock expired"

    return ""


def evaluate_single_flight_lock(
    did: int,
    *,
    is_simulator: bool,
    link_ok: bool,
    identity_error: str,
    medium: str,
    hm30_confirmed: bool,
    usb_looks_like_fc: bool,
    continuous_link_s: float,
    rc_channels: list,
    rc_failsafe_active: bool,
    conf_state: DroneConfirmationState,
    gps_fix: str,
    satellites: int,
    prearm_messages: list,
    battery_pct: float,
    params: dict,
    backup_ts_str: str,
    backup_full: bool,
    backup_params: dict,
    other_link_ok: bool,
    other_armed: bool,
    today_str: str = None,
    now_mono: float = None,
) -> tuple:
    """Evaluate all Section B lock rules for ARM & TAKE OFF.
    Returns (unlocked: bool, missing: list[str])."""
    missing = []
    now_m = time.monotonic() if now_mono is None else now_mono

    if identity_error:
        missing.append(f"Identity error: {identity_error}")
    if not link_ok:
        missing.append(f"Drone {did} link not active")

    if other_link_ok and other_armed:
        other_id = 2 if did == 1 else 1
        missing.append(f"Drone {other_id} must be disconnected or disarmed")

    if is_simulator:
        if battery_pct is not None and battery_pct <= MIN_BATTERY_PCT:
            missing.append(f"Battery {battery_pct:.0f}% (must be > {MIN_BATTERY_PCT:.0f}%)")
        if prearm_messages:
            missing.append(f"Pre-arm message: {prearm_messages[-1]}")
        return (len(missing) == 0), missing

    # --- REAL DRONE STRICT GATES (Section B) ---
    if usb_looks_like_fc or medium == "USB" or not hm30_confirmed or medium != "radio":
        missing.append("Connected by HM30 radio (not flight-controller/bench USB)")
    if continuous_link_s < LINK_GOOD_MIN_S:
        missing.append(f"Radio link stable for {continuous_link_s:.0f}s / {LINK_GOOD_MIN_S:.0f}s")

    # Radio controller
    rc_valid = (
        isinstance(rc_channels, (list, tuple))
        and len(rc_channels) >= 4
        and all(800 <= int(ch or 0) <= 2200 for ch in rc_channels[:4])
    )
    if not rc_valid:
        missing.append("Live RC channels (ch1-ch4 in 800-2200) not seen")
    if rc_failsafe_active:
        missing.append("Radio failsafe is active")
    if not is_timestamp_today(conf_state.sticks_ts, today_str):
        missing.append("Confirm pilot moved each stick today")
    if not is_timestamp_today(conf_state.loiter_ts, today_str):
        missing.append("Confirm pilot tested Loiter switch today")

    # GPS / prearm / battery / failsafes
    if (gps_fix or "").upper() not in GOOD_GPS_FIXES:
        missing.append(f"GPS fix is {gps_fix or 'NONE'} (need 3D FIX or better)")
    if satellites is None or int(satellites) < MIN_SATELLITES:
        missing.append(f"Satellites {satellites if satellites is not None else 0} < {MIN_SATELLITES}")
    if prearm_messages:
        missing.append(f"Pre-arm active: {prearm_messages[-1]}")
    if battery_pct is None or float(battery_pct) <= MIN_BATTERY_PCT:
        pct_s = f"{battery_pct:.0f}%" if battery_pct is not None else "--"
        missing.append(f"Battery {pct_s} (must be > {MIN_BATTERY_PCT:.0f}%)")

    if not params or params.get("FENCE_ENABLE") != 1.0:
        missing.append("Fence is not enabled (FENCE_ENABLE != 1)")
    if not params or (params.get("FS_THR_ENABLE") or 0) <= 0:
        missing.append("Radio failsafe is OFF (FS_THR_ENABLE <= 0)")
    if not params or (params.get("BATT_FS_LOW_ACT") or 0) <= 0:
        missing.append("Low battery failsafe is OFF (BATT_FS_LOW_ACT <= 0)")

    # Backup today & no unexplained changes
    if not backup_full or not is_timestamp_today(backup_ts_str, today_str):
        missing.append("Full parameter backup made today required")
    elif backup_params:
        changes = sl.compute_param_changes(backup_params, params or {})
        if changes:
            names = ", ".join(c["name"] for c in changes[:4])
            missing.append(f"Unexplained parameter change(s): {names}")

    # Typed drone name unlock (valid 5 min)
    if (
        not is_timestamp_today(conf_state.unlock_ts, today_str)
        or conf_state.unlock_mono is None
        or (now_m - conf_state.unlock_mono) > UNLOCK_EXPIRY_S
    ):
        missing.append(f"Type 'DRONE {did}' to unlock (5-min window)")

    return (len(missing) == 0), missing


def classify_flight_control(
    *,
    armed: bool,
    current_mode: str,
    gcs_expected_mode: str,
    gcs_commanded_flight: bool,
    statustexts_mono: list,
    now_mono: float = None,
) -> str:
    """Return 'GCS', 'PILOT HAS CONTROL', or 'FAILSAFE (<mode>)'."""
    mode_u = (current_mode or "").upper()
    exp_u = (gcs_expected_mode or "").upper()
    now_m = time.monotonic() if now_mono is None else now_mono

    if not armed:
        return "GCS"

    # Check if a failsafe message appeared in the last 10 s
    has_recent_fs = False
    for ts, txt in (statustexts_mono or ()):
        if (now_m - float(ts)) <= 10.0:
            tl = (txt or "").lower()
            if any(k in tl for k in FAILSAFE_KEYWORDS):
                has_recent_fs = True
                break

    if has_recent_fs and mode_u in ("RTL", "SMART_RTL", "LAND", "ALT_HOLD"):
        return f"FAILSAFE ({mode_u})"

    if gcs_commanded_flight and exp_u and mode_u and mode_u != exp_u:
        return "PILOT HAS CONTROL"

    return "GCS"


def decide_takeoff_failure_action(landed_state, rel_alt_m, had_flight: bool) -> str:
    """Change 5: Never trust rel_alt alone; use landed_state (1=ON_GROUND) too.
    Returns 'DISARM' only when clearly on the ground, otherwise 'LAND'."""
    # MAV_LANDED_STATE_ON_GROUND = 1, IN_AIR = 2, TAKEOFF = 3, LANDING = 4
    if landed_state in (2, 3, 4):
        return "LAND"
    if landed_state == 1:
        if rel_alt_m is None or float(rel_alt_m) <= 0.5:
            return "DISARM"
        return "LAND"
    # landed_state is None (e.g. simulator without EXTENDED_SYS_STATE)
    if had_flight:
        return "LAND"
    if rel_alt_m is not None and float(rel_alt_m) > 0.3:
        return "LAND"
    return "DISARM"


def ensure_alarm_wav(path: str = ALARM_WAV_PATH) -> str:
    """Create a clear two-tone WAV alarm file if not already present."""
    if os.path.exists(path) and os.path.getsize(path) > 100:
        return path
    sr = 22050
    dur_s = 0.45
    n = int(sr * dur_s)
    frames = bytearray()
    for i in range(n):
        t = i / sr
        freq = 880.0 if t < 0.22 else 660.0
        val = int(16000 * math.sin(2.0 * math.pi * freq * t))
        frames.extend(struct.pack("<h", val))
    with wave.open(path, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(bytes(frames))
    return path


def _find_audio_cmd(wav_path: str) -> list:
    for tool, args in (
        ("paplay", [wav_path]),
        ("pw-play", [wav_path]),
        ("aplay", ["-q", wav_path]),
        ("ffplay", ["-nodisp", "-autoexit", "-loglevel", "quiet", wav_path]),
    ):
        exe = shutil.which(tool)
        if exe:
            return [exe] + args
    return []


def test_sound_device(cmd_runner=None, wav_path: str = ALARM_WAV_PATH) -> tuple:
    """Play a test alarm tone and return (ok: bool, message: str)."""
    path = ensure_alarm_wav(wav_path)
    cmd = _find_audio_cmd(path)
    if not cmd:
        return False, "No working sound player (paplay/pw-play/aplay/ffplay) found"
    runner = cmd_runner or (lambda c: subprocess.run(c, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=3.0))
    try:
        res = runner(cmd)
        if res.returncode == 0:
            return True, f"Sound OK ({os.path.basename(cmd[0])})"
        err = (res.stderr or b"").decode("utf-8", errors="replace").strip()
        return False, f"Sound device failed ({os.path.basename(cmd[0])}): {err or f'exit {res.returncode}'}"
    except Exception as e:
        return False, f"Sound device error: {e}"


def play_alarm_sound_async(wav_path: str = ALARM_WAV_PATH) -> tuple:
    """Trigger alarm sound in background (non-blocking). Returns (started: bool, msg: str)."""
    path = ensure_alarm_wav(wav_path)
    cmd = _find_audio_cmd(path)
    if not cmd:
        return False, "No working sound player found"
    try:
        subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return True, f"Alarm played ({os.path.basename(cmd[0])})"
    except Exception as e:
        return False, f"Alarm failed: {e}"
