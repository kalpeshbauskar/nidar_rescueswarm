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
import re
import shutil
import struct
import subprocess
import threading
import time
import wave

from gcs import service_logic as sl

LINK_GOOD_MIN_S = 60.0           # shorter than this: warning
LINK_ALARM_AGE_S = 2.0           # > 2.0 s without data triggers alarm
MIN_BATTERY_PCT = 80.0           # strictly > 80%
MIN_SATELLITES = 10
MIN_TAKEOFF_M = 0.5
MAX_TAKEOFF_M = 500.0
HIGH_FLIGHT_M = 120.0          # above this: a warning
NORMAL_TAKEOFF_MIN_M = 3.0
NORMAL_TAKEOFF_MAX_M = 10.0
DEFAULT_TAKEOFF_M = 5.0


def check_takeoff_height_warning(alt_m: float) -> str:
    """Part A2: Warn (do not hard-block) if take-off height is outside normal 3-10 m range."""
    if NORMAL_TAKEOFF_MIN_M <= float(alt_m) <= NORMAL_TAKEOFF_MAX_M:
        return ""
    return (
        f"Take-off height {alt_m:.1f} m is outside normal range ({NORMAL_TAKEOFF_MIN_M:.0f}-{NORMAL_TAKEOFF_MAX_M:.0f} m).\n"
        "What could happen: below 3 m risks ground effect/obstacles; above 10 m increases wind drift, "
        "battery drain, and FENCE_ALT_MAX risk."
    )


def high_flight_warning(alt_m: float) -> str:
    return "" if float(alt_m) <= HIGH_FLIGHT_M else (
        f"Height {alt_m:.0f} m is above {HIGH_FLIGHT_M:.0f} m: check that you are allowed to fly so high")


FENCE_HIT_TEXT = "the drone will hit its own fence and trigger its fence action"


def fence_height_warning(alt_m: float, params: dict) -> str:
    """'' or a warning when alt_m is above, at or less than 2 m below FENCE_ALT_MAX."""
    f_max = float((params or {}).get("FENCE_ALT_MAX") or 0.0)
    if f_max <= 0 or float(alt_m) <= f_max - 2.0:
        return ""
    if float(alt_m) >= f_max:
        return f"Height {alt_m:.1f} m, FENCE_ALT_MAX {f_max:.1f} m: {FENCE_HIT_TEXT}"
    return f"Height {alt_m:.1f} m is less than 2 m below FENCE_ALT_MAX ({f_max:.1f} m): a small climb may trigger the fence action"


GOOD_GPS_FIXES = ("3D FIX", "3D DGPS", "DGPS", "RTK FLOAT", "RTK FIXED")
GCS_SYSID = 254                # must equal SYSID_MYGCS on the drone, or its GCS failsafe watches somebody else
MAX_CELL_V = 4.35              # above this the configured cell count must be wrong
FAILSAFE_MODES = ("RTL", "SMART_RTL", "LAND", "ALT_HOLD", "BRAKE", "AUTO RTL")
GCS_MODES = ("GUIDED", "AUTO") # modes only a computer flies; all others can be the pilot's switch

# Parameters ArduCopter 4.4.4 changes by itself (boot counter, flight time, ground pressure, gyro start-up
# calibration, number of stored mission/fence/rally items). They are not "unexplained changes".
_SELF_CHANGING = re.compile(
    r"^(STAT_.*|BARO\d?_GND_(PRESS|TEMP)|INS_GYR\d?OFFS_[XYZ]|INS_GYR\d?_CALTEMP|"
    r"MIS_TOTAL|FENCE_TOTAL|RALLY_TOTAL)$")


def is_self_changing_param(name: str) -> bool:
    return bool(_SELF_CHANGING.match(name or ""))


def is_active_failsafe_text(txt: str) -> bool:
    """True for texts that say a failsafe STARTED ("Radio Failsafe - ..."), not "... Failsafe Cleared"."""
    t = (txt or "").lower()
    if "cleared" in t:
        return False
    return "failsafe" in t or ("fence" in t and "breach" in t)


class ControlTracker:
    """Who controls one drone. Decided ONLY from the modes the drone itself reports.

    owner: NONE  = this GCS has not commanded this flight
           GCS   = the drone is in (or on its way to) the mode this GCS commanded
           OTHER = the drone reported a mode this GCS did not command (pilot or failsafe).
                   It stays OTHER until a person presses a GCS button again.
    """

    def __init__(self):
        self.lock = threading.RLock()
        self.commanded_at = None                 # last time this GCS sent any mode
        self.mode, self.armed, self.last_hb, self.changed_at = "", None, None, None
        self.fs_at, self.fs_latched = None, False
        self.gap_before_change, self.fs_cleared_at = 0.0, None
        self._clear_owner()

    def _clear_owner(self):
        self.owner, self.expected, self.before, self.confirmed = "NONE", "", "", False
        self._prev = None

    def reset(self):
        """New connection or rebooted drone: nothing known, nothing owned."""
        with self.lock:
            self.mode, self.armed, self.last_hb, self.changed_at = "", None, None, None
            self.fs_at, self.fs_latched = None, False
            self.gap_before_change, self.fs_cleared_at = 0.0, None
            self._clear_owner()

    def command(self, mode: str):
        """Call just BEFORE sending a mode command."""
        with self.lock:
            self.commanded_at = time.monotonic()
            self._prev = (self.owner, self.expected, self.before, self.confirmed)
            self.owner, self.expected, self.before, self.confirmed = "GCS", mode, self.mode, False

    def command_failed(self):
        """The drone refused the mode: go back to who had control before."""
        with self.lock:
            if self._prev is not None and self.owner == "GCS" and not self.confirmed:
                self.owner, self.expected, self.before, self.confirmed = self._prev
            self._prev = None

    def heartbeat(self, mode: str, armed: bool, now: float):
        with self.lock:
            was_armed = self.armed
            if mode != self.mode:
                self.gap_before_change = 0.0 if self.last_hb is None else now - self.last_hb
                self.changed_at, self.fs_latched = now, False
            self.mode, self.armed, self.last_hb = mode, bool(armed), now
            self._check_cleared()
            if was_armed and not armed:
                self._clear_owner()       # flight is over
                return
            if self.owner != "GCS":
                return
            if mode == self.expected:
                self.confirmed = True
            elif not self.before and not self.confirmed:
                self.before = mode        # first mode we ever hear
            elif self.confirmed or mode != self.before:
                self.owner = "OTHER"

    def note_failsafe(self, now: float):
        with self.lock:
            self.fs_at = now

    def note_failsafe_cleared(self, now: float):
        with self.lock:
            self.fs_cleared_at = now
            self._check_cleared()

    def _check_cleared(self):
        """After a long link loss we only hear "... Failsafe Cleared", before OR after the first heartbeat:
        the failsafe started, and changed the mode, while we heard nothing."""
        if (self.fs_cleared_at is not None and self.changed_at is not None and self.mode in FAILSAFE_MODES
                and self.gap_before_change >= 4.0 and abs(self.fs_cleared_at - self.changed_at) <= 5.0):
            self.fs_latched = True

    def is_ours(self, mode: str, now: float = None, max_age: float = 2.0) -> bool:
        """True only if the drone freshly REPORTS the mode this GCS commanded."""
        now = time.monotonic() if now is None else now
        with self.lock:
            return (self.owner == "GCS" and self.confirmed and self.expected == mode and self.mode == mode
                    and self.last_hb is not None and now - self.last_hb <= max_age)

    def lost_to_other(self) -> bool:
        with self.lock:
            return self.owner != "GCS"

    def label(self) -> str:
        with self.lock:
            if not self.armed:
                return "GCS"
            if (self.mode in FAILSAFE_MODES and self.fs_at is not None and self.changed_at is not None
                    and self.changed_at - 10.0 <= self.fs_at <= self.changed_at + 5.0):
                self.fs_latched = True
            if self.fs_latched:
                return f"FAILSAFE ({self.mode})"
            if self.owner == "GCS":
                return "GCS"
            if self.owner == "NONE" and self.mode in GCS_MODES:
                return f"UNKNOWN ({self.mode} NOT STARTED BY THIS GCS)"
            if self.mode in ("RTL", "SMART_RTL", "LAND", "BRAKE"):
                return f"PILOT HAS CONTROL (OR FAILSAFE: {self.mode})"
            return "PILOT HAS CONTROL"


class PilotTests:
    """Stick and Loiter switch tests, seen by themselves while the drone is DISARMED.

    Sticks: channels 1-4 each moved at least 300. Loiter: the mode-switch channel moved, the drone then changed
    to LOITER, and this GCS sent no mode. Fed from the hub's reader thread, so that no quick move is missed."""
    MIN_MOVE, SWITCH_MOVE, REPORT_S, GCS_QUIET_S = 300, 100, 3.0, 10.0

    def __init__(self):
        self.lock = threading.RLock()
        self.reset()

    def reset(self):
        with self.lock:
            self.sticks_ts = self.loiter_ts = None
            self._mode, self._loiter_at, self._sw, self._sw_at = "", None, None, None
            self._clear_moves()

    def _clear_moves(self):
        self._lo, self._hi = [None] * 4, [None] * 4

    def moves(self) -> list:
        with self.lock:
            return [0 if lo is None else hi - lo for lo, hi in zip(self._lo, self._hi)]

    def rc(self, channels: list, now: float, disarmed: bool, receiver_ok: bool, switch_ch: int = 5, gcs_mode_at: float = None):
        with self.lock:
            if not receiver_ok or len(channels) < 4 or not all(800 <= c <= 2200 for c in channels[:4]):
                self._clear_moves()              # a lost transmitter also "moves" the channels
                self._sw = self._sw_at = None
                return
            if not disarmed:
                return
            for i in range(4):
                c = channels[i]
                self._lo[i] = c if self._lo[i] is None else min(self._lo[i], c)
                self._hi[i] = c if self._hi[i] is None else max(self._hi[i], c)
            if self.sticks_ts is None and all(m >= self.MIN_MOVE for m in self.moves()):
                self.sticks_ts = now_timestamp_str()
            v = channels[switch_ch - 1] if 5 <= switch_ch <= len(channels) else 0
            if 800 <= v <= 2200:
                if self._sw is not None and abs(v - self._sw) >= self.SWITCH_MOVE:
                    self._sw_at = now
                    self._check_loiter(now, gcs_mode_at)
                self._sw = v

    def mode(self, mode: str, now: float, disarmed: bool, gcs_mode_at: float = None):
        with self.lock:
            if disarmed and mode == "LOITER" and self._mode not in ("", "LOITER"):
                self._loiter_at = now
                self._check_loiter(now, gcs_mode_at)
            self._mode = mode

    def _check_loiter(self, now: float, gcs_mode_at):
        """The mode report normally follows the switch. RC data is sent less often, so it may also come just before."""
        if self.loiter_ts or self._loiter_at is None or self._sw_at is None:
            return
        by_gcs = gcs_mode_at is not None and now - gcs_mode_at < self.GCS_QUIET_S
        if -1.5 <= self._loiter_at - self._sw_at <= self.REPORT_S and not by_gcs:
            self.loiter_ts = now_timestamp_str()


def compass_word(lat1: float, lon1: float, lat2: float, lon2: float) -> str:
    """Direction from point 1 to point 2 in words."""
    b = math.degrees(math.atan2((lon2 - lon1) * math.cos(math.radians(lat1)), lat2 - lat1)) % 360.0
    return ("NORTH", "NORTH-EAST", "EAST", "SOUTH-EAST", "SOUTH", "SOUTH-WEST", "WEST", "NORTH-WEST")[int((b + 22.5) // 45) % 8]


def is_pilot_label(label: str) -> bool:
    return (label or "").startswith("PILOT HAS CONTROL")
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
    conn_epoch: int = 0
    had_flight_seen: bool = False
    was_armed: bool = False

    def reset(self):
        self.sticks_ts = None
        self.loiter_ts = None


def check_and_expire_confirmations(
    state: DroneConfirmationState,
    *,
    conn_epoch: int,
    armed: bool,
    had_flight: bool,
    param_changed: bool = False,
) -> str:
    """Reset the stick and Loiter confirmations on reconnect or parameter change.
    Returns reason string if reset occurred, else ''."""
    reason = ""
    if conn_epoch != state.conn_epoch:
        state.conn_epoch = conn_epoch
        if state.sticks_ts or state.loiter_ts:
            reason = "reconnected"
        state.reset()
        state.had_flight_seen = False
        state.was_armed = bool(armed)
        return reason

    if param_changed:
        if state.sticks_ts or state.loiter_ts:
            reason = "parameter changed"
        state.reset()
        return reason

    state.was_armed = bool(armed)
    if had_flight:
        state.had_flight_seen = True
    return ""


def _pv(params: dict, name: str) -> str:
    v = (params or {}).get(name)
    return "not read" if v is None else f"{float(v):g}"


def resting_battery_problem(battery_v, cells) -> str:
    """'' if a resting pack is full, else the reason. No voltage is a problem, never a skip."""
    if battery_v is None or float(battery_v) <= 0.0:
        return "BATTERY voltage not known"
    n = max(1, int(cells or 1))
    vpc = float(battery_v) / n
    if vpc > MAX_CELL_V:
        return f"BATTERY CELL COUNT WRONG ({float(battery_v):.2f}V is {vpc:.2f}V/cell for {n}S)"
    if vpc < 4.0:
        return f"BATTERY NOT FULL ({float(battery_v):.2f}V = {vpc:.2f}V/cell < 4.0V/cell)"
    return ""


def evaluate_single_flight_lock(did: int, **kw) -> tuple:
    """(unlocked, blockers). Warnings never lock: see evaluate_single_flight()."""
    blocks, _warns = evaluate_single_flight(did, **kw)
    return (len(blocks) == 0), blocks


def evaluate_single_flight(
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
    battery_v: float = None,
    battery_cells: int = 6,
    today_str: str = None,
    now_mono: float = None,
    stale: list = (),
    prearm_ok: bool = None,
    airborne: str = "GROUND",
    backup_params_unread: int = 0,
    hm30_network: bool = False,
    serial_unknown: bool = False,
    hdop: float = 0.0,
) -> tuple:
    """Everything that is checked before ARM, TAKE OFF and START MISSION.
    stale: names of live values that are missing or too old.
    prearm_ok: the drone's own pre-arm result (None = pre-arm checks switched off or not reported).
    airborne: 'GROUND', 'AIR' or 'UNKNOWN'.
    hm30_network: the port is a fixed address on the HM30 network (logic.is_hm30_network_port).
    serial_unknown: a serial port with an unknown device on it, so it can be the flight controller itself.
    Returns (blockers, warnings). Blockers can never be overridden. Warnings never block (EXPERT MODE)."""
    blocks, warns = [], []

    if identity_error:
        blocks.append(f"Identity error: {identity_error}")
    if not link_ok:
        blocks.append(f"Drone {did} link not active")

    if airborne == "AIR":
        blocks.append(f"Drone {did} is already IN THE AIR (use HOLD, LAND or RETURN HOME)")
    elif airborne != "GROUND":
        blocks.append("Drone has not confirmed that it is on the ground")
    if stale:
        blocks.append(f"OLD or missing live data: {', '.join(stale)}")

    if other_armed:      # also when its link is lost: it may still be flying
        other_id = 2 if did == 1 else 1
        blocks.append(f"Drone {other_id} must be disconnected or disarmed")

    if is_simulator:
        if battery_pct is not None and battery_pct <= MIN_BATTERY_PCT:
            warns.append(f"Battery {battery_pct:.0f}% (should be > {MIN_BATTERY_PCT:.0f}%)")
        if prearm_ok is False or (prearm_ok is None and prearm_messages):
            blocks.append(f"Pre-arm message: {prearm_messages[-1] if prearm_messages else 'check failing'}")
        return blocks, warns

    # --- REAL DRONE: connection ---
    over_hm30 = medium == "radio" or (medium == "network" and hm30_network)
    if usb_looks_like_fc:
        blocks.append("Laptop is connected directly to the flight controller by USB")
    elif serial_unknown and not hm30_confirmed:
        blocks.append("USB device is not known: it may be the flight controller itself")
    elif not hm30_confirmed or not over_hm30:
        warns.append("HM30 radio not confirmed for this connection")
    if continuous_link_s < LINK_GOOD_MIN_S:
        warns.append(f"Radio link stable for only {continuous_link_s:.0f}s / {LINK_GOOD_MIN_S:.0f}s")

    # Radio controller
    rc_valid = (
        isinstance(rc_channels, (list, tuple))
        and len(rc_channels) >= 4
        and all(800 <= int(ch or 0) <= 2200 for ch in rc_channels[:4])
    )
    if not rc_valid:
        blocks.append("Live RC channels (ch1-ch4 in 800-2200) not seen")
    if rc_failsafe_active:
        blocks.append("Radio failsafe is active")
    if not is_timestamp_today(conf_state.sticks_ts, today_str):
        warns.append("Pilot stick test not seen today")
    if not is_timestamp_today(conf_state.loiter_ts, today_str):
        warns.append("Loiter switch test not seen today")

    # GPS / prearm / battery
    if (gps_fix or "").upper() not in GOOD_GPS_FIXES:
        blocks.append(f"GPS fix is {gps_fix or 'NONE'} (need 3D FIX or better)")
    if satellites is None or int(satellites) < MIN_SATELLITES:
        warns.append(f"Satellites {satellites if satellites is not None else 0} < {MIN_SATELLITES}")
    prm = params or {}
    hdop_max = float(prm.get("GPS_HDOP_GOOD") or 140.0) / 100.0
    if hdop is None:
        warns.append("HDOP (GPS accuracy) not reported")
    elif float(hdop) > hdop_max:
        warns.append(f"HDOP {float(hdop):.2f} > {hdop_max:.2f} (GPS position is less accurate)")
    if prearm_ok is False or (prearm_ok is None and prearm_messages):
        why = prearm_messages[-1] if prearm_messages else "drone reports a failed check"
        blocks.append(f"Pre-arm active: {why}")
    elif prearm_ok is None:
        blocks.append("Pre-arm result not reported by the drone")
    if battery_pct is None or float(battery_pct) <= MIN_BATTERY_PCT:
        pct_s = f"{battery_pct:.0f}%" if battery_pct is not None else "--"
        warns.append(f"Battery {pct_s} (should be > {MIN_BATTERY_PCT:.0f}%)")
    b_msg = resting_battery_problem(battery_v, battery_cells)
    if b_msg:
        warns.append(b_msg)

    # Failsafe settings
    if prm.get("FENCE_ENABLE") != 1.0:
        blocks.append("Fence is not enabled (FENCE_ENABLE != 1)")
    if (prm.get("FS_THR_ENABLE") or 0) <= 0:
        blocks.append("Radio failsafe is OFF (FS_THR_ENABLE <= 0)")
    if (prm.get("BATT_FS_LOW_ACT") or 0) <= 0:
        blocks.append("Low battery failsafe is OFF (BATT_FS_LOW_ACT <= 0)")
    if prm.get("ARMING_CHECK") != 1.0:
        blocks.append(f"All arming checks must be on (ARMING_CHECK = {_pv(prm, 'ARMING_CHECK')}, need 1)")
    if not 1 <= (prm.get("FS_GCS_ENABLE") or 0) <= 6:
        blocks.append(f"Ground station failsafe is OFF (FS_GCS_ENABLE = {_pv(prm, 'FS_GCS_ENABLE')})")
    if prm.get("SYSID_MYGCS") != float(GCS_SYSID):
        blocks.append(f"SYSID_MYGCS = {_pv(prm, 'SYSID_MYGCS')}, must be {GCS_SYSID} (this GCS)")

    # Backup today & no unexplained changes
    if not backup_full or not is_timestamp_today(backup_ts_str, today_str):
        warns.append("No full parameter backup made today")
    elif backup_params:
        changes = [c for c in sl.compute_param_changes(backup_params, prm)
                   if not is_self_changing_param(c["name"])]
        if backup_params_unread > 0:
            warns.append(f"Parameters not compared with the backup yet ({backup_params_unread} left)")
        if changes:
            names = ", ".join(c["name"] for c in changes[:4]) + (f" and {len(changes) - 4} more" if len(changes) > 4 else "")
            warns.append(f"Parameters changed since the backup: {names}")
    return blocks, warns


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


# ------------------------------------------------------------------ Part B: Small Autonomous Mission
SMALL_MISSION_DEFAULT_ALT_M = 6.0
SMALL_MISSION_DEFAULT_SPEED_MS = 3.0
SMALL_MISSION_NORMAL_RADIUS_M = 30.0
SMALL_MISSION_MIN_WPS = 1
SMALL_MISSION_MAX_WPS = 6
SMALL_MISSION_HOLD_S = 10.0
SMALL_MISSION_MAX_MOVED_M = 5.0   # drone must still stand this close to the uploaded launch point


def geo_dist_m(p1: tuple, p2: tuple) -> float:
    """Distance in meters between two (lat, lon) points."""
    lat1, lon1 = float(p1[0]), float(p1[1])
    lat2, lon2 = float(p2[0]), float(p2[1])
    dlat = (lat2 - lat1) * 111320.0
    dlon = (lon2 - lon1) * 111320.0 * math.cos(math.radians(0.5 * (lat1 + lat2)))
    return math.hypot(dlat, dlon)


def point_in_polygon(lat: float, lon: float, poly: list) -> bool:
    """Ray-casting point-in-polygon check for [(lat, lon), ...]."""
    if not poly or len(poly) < 3:
        return False
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        yi, xi = float(poly[i][0]), float(poly[i][1])
        yj, xj = float(poly[j][0]), float(poly[j][1])
        if ((yi > lat) != (yj > lat)) and (lon < (xj - xi) * (lat - yi) / ((yj - yi) or 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def validate_small_mission(
    home_lat,
    home_lon,
    waypoints: list,
    alt_m: float,
    speed_ms: float,
    params: dict = None,
    fence_poly: list = None,
    require_fence_param: bool = True,
) -> tuple:
    """Validate small autonomous mission (normally 1-6 waypoints).
    Returns (blocks, warnings). Blocks are only values that make no flyable mission, or a fence that is off."""
    blocks = []
    warnings = []
    params = params or {}

    if home_lat is None or home_lon is None or (abs(float(home_lat)) < 1e-5 and abs(float(home_lon)) < 1e-5):
        blocks.append("Valid GPS launch position required (cannot be 0,0)")
    if not waypoints or len(waypoints) < SMALL_MISSION_MIN_WPS:
        blocks.append(f"Click at least {SMALL_MISSION_MIN_WPS} waypoint on the map")
    elif len(waypoints) > SMALL_MISSION_MAX_WPS:
        warnings.append(f"{len(waypoints)} waypoints (normal: at most {SMALL_MISSION_MAX_WPS}): longer flight, more battery used")

    if alt_m <= 0:
        blocks.append("Mission height must be > 0 m")
    if speed_ms <= 0:
        blocks.append("Mission speed must be > 0 m/s")

    if require_fence_param and params.get("FENCE_ENABLE") != 1.0:
        blocks.append("Fence is not enabled (FENCE_ENABLE != 1)")

    f_warn = fence_height_warning(alt_m, params)
    if f_warn:
        warnings.append(f_warn)

    # Check circle fence if enabled (bit 1 = 2)
    ftype = int(params.get("FENCE_TYPE") or 0)
    frad = float(params.get("FENCE_RADIUS") or 0.0)
    if (ftype & 2) and frad > 0 and home_lat is not None and home_lon is not None:
        for i, wp in enumerate(waypoints or (), 1):
            d = geo_dist_m((home_lat, home_lon), wp)
            if d > frad:
                warnings.append(f"Waypoint {i} ({d:.1f} m) is outside FENCE_RADIUS ({frad:.0f} m): {FENCE_HIT_TEXT}")

    # Check polygon fence if stored on drone (bit 2 = 4)
    if fence_poly and len(fence_poly) >= 3:
        if home_lat is not None and home_lon is not None and not point_in_polygon(float(home_lat), float(home_lon), fence_poly):
            warnings.append(f"Launch position is outside the drone's polygon fence: {FENCE_HIT_TEXT}")
        for i, wp in enumerate(waypoints or (), 1):
            if not point_in_polygon(float(wp[0]), float(wp[1]), fence_poly):
                warnings.append(f"Waypoint {i} is outside the drone's polygon fence: {FENCE_HIT_TEXT}")
    elif (ftype & 4) and require_fence_param:
        warnings.append("Polygon fence is on (FENCE_TYPE bit 2), but its corners were not read: waypoints not compared with it")

    # Part A2: soft warnings (outside normal range -> confirm, do not hard-block)
    if alt_m < 3.0 or alt_m > 10.0:
        warnings.append(
            f"Height {alt_m:.1f} m is outside normal range (3-10 m). "
            "What could happen: too low risks ground obstacles; too high increases wind drift and battery draw."
        )
    if speed_ms < 1.0 or speed_ms > 6.0:
        warnings.append(
            f"Speed {speed_ms:.1f} m/s is outside normal range (1-6 m/s). "
            "What could happen: fast speed increases overshoot in small areas."
        )
    if home_lat is not None and home_lon is not None:
        for i, wp in enumerate(waypoints or (), 1):
            d = geo_dist_m((home_lat, home_lon), wp)
            if d > SMALL_MISSION_NORMAL_RADIUS_M:
                warnings.append(
                    f"Waypoint {i} is {d:.1f} m from launch (normal <= {SMALL_MISSION_NORMAL_RADIUS_M:.0f} m). "
                    "What could happen: farther flights reduce visual line-of-sight and reserve battery."
                )

    return blocks, warnings


def build_small_mission_items(home_lat: float, home_lon: float, waypoints: list,
                              alt_m: float, speed_ms: float) -> list:
    """Build MAVLink mission tuples (frame, cmd, p, lat, lon, alt) for SharedDroneHub.upload_small_mission."""
    items = [
        # Seq 0: Home
        (0, 16, [0.0, 0.0, 0.0, 0.0], float(home_lat), float(home_lon), 0.0),
        # Seq 1: NAV_TAKEOFF
        (3, 22, [0.0, 0.0, 0.0, 0.0], float(home_lat), float(home_lon), float(alt_m)),
        # Seq 2: DO_CHANGE_SPEED (p1=0 airspeed/default, p2=speed_ms, p3=-1 throttle unchanged)
        (2, 178, [0.0, float(speed_ms), -1.0, 0.0], 0.0, 0.0, 0.0),
    ]
    for lat, lon in waypoints:
        items.append((3, 16, [0.0, 0.0, 0.0, 0.0], float(lat), float(lon), float(alt_m)))
    # Final: NAV_LAND at launch point
    items.append((3, 21, [0.0, 0.0, 0.0, 0.0], float(home_lat), float(home_lon), 0.0))
    return items


def describe_gcs_link_loss_behavior(params: dict) -> str:
    """Part B4: Plain-English description of what the drone does on GCS link loss with its present settings."""
    if not params:
        return "GCS link loss behavior: parameters not loaded yet."
    fs_en = int(round(float(params.get("FS_GCS_ENABLE") or 0)))
    fs_opt = int(round(float(params.get("FS_OPTIONS") or 0)))
    rtl_m = float(params.get("RTL_ALT") or 1500.0) / 100.0
    if fs_en == 0:
        return "LINK LOST ACTION (FS_GCS_ENABLE=0): GCS failsafe OFF — drone keeps hovering in GUIDED or continuing AUTO."
    act_map = {
        1: f"RTL at {rtl_m:.1f} m",
        3: f"SmartRTL or RTL at {rtl_m:.1f} m",
        4: "SmartRTL or LAND",
        5: "LAND immediately",
        6: f"AUTO DO_LAND_START or RTL at {rtl_m:.1f} m",
    }
    act = act_map.get(fs_en, f"mode action {fs_en}")
    auto_txt = "AUTO continues mission (FS_OPTIONS bit 1=2)" if (fs_opt & 2) else f"AUTO triggers {act}"
    land_txt = " | LAND continues (bit 3=8)" if (fs_opt & 8) else ""
    return f"LINK LOST ACTION (FS_GCS_ENABLE={fs_en}, FS_OPTIONS={fs_opt}): In GUIDED -> {act}. In {auto_txt}.{land_txt}"
