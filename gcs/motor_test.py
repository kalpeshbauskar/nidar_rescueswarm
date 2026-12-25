"""MOTOR TEST: which motor turns, the one-at-a-time sequence, and the saved results. No Qt in this file.

ArduCopter 4.4.4 facts (motor_test.cpp):
  - DO_MOTOR_TEST param1 is the test order (clockwise from front right), not the motor number: see motor_frames.py
  - the drone reports itself ARMED while a motor turns, and disarms when the test ends
  - the drone ends the test itself after param4 seconds, so a motor stops even when the link is lost
"""
import json
import os
import statistics
import threading
import time

from gcs.motor_frames import CLASS_NAMES, FRAMES, TRI, TYPE_NAMES

DEFAULT_DIR = os.path.expanduser("~/.nidar_gcs/motor_tests")
CMD_MOTOR_TEST, CMD_SET_INTERVAL = 209, 511
OK, NOT_OK, NOT_TESTED = "OK", "NOT OK", "NOT TESTED"
MAX_MOTORS = 12
HEARTBEAT_MAX_AGE_S = 3.0
WARNING_PREFIX = "MOTOR TEST NOT OK"
QUESTIONS = (("right_motor", "RIGHT MOTOR TURNED?", True, "another motor turned"),
             ("right_direction", "RIGHT DIRECTION?", True, "wrong direction"),
             ("smooth", "SMOOTH?", True, "not smooth"),
             ("hot", "HOT?", False, "hot"))


# ---------------------------------------------------------------- frame -> motors
class Motor:
    """order: DO_MOTOR_TEST param1. number: the real motor number, None when the frame is unknown."""

    def __init__(self, order: int, number=None, angle=None, turn: str = "", position: str = ""):
        self.order, self.number, self.angle, self.turn = order, number, angle, turn
        self.position = position or f"Test position {order}"
        self.name = f"{position} (Motor {number})" if number else self.position


class Frame:
    def __init__(self, known: bool, text: str, motors: list):
        self.known, self.text, self.motors = known, text, motors


def _side(angle: float) -> str:
    a = abs(angle)
    if a <= 10:
        return "FRONT"
    if a >= 170:
        return "BACK"
    side = "RIGHT" if angle > 0 else "LEFT"
    return side if 80 <= a <= 100 else f"{'FRONT' if a < 80 else 'BACK'} {side}"


def frame_from_params(params: dict) -> Frame:
    params = params or {}
    cls, typ = params.get("FRAME_CLASS"), params.get("FRAME_TYPE")
    rows = None
    if cls is not None and typ is not None:
        cls, typ = int(round(cls)), int(round(typ))
        if cls == 7:
            rows = [(a, d, o, n) for a, d, o, n in TRI]
        else:
            tab = FRAMES.get((cls, typ)) or FRAMES.get((cls, None))
            rows = [(a, d, o, i) for i, (a, d, o) in enumerate(tab, 1)] if tab else None
    if not rows:
        what = "not read yet" if cls is None or typ is None else f"class {cls}, type {typ}"
        return Frame(False, f"UNKNOWN FRAME ({what})", [Motor(i) for i in range(1, _count_outputs(params) + 1)])
    rows.sort(key=lambda r: r[2])
    arms = {}                                       # side -> its different angles, in test order
    for a, *_ in rows:
        arms.setdefault(_side(a), []).append(abs(a))
    motors, used = [], {}
    for a, d, o, n in rows:
        pos, angles = _side(a), arms[_side(a)]
        if len(set(angles)) > 1:
            pos += f" {abs(a):.0f}\u00b0"
        same = angles.count(abs(a))
        if same > 1:                                # two motors on one arm
            used[a] = used.get(a, 0) + 1
            pos += f", {used[a]} of {same} on this arm"
        motors.append(Motor(o, n, a, d, pos))
    return Frame(True, f"{CLASS_NAMES[cls]} {TYPE_NAMES.get(typ, f'type {typ}')}", motors)


def _count_outputs(params: dict) -> int:
    """Motors of an unknown frame: outputs set to Motor1-8 (33-40) or Motor9-12 (82-85). 0 = not all read."""
    fn = [params.get(f"SERVO{i}_FUNCTION") for i in range(1, 17)]
    if any(f is None for f in fn):
        return 0
    return sum(1 for f in fn if 33 <= int(round(f)) <= 40 or 82 <= int(round(f)) <= 85)


# ---------------------------------------------------------------- results
def new_record(did: int, frame: Frame, motors: list, settings: dict, before: dict = None) -> dict:
    """A motor that was NOT OK stays NOT OK until somebody tests it again and says OK."""
    now = time.localtime()
    old = {m["order"]: m for m in (before or {}).get("motors", ())}
    rec = {"drone": did, "date": time.strftime("%Y-%m-%d %H:%M:%S", now), "ended": "",
           "file": f"D{did}_{time.strftime('%Y%m%d_%H%M%S', now)}.json",
           "settings": dict(settings, frame=frame.text), "motors": []}
    for m in motors:
        o = old.get(m.order)
        if o and o["verdict"] == NOT_OK:
            rec["motors"].append(dict(o, motor=m.number, name=m.name, turn=m.turn))
        else:
            rec["motors"].append({"order": m.order, "motor": m.number, "name": m.name, "turn": m.turn,
                                  "ran": False, "verdict": NOT_TESTED, "fault": "", "amps": None, "vibration": None})
    return rec


def start_row(row: dict, settings: dict):
    """The motor turns now: its old answers and numbers are no longer true."""
    row.update(ran=True, date=time.strftime("%Y-%m-%d %H:%M:%S"), amps=None, vibration=None,
               throttle_pct=settings["throttle_pct"], seconds=settings["seconds"], runs=row.get("runs", 0) + 1)
    for k, *_ in QUESTIONS:
        row[k] = None
    if row["verdict"] != NOT_OK:
        row["verdict"], row["fault"] = NOT_TESTED, ""


def faults(row: dict) -> list:
    return [bad for k, _q, good, bad in QUESTIONS if row.get(k) is not None and row[k] is not good]


def verdict(row: dict) -> str:
    if not row.get("ran"):
        return NOT_TESTED
    if faults(row):
        return NOT_OK
    return NOT_TESTED if any(row.get(k) is None for k, *_ in QUESTIONS) else OK


def answer(row: dict, key: str, value):
    row[key] = value
    v = verdict(row)
    if v == NOT_TESTED and row["verdict"] == NOT_OK:
        return                                      # an unfinished answer does not clear an old fault
    row["verdict"], row["fault"] = v, ", ".join(faults(row))


def hints(rows: list) -> dict:
    """{test order: text} for a motor whose current or vibration differs clearly from the others. A hint, not proof."""
    out = {}
    for key, word, unit, least, share in (("amps", "current", "A", 0.3, 0.35), ("vibration", "vibration", "m/s\u00b2", 3.0, 0.6)):
        vals = [(r["order"], r[key]) for r in rows if r.get(key) is not None]
        if len(vals) < 3:
            continue
        for o, v in vals:
            mid = statistics.median(x for k, x in vals if k != o)
            if abs(v - mid) > max(least, share * abs(mid)):
                out[o] = (out[o] + "; " if o in out else "") + \
                    f"{word} {'higher' if v > mid else 'lower'} than the others ({v:.1f}, others {mid:.1f} {unit})"
    return out


_cache = {}


def save(rec: dict, folder: str = None):
    folder = folder or DEFAULT_DIR
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, rec["file"])
    with open(path + ".tmp", "w", encoding="utf-8") as f:
        json.dump(rec, f, indent=1)
    os.replace(path + ".tmp", path)
    _cache.clear()


def latest(did: int, folder: str = None):
    """The newest saved test of this drone, or None."""
    folder = folder or DEFAULT_DIR
    try:
        stamp = os.stat(folder).st_mtime_ns
        if _cache.get((folder, did), (None,))[0] != stamp:
            rec = None
            for n in sorted((n for n in os.listdir(folder) if n.startswith(f"D{did}_") and n.endswith(".json")), reverse=True):
                try:
                    with open(os.path.join(folder, n), encoding="utf-8") as f:
                        rec = json.load(f)
                    break
                except ValueError:
                    continue                        # a damaged file: use the one before
            _cache[(folder, did)] = (stamp, rec)
        return _cache[(folder, did)][1]
    except OSError:
        return None


def flight_warnings(did: int) -> list:
    bad = [m for m in (latest(did) or {}).get("motors", ()) if m["verdict"] == NOT_OK]
    return [f"{WARNING_PREFIX}: " + "; ".join(f"{m['name']}: {m['fault']} ({m.get('date', '')[:16]})" for m in bad)] if bad else []


def check_row(did: int) -> tuple:
    """(status word, text) for the CHECK page."""
    rec = latest(did)
    if rec is None:
        return "WATCH", "NOT TESTED: use SERVICE > 4. Arm & Tests"
    bad = [f"{m['name']}: {m['fault']}" for m in rec["motors"] if m["verdict"] == NOT_OK]
    if bad:
        return "ACT NOW", "NOT OK: " + "; ".join(bad)
    n_ok = sum(m["verdict"] == OK for m in rec["motors"])
    if n_ok < len(rec["motors"]):
        return "WATCH", f"{n_ok} of {len(rec['motors'])} motors OK, the rest NOT TESTED ({rec['date'][:16]})"
    return "GOOD", f"all {n_ok} motors OK ({rec['date'][:16]})"


def report_rows(recs: dict) -> list:
    """Rows (drone, date, motor, result, amps, vibration, note) for REPORT."""
    out = []
    for did, rec in sorted((recs or {}).items()):
        hint = hints(rec["motors"]) if rec else {}
        for m in rec["motors"] if rec else ():
            note = "; ".join(x for x in (m["fault"], f"hint: {hint[m['order']]}" if m["order"] in hint else "") if x)
            out.append((f"D{did}", m.get("date", "") or rec["date"], m["name"], m["verdict"], _num(m["amps"], "A"),
                        _num(m["vibration"], "m/s\u00b2"), note,
                        f"{m['throttle_pct']:.0f}% {m['seconds']:.1f} s" if m.get("runs") else "--"))
    return out


def report_lines(recs: dict) -> list:
    return [f"  {d}  {date}  {name}: {res}  at {setting}, current {a}, vibration {v}{'  [' + note + ']' if note else ''}"
            for d, date, name, res, a, v, note, setting in report_rows(recs)]


def _num(v, unit: str) -> str:
    return "--" if v is None else f"{v:.1f} {unit}"


# ---------------------------------------------------------------- the sequence
class MotorTestRun:
    """Runs motors one at a time in its own thread. Any problem stops the motor and cancels the rest.

    problem(turning): '' or why the test must not go on; turning = one of our motors turns now, so the drone
    itself reports ARMED. on_event(kind, motor, text): kind = running, done, waiting, ended."""

    def __init__(self, hub, did: int, rec: dict, motors: list, settings: dict, problem, on_event):
        self.hub, self.did, self.rec, self.motors, self.settings = hub, did, rec, motors, settings
        self.problem, self.on_event = problem, on_event
        self.run = None
        self._turning_until = 0.0
        self._idle_amps = None
        self.th = threading.Thread(target=self._work, daemon=True, name=f"MotorTest{did}")

    def start(self):
        self.run = self.hub.begin_run(self.did, "MOTOR TEST")
        self.th.start()

    def alive(self) -> bool:
        return self.th.is_alive()

    def stop(self, why: str):
        """No further motor is ever started after this returns. The page also sends the stop command itself."""
        with self.hub.run_locks[self.did]:
            if not self.run.cancelled.is_set():
                self.run.why = why
                self.run.cancelled.set()

    def _work(self):
        why = ""
        try:
            for mid in (1, 241):                    # current and vibration: 5 values per second during the test
                self.hub.send_command_long(self.did, CMD_SET_INTERVAL, p1=mid, p2=200000)
            for i, m in enumerate(self.motors):
                why = self._pause(m, self.settings["pause_s"] if i else 0.0) or self._one(m)
                if why:
                    break
        except Exception as e:
            why = f"GCS error: {e}"
        finally:
            if why and time.monotonic() < self._turning_until:      # else nothing of ours turns
                self._send_stop()
            for mid in (1, 241):
                self.hub.send_command_long(self.did, CMD_SET_INTERVAL, p1=mid, p2=1000000)
            self.hub.end_run(self.did, self.run)
            self.rec["ended"] = f"STOPPED: {why}" if why else "FINISHED"
            save(self.rec)
            self.hub.logger.log_command("MOTOR_TEST", self.did, "STOPPED" if why else "FINISHED", why)
            self.on_event("ended", None, self.rec["ended"])

    def _why(self, turning: bool) -> str:
        if self.run.cancelled.is_set():
            return self.run.why or "cancelled"
        if not self.hub.drones[self.did].is_link_ok() or self.hub.data_age(self.did, "heartbeat") > HEARTBEAT_MAX_AGE_S:
            return "link lost"
        return self.problem(turning)

    def _send_stop(self):
        for _ in range(3):
            self.hub.send_command_long(self.did, CMD_MOTOR_TEST, p1=1)      # 0 % for 0 s: ends the running test
            time.sleep(0.15)

    def _amps(self):
        return self.hub.service_snapshot(self.did)["telemetry"].get("battery_a")

    def _pause(self, m, seconds: float) -> str:
        """Wait, then make sure that the drone has disarmed itself after the motor before."""
        start = time.monotonic()
        while True:
            t = time.monotonic() - start
            armed = bool(self.hub.drones[self.did].armed)
            why = self._why(turning=t < max(seconds, 1.0) + 1.5 and armed)
            if why:
                return why
            if t >= seconds and not armed and (not seconds or self.hub.data_age(self.did, "heartbeat") < t):
                self._idle_amps = self._amps()
                return ""
            if seconds:
                self.on_event("waiting", m, f"{max(0.0, seconds - t):.0f}")
            time.sleep(0.05)

    def _one(self, m) -> str:
        s, row = self.settings, next(r for r in self.rec["motors"] if r["order"] == m.order)
        self.hub.arm_origin[self.did] = "motor_test"        # the drone will say ARMED: this is not a pilot
        t0 = time.monotonic()
        self._turning_until = t0 + s["seconds"] + 4.0       # 4 s for a slow answer
        ok, _res, msg = self.hub.send_command_long_ack(
            self.did, CMD_MOTOR_TEST, p1=m.order, p2=0, p3=s["throttle_pct"], p4=s["seconds"], p5=1, run=self.run)
        if not ok:
            if not self.hub.drones[self.did].armed:
                self.hub.arm_origin[self.did] = None
            if msg == "CANCELLED":
                return self.run.why or "cancelled"
            self._send_stop()                               # NO REPLY: the motor may be turning
            self._turning_until = 0.0
            return f"{m.name} REFUSED or not confirmed: {msg}\n" + self.hub.explain_failure(
                self.did, CMD_MOTOR_TEST, msg, t0, label=f"{m.name} TEST")
        start_row(row, s)
        self.on_event("running", m, "")
        start, amps, vib, seen = time.monotonic(), [], [], {}
        why = ""
        while time.monotonic() - start < s["seconds"] and not why:
            snap = self.hub.service_snapshot(self.did)
            for kind, store, val in (("sys_status", amps, snap["telemetry"].get("battery_a")),
                                     ("vibration", vib, max(snap["vibration"][:3]) if snap["vibration"] else None)):
                ts = snap["msg_ts"].get(kind)
                # the first half second is the start-up peak
                if ts and ts > start + min(0.5, s["seconds"] / 2) and ts != seen.get(kind) and val is not None:
                    seen[kind] = ts
                    store.append(val)
            why = self._why(turning=True)
            time.sleep(0.03)
        if amps:
            row["amps"] = round(max(0.0, statistics.median(amps) - (self._idle_amps or 0.0)), 2)
        if vib:
            row["vibration"] = round(statistics.median(vib), 1)
        save(self.rec)
        self.on_event("done", m, "")
        if not why:
            self._turning_until = 0.0
        return why
