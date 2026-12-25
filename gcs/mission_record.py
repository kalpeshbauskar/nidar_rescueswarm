"""What happened during a mission: manual interventions, failsafes, aborts and link losses.

NIDAR rule 8.16 and the penalty table: every operator action after START counts as manual input (-50 each), except a
safety abort or an emergency recall. So LAND, RETURN HOME and ABORT are recorded as ABORT events and never counted.
A mission runs from START until landing. A drone flying in AUTO is also in a mission, whoever started it."""
import threading
import time

import control_centre as cc
from gcs import single_flight_logic as sfl

MANUAL, FAILSAFE, ABORT, LINK_LOST = "MANUAL", "FAILSAFE", "ABORT", "LINK LOST"
FAILSAFE_TEXT_S = 5.5       # a failsafe text can arrive this long after the mode change it caused
CMD_REBOOT, CMD_SET_SERVO = 246, 183


def warning_text(did: int, action: str) -> str:
    return (f"DRONE {did}: {action} during a mission is a MANUAL INTERVENTION.\n"
            "The rulebook takes 50 points for each one. LAND, RETURN HOME and ABORT are never counted.")


class MissionRecord:
    def __init__(self, logger, event_cb):
        self.logger, self.event_cb = logger, event_cb
        self.lock = threading.RLock()
        self._rows, self.fleet, self._single = [], False, set()
        self._armed = {1: False, 2: False}
        self._pilot = {1: ("", 0.0, True), 2: ("", 0.0, True)}     # (PILOT / RECALL / "", since, already recorded)
        self._seen_failsafes, self._lost = set(), {}

    # ---- when is a mission running
    def active(self, did: int = None) -> bool:
        with self.lock:
            return self.fleet or (bool(self._single) if did is None else did in self._single)

    def _reset(self):
        self._rows = []
        self._seen_failsafes.clear()
        self._lost.clear()
        self._pilot = {d: (st, since, True) for d, (st, since, _done) in self._pilot.items()}

    def start_fleet(self, rows: list = None):
        """START MISSION. With rows: the GCS was restarted during this mission."""
        with self.lock:
            self._reset()
            self._rows = [dict(r) for r in rows or []]
            self.fleet = True

    def end_fleet(self):
        with self.lock:
            self.fleet = False
            self._single.clear()

    def start_single(self, did: int):
        with self.lock:
            if not self.active():
                self._reset()
            self._single.add(did)

    def end_single(self, did: int):
        with self.lock:
            self._single.discard(did)

    # ---- what happened
    def rows(self, kind: str = None) -> list:
        with self.lock:
            return [dict(r) for r in self._rows if kind in (None, r["kind"])]

    def manual_count(self) -> int:
        return len(self.rows(MANUAL))

    def _add(self, kind: str, did: int, what: str) -> dict:
        row = {"ts_utc": cc.utc_iso(), "drone": did, "kind": kind, "what": what}
        with self.lock:
            self._rows.append(row)
        return row

    def manual(self, did: int, action: str, detail: str = ""):
        """One manual action that is really being sent (or seen). Nothing happens outside a mission."""
        if not self.active():
            return
        self._add(MANUAL, did, f"{action} {detail}".strip())
        self.logger.log_command("MANUAL_INTERVENTION", did, action, detail)
        self.event_cb(f"D{did}_MANUAL", f"MANUAL INTERVENTION {self.manual_count()}: {action} {detail}".rstrip())

    def abort(self, did: int, what: str):
        """Safety abort or recall. did 0 = both drones. Call it AFTER the command is on its way."""
        if self.active() or any(self._armed.values()):
            self._add(ABORT, did, what)

    def command_sent(self, did: int, cmd_id: int, p1: float, p2: float):
        """Commands of the SERVICE page that count as manual input."""
        if cmd_id == CMD_SET_SERVO and p2 >= 1500:
            self.manual(did, "MANUAL KIT RELEASE", f"servo {int(p1)}")
        elif cmd_id == CMD_REBOOT:
            self.manual(did, "SYSTEM RESET")

    def failsafe(self, ev: dict, on: bool = True):
        """ev from flight_logic.classify_failsafe_banner; on=False ends a lasting alarm such as PROX."""
        with self.lock:
            if not on:
                return self._seen_failsafes.discard(ev["key"])
            if ev["key"] in self._seen_failsafes or not (self.active() or any(self._armed.values())):
                return
            self._seen_failsafes.add(ev["key"])
            self._add(FAILSAFE, ev["drone_id"], ev["what"])

    def link(self, did: int, ok: bool, now: float):
        with self.lock:
            if not ok:
                if did not in self._lost and (self.active(did) or self._armed[did]):
                    self._lost[did] = (now, self._add(LINK_LOST, did, "no data from the drone"))
            elif did in self._lost:
                t0, row = self._lost.pop(did)
                row["what"] = f"no data from the drone, back after {now - t0 + cc.LINK_TIMEOUT_S:.0f} s"

    def heartbeat(self, did: int, mode: str, armed: bool, label: str, now: float):
        """Every heartbeat, after ControlTracker. Finds pilot takeovers and recalls."""
        with self.lock:
            if armed and not self._armed[did] and not self.active() and not any(self._armed.values()):
                self._reset()                    # a new flight
            if armed and mode == "AUTO":
                self._single.add(did)
            st = ""
            if armed and mode not in sfl.GCS_MODES and sfl.is_pilot_label(label):
                st = "RECALL" if "FAILSAFE" in label else "PILOT"
            old, since, done = self._pilot[did]
            if st != old:
                # It ended before we were sure. Unless a failsafe explains it, it was the pilot.
                if old and not done and not label.startswith("FAILSAFE"):
                    self._takeover(did, old, "")
                since, done = now, False
            wait = FAILSAFE_TEXT_S if mode in sfl.FAILSAFE_MODES else 0.0
            if st and not done and now - since >= wait:
                self._takeover(did, st, mode)
                done = True
            self._pilot[did] = (st, since, done)
            if self._armed[did] and not armed:
                self._single.discard(did)        # landed: its mission is over
            self._armed[did] = armed

    def _takeover(self, did: int, st: str, mode: str):
        if not self.active(did):
            return
        if st == "PILOT":
            self.manual(did, "PILOT TAKEOVER", mode)
        else:
            self._add(ABORT, did, f"{mode or 'RTL or LAND'} not sent by this GCS (pilot recall or failsafe)")
