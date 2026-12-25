"""One drone uses its left-over kits for people of the other drone. Only with --share-kits, only simulators.

Order: both searches finished and own kits dropped, then
  Drone 2 helps: Drone 1 lands and disarms, Drone 2 helps, Drone 2 lands.
  Drone 1 helps: Drone 2 holds, Drone 1 helps, lands and disarms, Drone 2 lands.
The helper's Jetson checks everything again and may refuse. Anything unclear means: no sharing, land as always."""
import math
import threading
import time

import control_centre as cc
import nidar_core as nc
from gcs import logic

KITS = 5                     # per drone, as --kits of onboard_mission.py
SAME_PERSON_M = 5.0
WAITING_DRONE_M = 10.0       # sideways from the drone that holds at its wait point (7 m higher or lower)
MIN_BATTERY_PCT = 45         # as the holds: PAD_HOLD_MIN_BATT_PCT and --min-battery
HOLD_LIMIT_S = 26 * 60       # as PAD_HOLD_MAX_MISSION_S: after this no hold is extended
MISSION_LIMIT_S = 28 * 60    # as --max-minutes
DROP_ALT_M, SPEED_MPS = 8.0, 5.0
SETTLE_S = 20.0              # at most this long for the last positions and certainties
EXTEND_AFTER_S, EXTEND_EVERY_S = 80.0, 60.0
START_WAIT_S = 45.0          # from "go" until the helper must report

WATCH, SENDING, STARTING, HELPING, DONE = "WATCH", "SENDING", "STARTING", "HELPING", "DONE"


# ------------------------------------------------------------------ choosing people
def pick_extras(rows, finder: int, kits_left: int, allowed=lambda picked, p: True) -> list:
    """People of `finder` without a kit, most certain first. rows: SurvivorRegistry.snapshot()."""
    def near(a, b):
        return cc.geo_dist_m((a["lat"], a["lon"]), (b["lat"], b["lon"])) < SAME_PERSON_M
    has_kit = [r for r in rows if r["status"] in ("ASSIGNED", "DELIVERED")]
    left = [r for r in rows if r["drone_id"] == finder and r["status"] == "FOUND"
            and r["remote_id"] is not None and r.get("sure") is not None]
    out = []
    for r in sorted(left, key=lambda r: (-r["sure"], r["remote_id"])):
        if len(out) >= kits_left:
            break
        if not any(near(r, q) for q in has_kit + out) and allowed(out, r):
            out.append(r)
    return out


def _tri_dist(p, a, b, c):
    if abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) > 1e-6 and nc.inside(p, [a, b, c]):
        return 0.0
    return min(nc.seg_dist(p, a, b), nc.seg_dist(p, b, c), nc.seg_dist(p, a, c))


def way_ok(start, home, people, nfz=(), rally=None, d1_helps=False, waiting=None) -> bool:
    """True if every order of the people is safe (metres north/east), also after ABORT at any point."""
    pts = [start] + list(people)
    legs = [(a, b) for i, a in enumerate(pts) for b in pts[i + 1:]]
    legs_abort = legs + [(p, home) for p in pts]
    if rally is not None and not d1_helps:
        legs_abort += [(p, rally) for p in pts]
    for z in nfz:
        if len(z) >= 3 and any(logic._seg_crosses_poly(a, b, z) or logic._seg_edge_dist(a, b, z) < logic.NFZ_MARGIN_M
                               for a, b in legs_abort):
            return False
    if d1_helps:
        # ABORT sends Drone 1 straight home from any point of its way, and Drone 2 to its rally spot
        if rally is not None and any(_tri_dist(rally, a, b, home) < logic.MIN_RALLY_D1_PATH_DIST_M for a, b in legs):
            return False
        if waiting is not None and any(nc.seg_dist(waiting, a, b) < WAITING_DRONE_M for a, b in legs):
            return False
    return True


def trip_seconds(start, home, people, alt) -> float:
    targets = nc.order_targets(start, [dict(n=p[0], e=p[1]) for p in people])
    back = 2 * math.dist(start, home) / SPEED_MPS            # over the wait point, not straight home
    return nc.delivery_seconds(start, home, targets, alt, DROP_ALT_M, SPEED_MPS) + back


# ------------------------------------------------------------------ the sequence
class KitShare:
    """tick() is called by the landing coordinator and never sends a landing; it only says who must still hold."""

    def __init__(self, hub):
        self.hub = hub
        self.nfz, self.alts = [], {1: 25.0, 2: 32.0}
        self.lock = threading.RLock()
        self.acks = {1: {}, 2: {}}            # tag -> result, written by the receiver threads
        self.ack_event = threading.Event()
        self.reset()

    def reset(self):
        with self.lock:
            self.phase, self.helper, self.finder = WATCH, None, None
            self.people, self.aid, self.notes = [], None, {}
            self.waits_since = {1: None, 2: None}
            self.last_extend = {1: 0.0, 2: 0.0}
            self.no_more_hold = False
            self.base_kits, self.seen_deliver, self.deadline = 0, False, 0.0
            self.why, self.go_sent, self.said_nobody = "", False, False

    # -------------------------------------------------------------- input
    def note_ack(self, did: int, tag: int, result: int):
        self.acks[did][int(tag)] = int(result)
        self.ack_event.set()

    def note_status(self, did: int, aid: int, what: str, count: int):
        """'SH <assignment> OK <n>' / 'SH <assignment> FAIL' / 'SH <assignment> NO' from the Jetson."""
        self.notes[(did, aid)] = (what, count)

    # -------------------------------------------------------------- state
    def busy(self) -> bool:
        return self.phase in (SENDING, STARTING, HELPING)

    def _finish(self, why: str):
        with self.lock:
            if self.phase == DONE:
                return
            self.phase, self.why = DONE, why
        self.hub.event_cb("SHARE", why)
        self.hub.logger.log_command("KIT_SHARE", self.helper or 0, "DONE", why)

    def cancel(self, why: str):
        """ABORT. Before anything was shared it only stops the thought; nothing is sent."""
        with self.lock:
            active = self.phase != DONE
            self.phase, self.why = DONE, why
        if active:
            self.hub.event_cb("SHARE", f"{'stopped' if self.helper else 'no sharing'}: {why}")

    def _trouble(self, s) -> str:
        """Why sharing must not go on, or ''. A drone that landed normally is no trouble."""
        for did in (1, 2):
            d = s[did]
            if d["abort_triggered"]:
                return "ABORT"
            if d["armed"] is not False:
                if d["mode"] is not None and d["mode"] != "AUTO":
                    return f"Drone {did} is in {d['mode']}"
                if d["raw_state"] == "STOPPED":
                    return f"Drone {did} stands down"
        return ""

    def _kits_left(self, d, rows, did) -> int:
        """Kits this drone will have left after its own people, as far as known now."""
        own = [r for r in rows if r["drone_id"] == did]
        if d["raw_state"] == "SEARCH":
            return KITS - min(KITS, len(own))
        planned = sum(1 for r in own if r["status"] in ("ASSIGNED", "DELIVERED"))
        return KITS - max(planned, d["kits_dropped"] or 0)

    def _allowed(self, s, helper):
        hub, home = self.hub, self.hub.pads.get(helper)
        start = hub.pad_wait_points.get(helper)
        if home is None or start is None:
            return None
        fr = nc.LocalFrame(*home)
        # On its way to the wait point the helper may start from where it is now
        d = s[helper]
        now_at = [fr.ne(d["lat"], d["lon"])] if d["raw_state"] == "PAD_WAIT" and d["lat"] is not None else []
        rally = hub.check_states[2].rally_point
        other = hub.pad_wait_points.get(3 - helper)
        args = dict(nfz=[[fr.ne(*p) for p in z] for z in self.nfz], rally=fr.ne(*rally[:2]) if rally else None,
                    d1_helps=helper == 1, waiting=fr.ne(*other) if other and helper == 1 else None)
        return fr, fr.ne(*start), lambda picked, r: way_ok(
            fr.ne(*start), (0.0, 0.0), now_at + [fr.ne(q["lat"], q["lon"]) for q in picked + [r]], **args)

    def _pick(self, s, rows, helper, now_wall=None) -> list:
        kits = self._kits_left(s[helper], rows, helper)
        geo = self._allowed(s, helper)
        if kits <= 0 or geo is None:
            return []
        fr, start, allowed = geo
        people = pick_extras(rows, 3 - helper, kits, allowed)
        while people and not self._fits(s, helper, fr, start, people, now_wall or time.time()):
            people.pop()
        return people

    def _fits(self, s, helper, fr, start, people, now) -> bool:
        """Time for the helper and, if Drone 1 helps, for Drone 2 that holds and lands after it."""
        need = trip_seconds(start, (0.0, 0.0), [fr.ne(p["lat"], p["lon"]) for p in people], self.alts[helper])
        up = [s[d]["took_off_at"] for d in (1, 2) if s[d]["took_off_at"]]
        if not up:
            return False
        if s[helper]["lat"] is not None and s[helper]["raw_state"] == "PAD_WAIT":
            need += math.dist(fr.ne(s[helper]["lat"], s[helper]["lon"]), start) / SPEED_MPS
        first, end = min(up), now + 15 + need
        if helper == 1:
            d2 = s[2]
            if end - (d2["took_off_at"] or first) > HOLD_LIMIT_S:
                return False
            batt, flown = d2["battery_pct"], max(1.0, now - (d2["took_off_at"] or first))
            if batt is None or batt - (100 - batt) / flown * (end - now) < MIN_BATTERY_PCT:
                return False
            end += nc.delivery_seconds(start, (0.0, 0.0), [], self.alts[2], DROP_ALT_M, SPEED_MPS)
        return end - first <= MISSION_LIMIT_S

    def _data_complete(self, d, rows, did, now) -> bool:
        """The finder's list has arrived: every person, with certainty for those without a kit."""
        own = [r for r in rows if r["drone_id"] == did]
        return len(own) >= (d["reported_surv_count"] or 0) and all(
            r["remote_id"] is not None and (r["status"] != "FOUND" or r.get("sure") is not None) for r in own)

    # -------------------------------------------------------------- called every 0.5 s while a drone waits
    def tick(self) -> set:
        """Drones that must NOT get their landing clearance now."""
        hub = self.hub
        if self.phase == DONE:
            return set()
        if not (hub.is_proven_sim(1) and hub.is_proven_sim(2)):
            return set()
        s = {d: hub.drones[d].snapshot() for d in (1, 2)}
        # "pad wait pt set" before take-off also leads here, with Drone 1 still in GUIDED: that is no trouble
        if self.phase == WATCH and not any(s[d]["raw_state"] == "PAD_WAIT" for d in (1, 2)):
            return set()
        trouble = self._trouble(s)
        if trouble:
            self.cancel(trouble)
            return set()
        now, rows = time.monotonic(), hub.survivors.snapshot()
        for d in (1, 2):
            if s[d]["raw_state"] == "PAD_WAIT":
                self.waits_since[d] = self.waits_since[d] or now
            else:
                self.waits_since[d] = None
        if self.phase in (SENDING, STARTING):
            return self._starting(s, now)
        if self.phase == HELPING:
            return self._helping(s)
        return self._watch(s, rows, now)

    def _watch(self, s, rows, now) -> set:
        # The status message carries the number found, also when single people have not arrived yet
        count = {d: max(sum(1 for r in rows if r["drone_id"] == d), s[d]["reported_surv_count"] or 0) for d in (1, 2)}
        finder = next((d for d in (1, 2) if count[d] > KITS and count[3 - d] < KITS), None)
        if finder is None:
            return set()
        helper = 3 - finder
        h, f = s[helper], s[finder]
        if h["armed"] is not True or not h["link_ok"] or h["raw_state"] not in ("SEARCH", "DELIVER", "PAD_WAIT") \
                or self._kits_left(h, rows, helper) <= 0:
            return set()
        if f["armed"] is not False and not f["link_ok"]:
            return set()
        f_ready = f["raw_state"] == "PAD_WAIT" or f["armed"] is False
        settled = max([self.waits_since[d] or now for d in (1, 2) if s[d]["armed"]] or [now])
        complete = f_ready and self._data_complete(f, rows, finder, now)
        if complete and not self._pick(s, rows, helper):
            if not self.said_nobody:                           # nobody can be helped: land as always
                self.said_nobody = True
                self.hub.event_cb("SHARE", f"Drone {helper} has kits left, but no time or no safe way to more people")
            return set()
        if s[1]["raw_state"] == "PAD_WAIT" and s[2]["raw_state"] != "PAD_WAIT":
            # Drone 1 holds until Drone 2 has dropped its own kits and stays at travel height
            return {1} if self._extend_d1(s[1], now) else set()
        if finder == 1 and f["armed"] is not False:
            return set()                                       # Drone 1 lands first, Drone 2 holds as always
        if h["raw_state"] != "PAD_WAIT" or not f_ready:
            return set()
        d = self.hub.drones[helper]
        fresh = d.last_status_time is not None and d.last_status_time > (self.waits_since[helper] or now)
        if not (complete and fresh):
            if now - settled < SETTLE_S:
                return {helper}
            if not fresh:
                self._finish("no sharing: Drone %d does not report its kits" % helper)
                return set()
        if h["rel_alt_m"] is None or h["rel_alt_m"] < self.alts[helper] - 2.0:
            self._finish(f"no sharing: Drone {helper} left its wait point")
            return set()
        people = self._pick(s, rows, helper)
        if not people:
            self._finish("no sharing: no certainty received, or nobody can be reached safely in time")
            return set()
        with self.lock:
            if self.phase != WATCH:
                return set()
            self.phase, self.helper, self.finder, self.people = SENDING, helper, finder, people
            self.base_kits = h["kits_dropped"] or 0
            self.aid = int(time.time()) % 10_000_000
        names = ", ".join(p["label"] for p in people)
        self.hub.event_cb("SHARE", f"Drone {helper} has {KITS - self.base_kits} kits left and gets {names}")
        self.hub.logger.log_command("KIT_SHARE", helper, "ASSIGN", f"#{self.aid} {names}")
        threading.Thread(target=self._send, args=(helper, people, self.aid), daemon=True, name="KitShare").start()
        return {helper}

    def _extend_d1(self, d1, now) -> bool:
        """Keeps Drone 1 at its wait point. False: it cannot hold longer and lands as always."""
        if self.no_more_hold:
            return False
        up = time.time() - d1["took_off_at"] if d1["took_off_at"] else 0.0
        if (d1["battery_pct"] is not None and d1["battery_pct"] < MIN_BATTERY_PCT) or up >= HOLD_LIMIT_S:
            self.no_more_hold = True
            self.hub.event_cb("SHARE", "Drone 1 cannot hold longer (battery or time)")
            return False
        if now - self.waits_since[1] >= EXTEND_AFTER_S and now - self.last_extend[1] >= EXTEND_EVERY_S:
            res = self._extend(1)
            if res is not None and res != 0:
                self.no_more_hold = True
                return False
            if res is None:
                self.last_extend[1] = now - EXTEND_EVERY_S + 5.0          # not heard: again in 5 s
        return True

    def _extend(self, did):
        hub = self.hub
        hub.clear_acks(did, hub.CMD_EXTEND)
        self.last_extend[did] = time.monotonic()
        res = None
        if hub.send_command_int(did, hub.CMD_EXTEND, p1=1.0, target_comp=cc.MAV_COMP_ONBOARD_COMPUTER):
            res = hub.wait_ack(did, hub.CMD_EXTEND, 3.0)
        hub.logger.log_command("PAD_WAIT_EXTEND", did, "ACCEPTED" if res == 0 else "NO_ACK" if res is None else "DENIED",
                               "kit sharing")
        return res

    # -------------------------------------------------------------- sending
    def _still_ok(self, helper) -> bool:
        s = {d: self.hub.drones[d].snapshot() for d in (1, 2)}
        return (self.hub.running and self.phase == SENDING and not self._trouble(s) and s[helper]["link_ok"]
                and s[helper]["armed"] is True and (s[3 - helper]["armed"] is False or s[3 - helper]["link_ok"]))

    def _ask(self, helper, tag, tries, **kw):
        """Repeats one message until its own acknowledgement arrives. None: no answer; False: must stop."""
        self.acks[helper].pop(tag, None)
        self.go_sent = False
        for _ in range(tries):
            if not self._still_ok(helper):
                return False
            self.hub.send_command_int(helper, self.hub.CMD_SHARE, target_comp=cc.MAV_COMP_ONBOARD_COMPUTER, **kw)
            self.go_sent = True
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                if tag in self.acks[helper]:
                    return self.acks[helper][tag]
                self.ack_event.wait(0.05)
                self.ack_event.clear()
        return None

    def _send(self, helper, people, aid):
        d = self.hub.drones[helper]
        key = nc.share_key(d.session_code, d.flight_num)
        parts = [(p["remote_id"], round(p["lat"] * 1e7), round(p["lon"] * 1e7)) for p in people]
        if self._extend(helper) != 0:
            return self._finish(f"no sharing: Drone {helper} did not confirm a longer hold")
        for _ in range(3):
            for i, (sid, x, y) in enumerate(parts, 1):
                res = self._ask(helper, aid * 10 + i, 6, p1=i, p2=len(parts), p3=aid, p4=sid, x=x, y=y, z=key)
                if res is False or res != 0:
                    return self._finish(f"no sharing: assignment not confirmed by Drone {helper}"
                                        if res is None or res is False else f"no sharing: Drone {helper} refused it")
            res = self._ask(helper, aid * 10, 8, p1=0, p2=len(parts), p3=aid, x=nc.share_checksum(parts), z=key)
            if res == 1:                                       # a part is missing there: all once more
                continue
            if res is False and (self.phase != SENDING or not self.go_sent):
                return self._finish("no sharing: stopped before the assignment was complete")
            if res is False:
                res = None                                     # link lost after "go" was sent
            if res not in (0, None):
                return self._finish(f"no sharing: Drone {helper} says it is not safe")
            # No answer to "go" can also mean that the ANSWER was lost: watch what the drone does
            with self.lock:
                if self.phase == SENDING:
                    self.phase, self.deadline = STARTING, time.monotonic() + START_WAIT_S
            self.hub.logger.log_command("KIT_SHARE", helper, "CONFIRMED" if res == 0 else "GO_NO_ANSWER", f"#{aid}")
            return None
        return self._finish("no sharing: assignment did not arrive complete")

    # -------------------------------------------------------------- while the helper works
    def _starting(self, s, now) -> set:
        helper = self.helper
        note = self.notes.get((helper, self.aid))
        if note and note[0] in ("FAIL", "NO"):
            self._finish(f"no sharing: Drone {helper} could not use the assignment")
            return set()
        if note or s[helper]["raw_state"] == "DELIVER":
            with self.lock:
                if self.phase not in (SENDING, STARTING):
                    return set()
                self.phase = HELPING
            self.hub.share_started(helper)
            n = note[1] if note else len(self.people)
            self.hub.event_cb("SHARE", f"Drone {helper} flies {n} shared kit{'s' if n != 1 else ''}")
            return {1, 2}
        if self.phase == STARTING and now > self.deadline:
            self._finish(f"no sharing: Drone {helper} did not start")
            return set()
        return {1, 2}

    def _helping(self, s) -> set:
        h = s[self.helper]
        self.seen_deliver = self.seen_deliver or h["raw_state"] == "DELIVER"
        note = self.notes.get((self.helper, self.aid))
        all_dropped = note and note[0] == "OK" and (h["kits_dropped"] or 0) >= self.base_kits + note[1]
        if h["armed"] is False or (h["raw_state"] in ("PAD_WAIT", "LANDING") and (self.seen_deliver or all_dropped)):
            self._finish(f"Drone {self.helper} finished its shared kits")
            return set()
        return {1, 2}
