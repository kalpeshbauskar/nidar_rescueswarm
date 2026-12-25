#!/usr/bin/env python3
"""Kit sharing. Two copies of the real onboard_mission.Onboard and the real landing coordinator of the GCS run
together. Only the Pixhawks are fake: they fly one mission item after the other, 10 times faster. No ports, no radio."""
import collections
import concurrent.futures
import math
import os
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, "nidar_ardupilot")]
import control_centre as cc
import nidar_core as nc
import onboard_mission as om
from gcs import drone_hub as dh
from gcs import kit_share as ks

M = om.M
LAT0, LON0 = -35.3625433, 149.1652370
FR = nc.LocalFrame(LAT0, LON0)
FENCE = [(-40, -160), (-40, 160), (240, 160), (240, -160)]
HOMES = {1: (0.0, 0.0), 2: (0.0, 3.2)}
WAITS = {1: (0.0, 30.0), 2: (0.0, -28.0)}
RALLY = (-25.0, -40.0)
ALT = {1: 25.0, 2: 32.0}
SCALE = 10.0
ITEM_S = 0.12


# ------------------------------------------------------------------ fake Pixhawk
class Pix:
    """Mission storage and a pilotless walk through it. Everything the Jetson sends arrives here."""

    def __init__(self, rig, did, pos):
        self.rig, self.did, self.q = rig, did, collections.deque()
        self.target_system, self.target_component = did, 1
        self.mav = self
        self.srcSystem = did
        self.mission, self.incoming, self.want = [], None, 0
        self.seq, self.mode, self.armed, self.pos, self.alt = 1, 3, True, pos, ALT[did]
        self.since, self.servos, self.low, self.landed_by = time.time(), [], False, None
        self.fail_upload, self.land_s = False, 0.8

    def put(self, kind, **kw):
        self.q.append(NS(get_type=lambda: kind, get_srcSystem=lambda: self.did, get_srcComponent=lambda: 1, **kw))

    # what the Jetson sends
    def statustext_send(self, sev, text):
        assert len(text) <= 50, text
        self.rig.from_jetson(self.did, text.decode())

    def command_ack_send(self, cmd, result, progress=0, param2=0, *a):
        self.rig.ack(self.did, cmd, result, param2)

    def heartbeat_send(self, *a):
        pass

    command_long_send = heartbeat_send

    def mission_count_send(self, sysid, comp, n, kind):
        self.incoming, self.want = [None] * n, n
        self.put("MISSION_REQUEST_INT", seq=0)

    def mission_item_int_send(self, sysid, comp, seq, frame, cmd, cur, auto, p1, p2, p3, p4, x, y, z, kind):
        self.incoming[seq] = NS(command=cmd, frame=frame, param1=p1, param2=p2, param3=p3, param4=p4, x=x, y=y, z=z)
        if seq + 1 < self.want:
            self.put("MISSION_REQUEST_INT", seq=seq + 1)
        else:
            if self.fail_upload:
                self.put("MISSION_ACK", type=1)
                return
            self.mission, self.since = self.incoming, time.time()        # a changed mission restarts the item
            self.put("MISSION_ACK", type=0)

    def mission_request_list_send(self, *a):
        self.put("MISSION_COUNT", count=len(self.mission), mission_type=0)

    def mission_request_int_send(self, sysid, comp, seq, kind=0):
        self.put("MISSION_ITEM_INT", seq=seq, mission_type=0, **vars(self.mission[seq]))

    def mission_ack_send(self, *a):
        pass

    def mission_set_current_send(self, sysid, comp, seq):
        if self.mode == 3 and self.armed:
            self.seq, self.since = seq, time.time()
        self.put("MISSION_CURRENT", seq=self.seq)

    # the flight
    def fly(self):
        now = time.time()
        if not self.armed or not self.mission:
            return
        if self.mode != 3:                                    # RTL, or a pilot
            self.low = self.mode == 6 and now - self.since > 0.5
            if self.mode == 6 and now - self.since > 1.0:
                self.armed, self.landed_by, self.low = False, "RTL", False
            return
        it = self.mission[self.seq]
        need = {om.WAYPOINT: max(ITEM_S, it.param1 / SCALE if it.param1 > 10 else 0), om.LAND: self.land_s}.get(it.command, ITEM_S)
        if it.command == om.WAYPOINT:
            self.pos = FR.ne(it.x / 1e7, it.y / 1e7)
            self.alt = it.z
        self.low = it.command == om.LAND or self.alt < ALT[self.did] - 1
        if it.command == om.SERVO and (not self.servos or self.servos[-1][0] != self.seq):
            self.servos.append((self.seq, int(it.param1), self.pos))
        if self.seq == 1 or now - self.since < need:          # item 1 ends the search: the Jetson jumps from here
            return
        if it.command == om.RTL:                              # inside a mission the mode stays AUTO
            self.alt = max(0.0, self.alt - 0.2)
            self.low = self.alt < ALT[self.did] - 1
            if self.alt == 0.0:
                self.armed, self.landed_by, self.low = False, "RTL", False
        elif it.command == om.LAND:
            self.armed, self.landed_by, self.low = False, "PAD", False
        else:
            self.seq, self.since = self.seq + 1, now

    def recv_match(self, blocking=False, timeout=0):
        self.fly()
        if self.rig.inbox[self.did]:
            return self.rig.inbox[self.did].popleft()
        if not self.q:
            time.sleep(0.004)
            now = time.time()
            if now - getattr(self, "told", 0) > 0.04:
                self.told = now
                lat, lon = FR.ll(*self.pos)
                self.put("HEARTBEAT", autopilot=M.MAV_AUTOPILOT_ARDUPILOTMEGA, custom_mode=self.mode,
                         base_mode=M.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
                self.put("MISSION_CURRENT", seq=self.seq)
                self.put("GLOBAL_POSITION_INT", lat=round(lat * 1e7), lon=round(lon * 1e7), relative_alt=self.alt * 1000)
                self.put("ATTITUDE", roll=0.0, pitch=0.0, yaw=0.0)
        return self.q.popleft() if self.q else None


class Jetson(om.Onboard):
    def __init__(self, rig, did, people, share, battery=80, search_s=0.0):
        a = om.options().parse_args(["--allow-delivery"] + (["--share-kits"] if share else []))
        self.pix = Pix(rig, did, (100.0, 40.0 if did == 1 else -40.0))
        real, om.mavutil.mavlink_connection = om.mavutil.mavlink_connection, lambda *x, **k: self.pix
        try:
            super().__init__(a, tempfile.mkdtemp(prefix="share_"))
        finally:
            om.mavutil.mavlink_connection = real
        self.m, self.sysid_known, self.bays_ok, self.battery = self.pix, True, True, battery
        self.search_end = time.time() + search_s
        self.home = FR.ll(*HOMES[did])
        self.took_off_at, self.flight_num, self.armed, self.mode = time.time() - 600, 1, True, 3
        self.assigned_wait_ll = FR.ll(*WAITS[did])
        raw = [NS(command=om.WAYPOINT, frame=3, param1=0, param2=0, param3=0, param4=0,
                  x=round(FR.ll(*self.pix.pos)[0] * 1e7), y=round(FR.ll(*self.pix.pos)[1] * 1e7), z=ALT[did])]
        self.plan = dict(frame=FR, fence=FENCE, path=[self.pix.pos, self.pix.pos], half=1e6, alt=ALT[did],
                         handover=1, raw=raw, wp_count=1, csum="00000000")
        self.pix.mission = [NS(command=om.WAYPOINT, param1=0, x=0, y=0, z=0)] + raw
        self.tracker = om.SurvivorTracker(5, 4)
        for n, e, sure in people:
            for t in range(4):
                self.tracker.add(n, e, sure, 0.0, t + n)
        self.state = "SEARCH" if share != "restarted" else "STOPPED"

    def say(self, text, sev=6):
        self.log = getattr(self, "log", []) + [text]
        super().say(text, sev)

    def handover(self):
        if time.time() >= self.search_end:
            super().handover()

    def load_plan(self):
        return False


# ------------------------------------------------------------------ both drones and the GCS
class Rig:
    def __init__(self, p1, p2, share=True, gcs_share=True, **kw):
        ks.EXTEND_AFTER_S, ks.EXTEND_EVERY_S, ks.SETTLE_S, ks.START_WAIT_S = 80 / SCALE, 60 / SCALE, 10.0, 10.0
        dh.PAD_HOLD_EXTEND_AFTER_S, dh.PAD_HOLD_EXTEND_EVERY_S = 80 / SCALE, 60 / SCALE
        om.SHARE_HOLD_MAX_S = 100 / SCALE
        self.events, self.sent, self.drop, self.texts = [], [], lambda did, up, what: False, []
        self.low_together, self.share_low_together = 0, 0
        lg = cc.SessionLogger(tempfile.mkdtemp(), {})
        self.hub = h = dh.SharedDroneHub({1: "", 2: ""}, lg, lambda a, b: self.events.append(f"{a}: {b}"),
                                         lambda *a: None, auto_connect=False)
        h.running, h.is_proven_sim, h.send_command_int = True, lambda d: True, self.send
        h.pads = {d: FR.ll(*HOMES[d]) for d in HOMES}
        h.pad_wait_points = {d: FR.ll(*WAITS[d]) for d in WAITS}
        h.check_states[2].rally_point = (*FR.ll(*RALLY), 20.0)
        if gcs_share:
            h.kit_share = ks.KitShare(h)
        self.link = {1: True, 2: True}
        self.inbox = {1: collections.deque(), 2: collections.deque()}
        self.jet = {}
        for d, p in ((1, p1), (2, p2)):
            self.jet[d] = Jetson(self, d, p, share, battery=kw.get(f"battery{d}", 85), search_s=kw.get(f"search{d}", 0.0))
        for d in (1, 2):
            self.mirror(d)
            for k in self.jet[d].tracker.confirmed():                # already heard during the search
                j = self.jet[d]
                self.from_jetson(d, "NIDAR SR %d r%s-1 %.6f %.6f FOUND" % (k["id"], j.session_code, *FR.ll(k["n"], k["e"])))
        self.stop, self.crash = False, None

    def mirror(self, did):
        """What the GCS knows from the Pixhawk's own messages."""
        d, pix = self.hub.drones[did], self.jet[did].pix
        if not self.link[did]:
            return
        was = d.armed
        with d.lock:
            d.armed, d.mode = pix.armed, {3: "AUTO", 5: "LOITER", 6: "RTL"}[pix.mode]
            d.last_heartbeat, d.battery_pct = time.monotonic(), self.jet[did].battery
            d.took_off_at = d.took_off_at or time.time() - 600
            d.rel_alt_m, d.climb_rate, d.speed_h = pix.alt, 0.0, 5.0
            d.lat, d.lon = FR.ll(*pix.pos)
            if was and not d.armed:
                d.raw_state = "LANDED"
        self.hub.ctrl[did].mode = d.mode
        if was and not pix.armed:
            self.hub._on_drone_disarmed(did)

    def from_jetson(self, did, text):
        self.texts.append((did, text))
        if self.link[did] and not self.drop(did, True, text):
            cc.handle_nidar_statustext(self.hub.drones[did], self.hub.survivors, self.hub.logger, self.hub.event_cb,
                                       lambda *a: None, text)
            self.hub._mirror_statustext_to_check(did, self.hub.check_states[did], text)

    def send(self, did, cmd, p1=0.0, p2=0.0, p3=0.0, p4=0.0, x=0, y=0, z=0.0, target_comp=191, frame=6):
        import struct
        f32 = lambda v: struct.unpack("f", struct.pack("f", v))[0]                    # as on the radio
        self.sent.append((time.time(), did, cmd, p1))
        if self.link[did] and not self.drop(did, False, (cmd, p1)):
            self.inbox[did].append(NS(command=cmd, param1=f32(p1), param2=f32(p2), param3=f32(p3), param4=f32(p4),
                                      x=int(x), y=int(y), z=f32(z), get_type=lambda: "COMMAND_INT",
                                      get_srcSystem=lambda: 254, get_srcComponent=lambda: 190))
        return True

    def ack(self, did, cmd, result, param2):
        if not self.link[did] or self.drop(did, True, ("ack", cmd, param2)):
            return
        if self.hub.kit_share is not None and cmd == dh.CMD_SHARED_ASSIGN:
            self.hub.kit_share.note_ack(did, param2, result)
        with self.hub._ack_cond[did]:
            self.hub._ack_boxes[did].append((time.monotonic(), cmd, result))
            self.hub._ack_cond[did].notify_all()

    def abort(self):
        for d in (1, 2):
            self.hub.drones[d].abort_triggered = True
            if self.jet[d].pix.armed:
                self.jet[d].pix.mode, self.jet[d].pix.since = 6, time.time()

    def run(self, seconds=60, when=None):
        """Until both are on the ground. when(rig) is called all the time and may do things."""
        def jetson(j):
            try:
                while not self.stop:
                    j.step()
            except Exception:
                import traceback
                self.crash = traceback.format_exc()
        threads = [threading.Thread(target=jetson, args=(j,), daemon=True) for j in self.jet.values()]
        [t.start() for t in threads]
        end, down = time.time() + seconds, None
        while time.time() < end and self.crash is None and (down is None or time.time() - down < 4.0):       # 4 s more: repeated messages
            for d in (1, 2):
                self.mirror(d)
            a, b = self.jet[1].pix, self.jet[2].pix
            if a.low and b.low:
                self.low_together += 1
                if self.sharing_began():
                    self.share_low_together += 1
            if when:
                when(self)
            if down is None and not a.armed and not b.armed:
                down = time.time()
            time.sleep(0.01)
        self.stop = True
        [t.join(3) for t in threads]
        self.hub.running = False
        assert self.crash is None, self.crash
        assert down, ("not landed", self.state())
        return self

    def sharing_began(self):
        return any(t.startswith(("NIDAR helping", "NIDAR pad cleared")) for _, t in self.texts)

    def state(self):
        return {d: (j.state, j.pix.seq, j.pix.mode, j.pix.armed) for d, j in self.jet.items()}, self.events[-12:]

    def kits(self, did):
        """Outputs that opened, in order. Never the same one twice."""
        out = [s[1] for s in self.jet[did].pix.servos]
        assert len(out) == len(set(out)), out
        return out

    def report(self):
        rows, ev = self.hub.survivors.snapshot(), self.hub.survivors.kits_snapshot()
        got = {d: cc.reconcile_kits(d, self.hub.drones[d].snapshot(), rows, ev) for d in (1, 2)}
        return rows, got


def spots(did, n, sure=0.8):
    """n people in one half, 15 m apart; the last ones are the least certain."""
    side = 1 if did == 1 else -1
    return [(60.0 + 15 * i, side * 60.0, sure - 0.03 * i) for i in range(n)]


# ------------------------------------------------------------------ flights
def flight_3_7():
    """Drone 1 helps: 2 shared kits; Drone 2 holds until Drone 1 is disarmed."""
    r = Rig(spots(1, 3), spots(2, 7)).run()
    assert (len(r.kits(1)), len(r.kits(2))) == (5, 5), r.state()
    rows, got = r.report()
    assert sum(x["status"] == "DELIVERED" for x in rows) == 10 and len(rows) == 10, rows
    assert {x["label"] for x in rows if x.get("served_by") == 1} == {"D2-S6", "D2-S7"}, rows
    assert (got[1][0], got[2][0], len(got[1][1]), len(got[2][1])) == (5, 5, 5, 5), got
    assert r.share_low_together == 0
    first = [d for _, d, cmd, _ in r.sent if cmd == dh.CMD_PAD_CLEAR]
    assert first[0] == 1 and first[-1] == 2 and [r.jet[d].pix.landed_by for d in (1, 2)] == ["PAD", "PAD"], first
    assert {8 + 1 + nc.DROP_ORDER[i] for i in range(5)} == set(r.kits(1))
    from gcs.report_page import build_report_data
    rep, text = build_report_data(*(r.hub.drones[d].snapshot() for d in (1, 2)), rows, r.hub.survivors.kits_snapshot(), time.time())
    assert rep["total_kits_dropped"] == 10 and rep["people_found"] == 10 and "D2, kit from D1" in text, text


def flight_7_3():
    """Drone 2 helps, only after Drone 1 is disarmed, and lands on the pad after a second hold."""
    seen = []
    def when(r):
        if r.jet[2].share_served and not seen:
            seen.append(r.jet[1].pix.armed)
    r = Rig(spots(1, 7), spots(2, 3)).run(when=when)
    assert (len(r.kits(1)), len(r.kits(2))) == (5, 5) and seen == [False], (r.state(), seen)
    rows, _ = r.report()
    assert {x["label"] for x in rows if x.get("served_by") == 2} == {"D1-S6", "D1-S7"}, rows
    assert r.share_low_together == 0 and r.jet[2].pix.landed_by == "PAD"


def flight_slow_other():
    """Drone 1 has kits left and is ready long before Drone 2: its 120 s hold is extended until it can help."""
    r = Rig(spots(1, 3), spots(2, 7), search2=18.0).run()
    assert r.jet[1].wait_extended_count >= 2 and (len(r.kits(1)), len(r.kits(2))) == (5, 5), (r.state(), r.jet[1].log)


def without_option(share, gcs_share):
    """Without the option on either side nothing new is sent and nobody helps."""
    r = Rig(spots(1, 3), spots(2, 7), share=share, gcs_share=gcs_share).run()
    assert (len(r.kits(1)), len(r.kits(2))) == (3, 5), r.state()
    assert not any(c == dh.CMD_SHARED_ASSIGN for _, _, c, _ in r.sent)
    assert share or not any(t[6:9] in ("SC ", "SK ", "SH ") for _, t in r.texts)
    assert [r.jet[d].pix.landed_by for d in (1, 2)] == ["PAD", "PAD"]


def flight_7_3_disarm_in_between():
    """Drone 1 disarms while a landing decision is being worked out: the old answer must not clear Drone 2."""
    r = Rig(spots(1, 7), spots(2, 3))
    r.jet[1].pix.land_s = 3.0
    h, me = r.hub, []
    tick, real, old_answer = h.kit_share.tick, h._on_drone_disarmed, []
    def slow():
        out = tick()
        if threading.current_thread() in me:                   # worked out in the air, used after the disarm
            end = time.time() + 6
            while h.pad_owner == 1 and time.time() < end:
                time.sleep(0.001)
            old_answer.append(h.pad_owner != 1)
        return out
    def disarmed(did):
        if did == 1:                                           # the pad is released, then the old answer comes first
            with h._pad_lock:
                h._pad_waiters.discard(1)
                h.pad_owner = None
            me[0].join(1.0)
        real(did)
    def when(rig):
        if not me and rig.jet[1].state == "LANDING" and h.pad_owner == 1 and h.drones[1].armed:
            me.append(threading.Thread(target=h._grant_pending_pad, daemon=True))
            me[0].start()
    h.kit_share.tick, h._on_drone_disarmed = slow, disarmed
    r.run(seconds=80, when=when)
    assert old_answer == [True] and (len(r.kits(1)), len(r.kits(2))) == (5, 5), (old_answer, r.state())


def flight_7_3_slow_landing():
    """Drone 1 lands for longer than the 120 s hold: Drone 2 still holds at its height and helps afterwards."""
    r = Rig(spots(1, 7), spots(2, 3))
    r.jet[1].pix.land_s = 14.0
    r.run(seconds=80)
    assert (len(r.kits(1)), len(r.kits(2))) == (5, 5) and r.share_low_together == 0, (r.state(), r.share_low_together)
    assert r.jet[2].pix.landed_by == "PAD"


def flight_left_its_hold():
    """Drone 2 left for its rally spot (radio gone while Drone 1 landed): it is not called back to help."""
    r = Rig(spots(1, 7), spots(2, 3))
    r.jet[1].pix.land_s = 14.0
    def when(rig):
        d1 = rig.jet[1]
        rig.link[2] = d1.state != "LANDING" or not d1.pix.armed
    r.run(seconds=80, when=when)
    assert len(r.kits(2)) == 3 and not any(t.startswith("NIDAR helping") for _, t in r.texts), r.state()


def flight_off():
    without_option(False, False)


def flight_off_gcs():
    without_option(True, False)


def flight_off_jetson():
    without_option(False, True)


def flight_bad_radio():
    """Every message and every answer about sharing is lost at first, and answers come twice: still one drop each."""
    seen = collections.Counter()
    def drop(did, up, what):
        if isinstance(what, tuple):
            key = (did, up, what)
            seen[key] += 1
            if what[0] == dh.CMD_SHARED_ASSIGN or (what[0] == "ack" and what[1] == dh.CMD_SHARED_ASSIGN):
                return seen[key] <= 1
        return False
    r = Rig(spots(1, 3), spots(2, 7))
    r.drop = drop
    r.run()
    gos = [1 for _, _, c, p1 in r.sent if c == dh.CMD_SHARED_ASSIGN and p1 == 0]
    assert len(gos) >= 3 and (len(r.kits(1)), len(r.kits(2))) == (5, 5), (len(gos), r.state())


def flight_link_lost_before():
    """The radio dies before the assignment is complete: no sharing, both land by themselves as always."""
    r = Rig(spots(1, 3), spots(2, 7))
    def drop(did, up, what):
        if what == (dh.CMD_SHARED_ASSIGN, 0):
            r.link[1] = False
        return what == (dh.CMD_SHARED_ASSIGN, 0)
    r.drop = drop
    r.run()
    assert (len(r.kits(1)), len(r.kits(2))) == (3, 5), r.state()
    assert r.jet[1].pix.landed_by == "PAD" and r.jet[2].pix.landed_by in ("PAD", "RTL")


def flight_link_lost_at_go():
    """"Go" arrives but its answer does not: the drone helps, and the GCS sees it when the link is back."""
    r = Rig(spots(1, 3), spots(2, 7))
    def drop(did, up, what):
        if what == (dh.CMD_SHARED_ASSIGN, 0):
            r.back = time.time() + 6.0
        if isinstance(what, tuple) and what[:2] == ("ack", dh.CMD_SHARED_ASSIGN) and what[2] % 10 == 0:
            r.link[1] = False
        return False
    r.drop = drop
    def when(rig):
        if not rig.link[1] and time.time() > rig.back:
            rig.link[1] = True
    r.run(when=when)
    assert (len(r.kits(1)), len(r.kits(2))) == (5, 5) and r.jet[1].pix.landed_by == "PAD", r.state()
    assert sum(1 for x in r.report()[0] if x.get("served_by") == 1) == 2 and not any("no sharing" in e for e in r.events), r.events


def flight_link_lost_while_helping():
    """Confirmed: the helper finishes its shared kits alone, then lands as today."""
    def when(r):
        if r.jet[1].state == "DELIVER" and r.jet[1].base_used == 3:
            r.link[1] = r.link[2] = False
    r = Rig(spots(1, 3), spots(2, 7)).run(when=when)
    assert len(r.kits(1)) == 5 and [r.jet[d].pix.landed_by for d in (1, 2)] == ["PAD", "RTL"], r.state()


def abort_at(cond):
    done = []
    def when(r):
        if not done and cond(r):
            done.append({d: len(j.pix.servos) for d, j in r.jet.items()})
            r.abort()
            r.at = time.time()
    r = Rig(spots(1, 3), spots(2, 7)).run(when=when)
    assert done, "the moment never came"
    assert {d: len(j.pix.servos) for d, j in r.jet.items()} == done[0], "a kit was dropped after ABORT"
    assert all(j.pix.landed_by == "RTL" for j in r.jet.values()), r.state()
    assert not [1 for t, _, c, _ in r.sent if t > r.at + 0.3 and c in (dh.CMD_SHARED_ASSIGN, dh.CMD_PAD_CLEAR)]


def sending(r):
    return r.hub.kit_share.phase == ks.SENDING


def writing(r):
    return r.jet[1].share_busy


def between_shared_kits(r):
    return r.jet[1].state == "DELIVER" and r.jet[1].used == 4


def flight_abort_sending():
    abort_at(sending)


def flight_abort_writing():
    abort_at(writing)


def flight_abort_helping():
    abort_at(between_shared_kits)


def flight_abort_after():
    abort_at(lambda r: r.hub.kit_share.phase == ks.DONE and r.jet[1].used == 5)


def pilot_at(cond):
    """The pilot takes the helper: the GCS and the Jetson send nothing more that moves it."""
    took = []
    def when(r):
        p = r.jet[1].pix
        if not took and cond(r):
            p.mode = 5
            took.append((time.time(), len(p.servos)))
        if took and p.mode == 5 and time.time() - took[0][0] > 2.0:
            p.armed, p.landed_by = False, "PILOT"
    r = Rig(spots(1, 3), spots(2, 7)).run(when=when)
    assert took and len(r.jet[1].pix.servos) == took[0][1] and r.jet[1].pix.landed_by == "PILOT"
    assert not [1 for t, d, c, _ in r.sent if d == 1 and took[0][0] + 0.3 < t < took[0][0] + 2.0], "sent to a flown drone"


def flight_pilot_sending():
    pilot_at(sending)


def flight_pilot_writing():
    pilot_at(writing)


def flight_pilot_helping():
    pilot_at(between_shared_kits)


def flight_upload_fails():
    """The Pixhawk refuses the longer mission: the helper is still in its hold and lands as always."""
    def when(r):
        r.jet[1].pix.fail_upload = r.jet[1].share_busy
    r = Rig(spots(1, 3), spots(2, 7)).run(when=when)
    assert (len(r.kits(1)), len(r.kits(2))) == (3, 5) and [r.jet[d].pix.landed_by for d in (1, 2)] == ["PAD", "PAD"], r.state()


def flight_low_battery():
    """The helper's battery is under its limit: no hold, no sharing."""
    r = Rig(spots(1, 3), spots(2, 7), battery1=46)
    def when(rig):
        if rig.jet[1].state == "PAD_WAIT":
            rig.jet[1].battery = 44
    r.run(when=when)
    assert (len(r.kits(1)), len(r.kits(2))) == (3, 5), r.state()


# ------------------------------------------------------------------ rules one by one
def one_jetson(**kw):
    r = Rig([(60.0, 60.0, .9)], [], **kw)
    j = r.jet[1]
    j.search_end = 0
    end = time.time() + 15
    while j.state != "PAD_WAIT" or j.seq != j.pad_wait_seq:
        j.step()
        assert time.time() < end, j.state
    j.pix.since = time.time() + 60                     # stays in its hold during this test
    acks = []
    j.pix.command_ack_send = lambda cmd, res, prog=0, p2=0, *a: acks.append((p2, res))
    def cmd(part, n, aid, sid=0, p=None, x=0, key=None):
        y = 0
        if p:
            x, y = (round(v * 1e7) for v in FR.ll(*p))
        j._handle_gcs_command(NS(command=om.CMD_SHARED_ASSIGN, param1=part, param2=n, param3=aid, param4=sid, x=x, y=y,
                                 z=nc.share_key(j.session_code, 1) if key is None else key,
                                 get_srcSystem=lambda: 254, get_srcComponent=lambda: 190))
        return acks[-1]
    def full(aid, people):
        for i, (sid, p) in enumerate(people, 1):
            assert cmd(i, len(people), aid, sid, p)[1] == 0
        return cmd(0, len(people), aid, x=nc.share_checksum([(s, *(round(v * 1e7) for v in FR.ll(*p))) for s, p in people]))
    return r, j, cmd, full


def test_jetson_rules():
    r, j, cmd, full = one_jetson()
    assert cmd(1, 1, 7, 6, (60, -60), key=5)[1] == M.MAV_RESULT_DENIED, "another flight"
    assert cmd(1, 5, 7, 6, (60, -60))[1] == M.MAV_RESULT_DENIED, "5 kits asked, 4 left"
    assert cmd(0, 1, 7)[1] == M.MAV_RESULT_TEMPORARILY_REJECTED, "go without its person"
    assert cmd(1, 2, 7, 6, (60, -60))[1] == 0 and cmd(0, 2, 7)[1] == M.MAV_RESULT_TEMPORARILY_REJECTED
    assert full(8, [(6, (239.0, -60.0))])[1] == M.MAV_RESULT_DENIED and "near the fence" in j.log[-1]
    assert full(9, [(6, (62.0, 61.0))])[1] == M.MAV_RESULT_DENIED and "already has a kit" in j.log[-1]
    j.battery = 44
    assert full(10, [(6, (60.0, -60.0))])[1] == M.MAV_RESULT_DENIED and "battery" in j.log[-1]
    j.battery, was, j.took_off_at = 80, j.took_off_at, time.time() - 27 * 60
    assert full(11, [(6, (60.0, -60.0))])[1] == M.MAV_RESULT_DENIED and "time" in j.log[-1]
    j.took_off_at = was
    j.wait_started_at = time.time()
    # one of two is unsafe: the other one is still served
    assert full(12, [(6, (60.0, -60.0)), (7, (239.0, -60.0))]) == (120, 0)
    assert [t["label"] for t in j.share_job[1]] == ["D2-S6"]
    assert full(12, [(6, (60.0, -60.0)), (7, (239.0, -60.0))]) == (120, 0) and len(j.share_results) == 5, "repeat"
    j.step()
    assert j.state == "DELIVER" and j.targets[1]["label"] == "D2-S6"
    items = [i for i in j.items if i["cmd"] == om.SERVO]
    assert [i["p"][0] for i in items] == [9 + nc.DROP_ORDER[1]], "the next unopened bay"
    assert full(12, [(6, (60.0, -60.0))] * 1 + [(7, (239.0, -60.0))])[1] == 0 and j.share_job is None, "repeat while flying"
    assert cmd(1, 1, 13, 7, (80, -60))[1] == M.MAV_RESULT_DENIED, "new one while flying"


def test_restarted_jetson_refuses():
    r = Rig([(60.0, 60.0, .9)], [], share="restarted")
    j, acks = r.jet[1], []
    j.pix.command_ack_send = lambda cmd, res, prog=0, p2=0, *a: acks.append(res)
    j._handle_gcs_command(NS(command=om.CMD_SHARED_ASSIGN, param1=1, param2=1, param3=5, param4=1, x=1, y=1,
                             z=nc.share_key(j.session_code, 1), get_srcSystem=lambda: 254, get_srcComponent=lambda: 190))
    assert acks == [M.MAV_RESULT_DENIED]


def test_off_answers_unsupported():
    r = Rig([(60.0, 60.0, .9)], [], share=False)
    j, acks = r.jet[1], []
    j._reply_gcs_ack = lambda cmd, res, *a: acks.append(res)
    j._handle_gcs_command(NS(command=om.CMD_SHARED_ASSIGN, get_srcSystem=lambda: 254, get_srcComponent=lambda: 190))
    assert acks == [M.MAV_RESULT_UNSUPPORTED]
    assert om.options().parse_args([]).share_kits is False
    from gcs.main import parse_args
    assert parse_args([]).share_kits is False and parse_args(["--share-kits"]).share_kits is True


def row(did, sid, p, status="FOUND", sure=.8, **kw):
    lat, lon = FR.ll(*p)
    return dict(drone_id=did, remote_id=sid, lat=lat, lon=lon, status=status, sure=sure, label=f"D{did}-S{sid}", **kw)


def test_pick():
    own = [row(2, i, (50 + 10 * i, 0), "DELIVERED") for i in range(1, 6)]
    left = [row(2, 6, (150, 0), sure=.5), row(2, 7, (170, 0), sure=.9), row(2, 8, (103, 0), sure=.99),
            row(2, 9, (190, 0), sure=.7), row(2, 10, (173, 0), sure=.6), row(2, 11, (210, 0), sure=None)]
    got = [r["remote_id"] for r in ks.pick_extras(own + left, 2, 5)]
    assert got == [7, 9, 6], got            # 8 is 3 m from a served person, 10 is 3 m from 7, 11 has no certainty
    assert [r["remote_id"] for r in ks.pick_extras(own + left, 2, 1)] == [7]
    assert ks.pick_extras(own + left + [row(1, 1, (171, 0), "ASSIGNED")], 2, 1)[0]["remote_id"] == 9


def test_way():
    home, start = (0, 0), (0, 30)
    assert ks.way_ok(start, home, [(100, -50)], rally=(20, -60), d1_helps=True)
    assert not ks.way_ok(start, home, [(100, -50)], rally=(50, -30), d1_helps=True), "way home over the rally spot"
    assert ks.way_ok(start, home, [(100, -50)], rally=(50, -30), d1_helps=False), "Drone 2 lands there itself"
    zone = [(40, -20), (40, -10), (50, -10), (50, -20)]
    assert not ks.way_ok(start, home, [(100, -35)], nfz=[zone]) and ks.way_ok(start, home, [(100, 40)], nfz=[zone])
    assert not ks.way_ok(start, home, [(100, -35)], d1_helps=True, waiting=(50, 0)), "under the waiting drone"


def test_messages():
    lg, reg = cc.SessionLogger(tempfile.mkdtemp(), {}), cc.SurvivorRegistry()
    d = {i: cc.DroneTelemetry(i) for i in (1, 2)}
    ev = []
    say = lambda i, t: cc.handle_nidar_statustext(d[i], reg, lg, lambda *a: ev.append(a), lambda *a: None, "NIDAR " + t)
    say(2, "SR 6 rab-1 -35.3600000 149.1600000 FOUND")
    say(2, "SC 6 rab-1 0.87")
    assert reg.snapshot()[0]["sure"] == .87
    for _ in range(3):
        say(1, "SK 4 D2-S6 rzz-1")
        say(2, "SR 6 rab-1 -35.3600000 149.1600000 FOUND")
    rows, kits = reg.snapshot(), reg.kits_snapshot()
    assert len(rows) == 1 and rows[0]["status"] == "DELIVERED" and rows[0]["served_by"] == 1 and len(kits) == 1
    assert cc.reconcile_kits(1, {"kits_dropped": 1}, rows, kits)[0] == 1
    assert cc.reconcile_kits(2, {"kits_dropped": 0}, rows, kits) == (0, [])
    # after START of the next flight the old, repeated message must not come back
    with d[1].lock:
        d[1].flight_num = 2
    reg.clear(min_flights={1: 2, 2: 2})
    say(1, "SK 4 D2-S6 rzz-1")
    assert reg.kits_snapshot() == []
    for t in ("SC 99 rzz-999 0.87", "SK 5 D2-S99 rzz-999", "SH 9999999 FAIL"):
        assert len("NIDAR " + t) <= 50
    assert nc.share_key("zz", 999) < 2 ** 24 and 10_000_000 < 2 ** 24, "exact in a MAVLink float"


def test_start_does_not_stop_sharing():
    """'pad wait pt set' before take-off, while Drone 1 is still in GUIDED: sharing must stay possible."""
    for text in ("NIDAR pad wait pt set",):
        r = Rig(spots(1, 7), spots(2, 3))
        h = r.hub
        for d, armed in ((1, True), (2, False)):
            h.drones[d].armed, h.drones[d].mode, h.drones[d].raw_state = armed, "GUIDED", "READY"
        for d in (1, 2):
            h._mirror_statustext_to_check(d, h.check_states[d], text)
        time.sleep(0.6)
        h._grant_pending_pad()
        assert h.kit_share.phase == ks.WATCH, (text, h.kit_share.why)
        # a real problem while a drone waits still stops it, and the GCS says so
        h.drones[2].armed, h.drones[2].mode, h.drones[2].raw_state = True, "AUTO", "PAD_WAIT"
        h.kit_share.tick()
        assert h.kit_share.phase == ks.DONE and any("GUIDED" in e for e in r.events if e.startswith("SHARE")), r.events
        h.running = False


FLIGHTS = [f for n, f in list(globals().items()) if n.startswith("flight_")]
TESTS = [f for n, f in list(globals().items()) if n.startswith("test_")]


def _one(i):
    f = (TESTS + FLIGHTS)[i]
    t, out = time.time(), sys.stdout
    sys.stdout = open(os.devnull, "w")
    try:
        f()
        res = "PASS"
    except BaseException as e:
        import traceback
        res = "FAIL " + traceback.format_exc()[-1800:]
    sys.stdout = out
    return f.__name__, res, time.time() - t


if __name__ == "__main__":
    only = sys.argv[1:]
    todo = [i for i, f in enumerate(TESTS + FLIGHTS) if not only or f.__name__ in only]
    bad = 0
    with concurrent.futures.ProcessPoolExecutor(max_workers=min(10, os.cpu_count() or 4)) as ex:
        for name, res, s in ex.map(_one, todo):
            bad += res != "PASS"
            print(f"{res if res != 'PASS' else 'PASS'}  {name}  {s:.0f}s", flush=True)
    print("ALL KIT SHARING TESTS PASSED" if not bad else f"{bad} FAILED")
    sys.exit(1 if bad else 0)
