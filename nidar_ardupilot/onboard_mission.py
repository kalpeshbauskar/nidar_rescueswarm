#!/usr/bin/env python3
"""NIDAR onboard mission for ArduCopter: runs on the Jetson of each drone.

The Pixhawk flies. This program never arms, never takes off and never steers.
  1. It reads the search plan and the fence that upload_plan.py put on the Pixhawk.
  2. During the search it turns camera detections into map positions.
  3. At the last search point it adds the delivery stops AFTER the search plan's
     own "return home", checks them, and jumps there (only with --allow-delivery).
     Until that jump, the Pixhawk still has a complete plan that returns home.
If the pilot changes the flight mode, it stops for the rest of the flight. If it
crashes, the Pixhawk finishes the search plan and returns home.
"""
import argparse
import bisect
import collections
import csv
import json
import math
import os
import random
import threading
import time

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil
from nidar_core import (LAND, item, LocalFrame, RTL, SERVO, WAYPOINT, SurvivorTracker,
                        delivery_items, delivery_seconds, inside, edge_dist, order_targets,
                        pad_landing_items, path_inside, pixel_to_ground, plan_checksum, seg_dist,
                        share_checksum, share_key)

M = mavutil.mavlink
AUTO = 3                                  # ArduCopter flight mode numbers
CMD_SHARED_ASSIGN = M.MAV_CMD_USER_1      # 31010: drop left-over kits for the other drone (--share-kits)
CMD_RELEASE_SURV = M.MAV_CMD_USER_2       # 31011: reserved for Stage 2
CMD_PAD_CLEAR = M.MAV_CMD_USER_3          # 31012: grant normal-mission pad landing
CMD_SET_PAD_WAIT = M.MAV_CMD_USER_4       # 31013: pre-planned pad wait point (Round 3)
CMD_EXTEND_PAD_WAIT = M.MAV_CMD_USER_5    # 31014: extend PAD_WAIT hold while D1 airborne (Round 4)
DEFAULT_GCS_SYSID = 254
PAD_WAIT_DIST_M = 28.0                    # >= 25 m from pads while waiting to land
# Both drones hold 120 s (> D2's ~58 s full landing time from wait point incl. wind margin)
# D2's timeout hits RTL -> its OWN ABORT rally point (never lands on pad without PAD_CLEAR)
PAD_WAIT_DEFAULT_S = {1: 120, 2: 120}
SHARE_SAME_M = 5.0                        # nobody this close to a served person gets a second kit
SHARE_HOLD_MAX_S = 100.0                  # start helping only while the 120 s hold still has time
_B36 = '0123456789abcdefghijklmnopqrstuvwxyz'


def _new_session_code():
    """Short 2-char random base36 session ID (1296 values) so restarts aren't ignored as old."""
    n = random.SystemRandom().randint(0, 36 * 36 - 1)
    return _B36[n // 36] + _B36[n % 36]


class Onboard:
    def __init__(self, a, log_dir):
        self.a, self.log_dir = a, log_dir
        self.m = mavutil.mavlink_connection(
            a.port, baud=a.baud, source_system=1,
            source_component=M.MAV_COMP_ID_ONBOARD_COMPUTER)
        self.lock = threading.RLock()
        self.att, self.gps = collections.deque(maxlen=600), collections.deque(maxlen=300)
        self.mode = None
        self.params = {}
        self.dirty = self.bays_ok = False
        self.armed = False
        self.seq = -1
        self.battery = -1
        self.home = None
        self.state = 'WAIT_PLAN'
        self.plan = None
        self.tracker = None
        self.box = collections.defaultdict(collections.deque)
        self.took_off_at = None
        self.last_hb = 0
        self.used = 0
        self.targets = []
        self.last_frame = self.told_tilt = self.asked = 0
        self.told_wrong = False
        self.frame_times = collections.deque(maxlen=60)
        self.last_status_tx = self.last_surv_tx = self.last_plan_tx = 0
        self.surv_tx_idx = 0
        self.last_surv_snapshot = []
        self.ever_landed = False
        self.last_elapsed = 0
        self.bays_attempted = False
        # G8: never send anything until autopilot HEARTBEAT reveals our real sysid
        self.sysid_known = False
        self.session_code = _new_session_code()
        self.flight_num = 0
        self.gcs_sysid = getattr(a, 'gcs_sysid', DEFAULT_GCS_SYSID)
        # Pad wait / normal-mission LAND sequence tracking (Item 2)
        self.pad_wait_seq = None
        self.pad_land_seq = None
        self.pad_cleared = False
        self.wait_started_at = None
        self.wait_extended_count = 0
        self.assigned_wait_ll = None              # Round 3: pre-planned wait point from GCS
        self._reset_share()

    def _reset_share(self):
        self.base_used = 0            # kits dropped before the delivery list that is flown now
        self.whole = None             # the mission on the Pixhawk, to add shared people behind it
        self.wait_ll = None
        self.last_sure = {}
        self.share_parts = None       # assignment that is still arriving
        self.share_results = {}       # assignment number -> answer to its "go"; a repeat gets the same answer
        self.share_job = None         # checked people, started by step()
        self.share_busy = False
        self.share_note = None        # repeated: what became of the assignment
        self.share_served = []        # repeated: 'SK 4 D2-S6 r7k-1'
        self.last_sure_tx = self.last_share_tx = 0
        self.sure_tx_idx = self.share_tx_idx = 0

    # ---------------------------------------------------------- messages
    def say(self, text, sev=M.MAV_SEVERITY_INFO):
        print(time.strftime('%H:%M:%S'), text, flush=True)
        with open(os.path.join(self.log_dir, 'events.txt'), 'a') as f:
            f.write(f'{time.time():.2f} {text}\n')
        if not self.sysid_known:
            return
        with self.lock:
            self.m.mav.statustext_send(sev, ('NIDAR ' + text)[:50].encode())

    def pump(self, seconds=0.05):
        """Reads everything the Pixhawk sent. The only place that receives."""
        end = time.time() + seconds
        while True:
            if self.sysid_known and time.time() - self.last_hb > 1:
                self.last_hb = time.time()
                with self.lock:
                    self.m.mav.heartbeat_send(M.MAV_TYPE_ONBOARD_CONTROLLER,
                                              M.MAV_AUTOPILOT_INVALID, 0, 0,
                                              M.MAV_STATE_ACTIVE)
            msg = self.m.recv_match(blocking=True, timeout=max(0.002, end - time.time()))
            if msg is not None:
                self.handle(msg)
            if time.time() >= end:
                return

    def _reply_gcs_ack(self, cmd, result, target_sys, target_comp):
        if not self.sysid_known:
            return
        with self.lock:
            self.m.mav.command_ack_send(cmd, result, 0, 0, target_sys, target_comp)

    def _handle_gcs_command(self, msg):
        """Accept ONLY the new NIDAR user commands from the ground station sysid."""
        cmd = int(msg.command)
        src_sys = msg.get_srcSystem()
        src_comp = msg.get_srcComponent()
        if cmd in (CMD_PAD_CLEAR, CMD_EXTEND_PAD_WAIT) and getattr(self, 'share_busy', False):
            # A shared delivery is being written to the Pixhawk: no jump in between
            self._reply_gcs_ack(cmd, M.MAV_RESULT_TEMPORARILY_REJECTED, src_sys, src_comp)
        elif cmd == CMD_PAD_CLEAR:
            if self.pad_land_seq is not None and self.state == 'PAD_WAIT' and self.mode == AUTO:
                self.pad_cleared = True
                ok = self.jump(self.pad_land_seq)
                self._reply_gcs_ack(cmd, M.MAV_RESULT_ACCEPTED if ok else M.MAV_RESULT_TEMPORARILY_REJECTED,
                                    src_sys, src_comp)
                if ok:
                    self.state = 'LANDING'
                    self.say('pad cleared, landing')
            elif self.pad_land_seq is not None and self.state in ('DELIVER', 'RETURNING'):
                # Remember clearance so drone lands immediately after finishing drops
                self.pad_cleared = True
                self._reply_gcs_ack(cmd, M.MAV_RESULT_ACCEPTED, src_sys, src_comp)
            else:
                self._reply_gcs_ack(cmd, M.MAV_RESULT_TEMPORARILY_REJECTED, src_sys, src_comp)
        elif cmd == CMD_SET_PAD_WAIT:
            lat, lon = msg.x / 1e7, msg.y / 1e7
            if abs(lat) > 0.001 or abs(lon) > 0.001:
                self.assigned_wait_ll = (lat, lon)
                self._reply_gcs_ack(cmd, M.MAV_RESULT_ACCEPTED, src_sys, src_comp)
                self.say(f'pad wait pt set')
            else:
                self._reply_gcs_ack(cmd, M.MAV_RESULT_DENIED, src_sys, src_comp)
        elif cmd == CMD_EXTEND_PAD_WAIT:
            # Round 4 Item 1: Reset hold timer in-place while link is good & D1 not down,
            # capped by battery reserve and max_minutes. Without link, drone goes to rally spot.
            elapsed = (time.time() - self.took_off_at) if self.took_off_at else 0.0
            batt_ok = (self.battery < 0) or (self.battery >= self.a.min_battery)
            time_ok = elapsed < (self.a.max_minutes * 60.0 - 60.0)
            # Sharing: a drone that already left its hold for the rally spot is not called back up
            left = getattr(self.a, 'share_kits', False) and self.seq != self.pad_wait_seq
            if (self.pad_wait_seq is not None and self.state == 'PAD_WAIT' and not left
                    and self.mode == AUTO and not self.pad_cleared
                    and batt_ok and time_ok):
                ok = self.jump(self.pad_wait_seq)
                self._reply_gcs_ack(
                    cmd, M.MAV_RESULT_ACCEPTED if ok else M.MAV_RESULT_TEMPORARILY_REJECTED,
                    src_sys, src_comp)
                if ok:
                    self.wait_extended_count += 1
                    self.wait_started_at = time.time()
                    self.say(f'pad wait extended #{self.wait_extended_count}')
            else:
                self._reply_gcs_ack(cmd, M.MAV_RESULT_DENIED, src_sys, src_comp)
        elif cmd == CMD_SHARED_ASSIGN and self.a.share_kits:
            tag, result = self._shared_assign(msg)
            with self.lock:
                self.m.mav.command_ack_send(cmd, result, 0, tag, src_sys, src_comp)
        elif cmd in (CMD_SHARED_ASSIGN, CMD_RELEASE_SURV):
            self._reply_gcs_ack(cmd, M.MAV_RESULT_UNSUPPORTED, src_sys, src_comp)

    # ---------------------------------------------------------- sharing kits
    def _shared_assign(self, msg):
        """One part of an assignment. param1: 1..n = a person, 0 = go; param2: n; param3: assignment
        number; param4: survivor number of the other drone; x, y: position (go: checksum in x);
        z: session and flight. Returns (tag for the answer, result). Nothing moves in here."""
        try:
            part, total, aid, sid = (int(v) for v in (msg.param1, msg.param2, msg.param3, msg.param4))
            key = int(msg.z)
        except (ValueError, OverflowError):
            return 0, M.MAV_RESULT_DENIED
        tag = aid * 10 + part
        if not self.sysid_known or key != share_key(self.session_code, self.flight_num) or not 0 <= part <= 9:
            return tag, M.MAV_RESULT_DENIED
        if aid in self.share_results:                 # heard before: same answer, no second drop
            return tag, self.share_results[aid] if part == 0 else M.MAV_RESULT_ACCEPTED
        if (self.state != 'PAD_WAIT' or self.mode != AUTO or self.seq != self.pad_wait_seq or self.pad_cleared
                or self.share_busy or self.share_job or self.whole is None or not self.bays_ok
                or not self.a.allow_delivery or not 1 <= total <= self.a.kits - self.used or part > total):
            return tag, M.MAV_RESULT_DENIED
        if part:
            if self.share_parts is None or self.share_parts['id'] != aid or self.share_parts['n'] != total:
                self.share_parts = dict(id=aid, n=total, people={})
            self.share_parts['people'][part] = (sid, msg.x, msg.y)
            return tag, M.MAV_RESULT_ACCEPTED
        got = self.share_parts
        if got is None or got['id'] != aid or got['n'] != total or len(got['people']) != total:
            return tag, M.MAV_RESULT_TEMPORARILY_REJECTED                      # a part is missing
        people = [got['people'][i] for i in range(1, total + 1)]
        if share_checksum(people) != msg.x:
            return tag, M.MAV_RESULT_TEMPORARILY_REJECTED
        self.share_parts = None
        route = self._choose_shared(people)
        self.share_results[aid] = M.MAV_RESULT_ACCEPTED if route else M.MAV_RESULT_DENIED
        if route:
            self.share_job = (aid, route)
        else:
            self.share_note = f'SH {aid} NO'
        return tag, self.share_results[aid]

    def _choose_shared(self, people):
        """This drone's own check of fence, battery, time and route. Unsafe people are left out one by one.
        people come most certain first; the least certain one is dropped first."""
        if self.battery < self.a.min_battery:
            self.say(f'share: battery {self.battery}% too low')
            return []
        if not self.gps or self.home is None or time.time() - (self.wait_started_at or 0) > SHARE_HOLD_MAX_S:
            self.say('share: hold is nearly over')
            return []
        if self.gps[-1][3] < self.plan['alt'] - 2.0:
            self.say('share: not at travel height')
            return []
        frame, fence, other = self.plan['frame'], self.plan['fence'], 3 - self.m.target_system
        here, home, wait = (frame.ne(*p) for p in (self.gps[-1][1:3], self.home, self.wait_ll))
        ok = []
        for sid, x, y in people:
            p = frame.ne(x / 1e7, y / 1e7)
            label = f'D{other}-S{sid}'
            if not inside(p, fence) or edge_dist(p, fence) < self.a.fence_gap:
                self.say(f'share skip {label}: too near the fence')
            elif any(math.dist(p, (t['n'], t['e'])) < SHARE_SAME_M for t in self.targets + ok):
                self.say(f'share skip {label}: already has a kit')
            else:
                ok.append(dict(n=p[0], e=p[1], label=label))
        while ok:
            route = order_targets(here, ok)
            stops = [here] + [(q['n'], q['e']) for q in route] + [wait, home]
            need = (delivery_seconds(here, wait, route, self.plan['alt'], self.a.drop_alt, self.a.speed)
                    + math.dist(wait, home) / self.a.speed)
            if need > self.a.max_minutes * 60 - (time.time() - self.took_off_at):
                self.say(f"share skip {ok.pop()['label']}: not enough time")
            elif not all(path_inside(p, q, fence, 1) for p, q in zip(stops, stops[1:])):
                self.say(f"share skip {ok.pop()['label']}: route crosses fence")
            else:
                return route
        return []

    def _start_helping(self):
        """Adds the shared people BEHIND the mission that is flown now, so a failure at any point
        leaves the drone in its normal hold with its normal way to land."""
        (aid, route), self.share_job = self.share_job, None
        self.share_note = f'SH {aid} FAIL'
        if self.state != 'PAD_WAIT' or self.mode != AUTO:
            return
        self.share_busy = True
        try:
            is_d2 = (self.m.target_system == 2)
            tail = pad_landing_items(self.plan['frame'], self.wait_ll, self.home, self.plan['alt'],
                                     PAD_WAIT_DEFAULT_S.get(self.m.target_system, 120), use_rtl_on_timeout=is_d2)
            items = delivery_items(self.plan['frame'], route, self.plan['alt'], self.a.drop_alt, self.a.speed,
                                   self.a.first_servo, self.a.open, start_bay=self.used, landing_tail=tail)
            first, whole = len(self.whole), self.whole + items
            good = self.upload(whole) and self.stored(whole)
            if self.mode != AUTO:                    # ABORT, the pilot or a failsafe acted first
                return
            if not (good and self.seq == self.pad_wait_seq and (self.jump(first) or self.seq >= first)):
                if self.mode == AUTO:
                    self.say('shared plan not used', M.MAV_SEVERITY_WARNING)
                    self.upload(self.whole)
                return
            self.whole, self.items, self.first, self.base_used = whole, items, first, self.used
            self.targets = self.targets[:self.used] + route
            self.pad_wait_seq = first + len(items) - len(tail)
            self.pad_land_seq = self.pad_wait_seq + (2 if is_d2 else 1)
            self.pad_cleared = False
            self.state = 'DELIVER'
            self.share_note = f'SH {aid} OK {len(route)}'
            self.say(f'helping with {len(route)} kits')
            self.last_share_tx = 0
        finally:
            self.share_busy = False

    def handle(self, msg):
        k, now = msg.get_type(), time.time()
        src_sys = msg.get_srcSystem()
        src_comp = msg.get_srcComponent()
        # Accept ONLY specific GCS commands from configured GCS sysid
        if src_comp != 1:
            if k == 'COMMAND_INT' and src_sys == self.gcs_sysid and msg.command in (
                    CMD_SHARED_ASSIGN, CMD_RELEASE_SURV, CMD_PAD_CLEAR,
                    CMD_SET_PAD_WAIT, CMD_EXTEND_PAD_WAIT):
                self._handle_gcs_command(msg)
            return
        if k == 'HEARTBEAT':
            if msg.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                if not self.told_wrong:
                    self.told_wrong = True
                    print('STOP: this Pixhawk does not run ArduPilot', flush=True)
                return
            self.m.target_system, self.m.target_component = src_sys, 1
            self.m.mav.srcSystem = src_sys                # same drone, other part
            self.sysid_known = True
            self.mode = msg.custom_mode
            self.armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
        elif k == 'ATTITUDE':
            with self.lock:
                self.att.append((now, msg.roll, msg.pitch, msg.yaw))
        elif k == 'GLOBAL_POSITION_INT':
            with self.lock:
                self.gps.append((now, msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1e3))
        elif k == 'MISSION_CURRENT':
            self.seq = msg.seq
        elif k == 'SYS_STATUS':
            self.battery = msg.battery_remaining
        elif k == 'PARAM_VALUE':
            self.params[msg.param_id] = msg.param_value
        elif k == 'HOME_POSITION':
            self.home = (msg.latitude / 1e7, msg.longitude / 1e7)
        elif k in ('MISSION_COUNT', 'MISSION_ITEM_INT', 'MISSION_REQUEST_INT',
                   'MISSION_REQUEST', 'MISSION_ACK', 'COMMAND_ACK'):
            self.box[k].append(msg)

    def wait(self, kinds, seconds, ok=lambda m: True):
        end = time.time() + seconds
        while time.time() < end:
            for k in kinds:
                while self.box[k]:
                    m = self.box[k].popleft()
                    if ok(m):
                        return m
            self.pump(0.02)
        return None

    def param(self, name):
        self.params.pop(name, None)
        for _ in range(4):
            with self.lock:
                self.m.mav.param_request_read_send(self.m.target_system, 1, name.encode(), -1)
            end = time.time() + 0.7
            while time.time() < end:
                self.pump(0.02)
                if name in self.params:
                    return self.params[name]
        return None

    def ask_for_data(self):
        """Tells ArduPilot which messages to send here, and how often."""
        for msg_id, hz in ((30, 20), (33, 10), (42, 5), (1, 1), (242, 0.5)):
            with self.lock:
                self.m.mav.command_long_send(self.m.target_system, 1,
                                             M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                             msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def command(self, cmd, *p):
        p = list(p) + [0] * (7 - len(p))
        for n in range(4):
            self.box['COMMAND_ACK'].clear()
            with self.lock:
                self.m.mav.command_long_send(self.m.target_system, 1, cmd, n, *p)
            r = self.wait(['COMMAND_ACK'], 1.0, lambda m: m.command == cmd)
            if r:
                return r.result == M.MAV_RESULT_ACCEPTED
        return False

    # ---------------------------------------------------------- plan transfer
    def download(self, kind):
        with self.lock:
            self.m.mav.mission_request_list_send(self.m.target_system, 1, kind)
        c = self.wait(['MISSION_COUNT'], 2, lambda m: m.mission_type == kind)
        if c is None:
            return None
        out = []
        for i in range(c.count):
            for _ in range(5):
                with self.lock:
                    self.m.mav.mission_request_int_send(self.m.target_system, 1, i, kind)
                it = self.wait(['MISSION_ITEM_INT'], 0.7,
                               lambda m: m.seq == i and m.mission_type == kind)
                if it:
                    break
            else:
                return None
            out.append(it)
        with self.lock:
            self.m.mav.mission_ack_send(self.m.target_system, 1, 0, kind)
        return out

    def upload(self, items):
        self.box.clear()
        with self.lock:
            self.m.mav.mission_count_send(self.m.target_system, 1, len(items), 0)
        end = time.time() + 15
        while time.time() < end:
            r = self.wait(['MISSION_REQUEST_INT', 'MISSION_REQUEST', 'MISSION_ACK'], 2)
            if r is None:
                return False
            if r.get_type() == 'MISSION_ACK':
                return r.type == M.MAV_MISSION_ACCEPTED
            it = items[r.seq]
            x, y = round(it['lat'] * 1e7), round(it['lon'] * 1e7)
            with self.lock:
                self.m.mav.mission_item_int_send(
                    self.m.target_system, 1, r.seq, it['frame'], it['cmd'],
                    int(r.seq == 0), 1, *it['p'], x, y, it['alt'], 0)
        return False

    def search_items(self):
        """The search plan exactly as it was read, with home in front."""
        out = [dict(cmd=WAYPOINT, frame=0, p=[0] * 4, lat=0, lon=0, alt=0)]
        return out + [dict(cmd=i.command, frame=i.frame,
                           p=[i.param1, i.param2, i.param3, i.param4],
                           lat=i.x / 1e7, lon=i.y / 1e7, alt=i.z) for i in self.plan['raw']]

    def stored(self, items):
        """Reads the plan back and compares it with what was sent."""
        got = self.download(0)
        return got is not None and len(got) == len(items) and all(
            g.command == i['cmd'] and abs(g.x - i['lat'] * 1e7) < 2
            and abs(g.y - i['lon'] * 1e7) < 2 and abs(g.z - i['alt']) < 0.05
            and abs(g.param1 - i['p'][0]) < 0.01 and abs(g.param2 - i['p'][1]) < 0.01
            for g, i in list(zip(got, items))[1:])

    def jump(self, seq):
        for _ in range(3):
            self.seq = -1
            with self.lock:
                self.m.mav.mission_set_current_send(self.m.target_system, 1, seq)
            self.pump(0.7)
            if self.seq >= seq:
                return True
        return False

    def fence_works(self, corners, wps):
        """The fence only protects the drone if ArduPilot has it switched on."""
        v = {n: self.param(n) for n in
             ('FENCE_ENABLE', 'FENCE_TYPE', 'FENCE_ACTION', 'FENCE_RADIUS', 'FENCE_ALT_MAX')}
        if None in v.values():
            self.say('could not read the fence settings', M.MAV_SEVERITY_WARNING)
            return False
        kind = int(v['FENCE_TYPE'])
        if v['FENCE_ENABLE'] != 1 or not kind & 4 or v['FENCE_ACTION'] < 1:
            self.say('fence is switched off', M.MAV_SEVERITY_WARNING)
            return False
        if kind & 1 and v['FENCE_ALT_MAX'] < wps[-1].z + 5:
            self.say('FENCE_ALT_MAX is too low for this plan', M.MAV_SEVERITY_WARNING)
            return False
        if kind & 2 and self.home:
            fr = LocalFrame(*self.home)
            if max(math.hypot(*fr.ne(w.x / 1e7, w.y / 1e7)) for w in wps) > v['FENCE_RADIUS'] - 10:
                self.say('FENCE_RADIUS is too small for this plan', M.MAV_SEVERITY_WARNING)
                return False
        return True

    def close_bays(self):
        """On the ground: hold all doors closed, and learn if the outputs are free."""
        if not self.a.allow_delivery or self.armed:
            return
        self.bays_attempted = True
        self.bays_ok = all(self.command(M.MAV_CMD_DO_SET_SERVO, self.a.first_servo + k,
                                        self.a.closed) for k in range(5))
        self.last_plan_tx = 0.0
        self.say('bays closed' if self.bays_ok else 'servo outputs refused, no delivery',
                 M.MAV_SEVERITY_INFO if self.bays_ok else M.MAV_SEVERITY_WARNING)

    def load_plan(self):
        """Learns this drone's area from the plan already on the Pixhawk."""
        items = self.download(0)
        fence = self.download(1) if items else None
        if not items or fence is None:
            return False
        items = items[1:]                       # ArduPilot keeps home as item 0
        end = next((n for n, i in enumerate(items) if i.command == RTL), None)
        if end is not None and len(items) > end + 1:
            self.dirty = True                   # delivery stops left from last flight
            items = items[:end + 1]
        wps = [i for i in items if i.command == WAYPOINT]
        last = wps[-1] if wps else None
        if (len(wps) < 2 or last.param1 < 10 or last.seq != items[-1].seq - 1
                or items[-1].command != RTL):
            self.say('plan is not a NIDAR search plan', M.MAV_SEVERITY_WARNING)
            return False
        corners = [f for f in fence if f.command == M.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION]
        if len(corners) < 3:
            self.say('no fence on the Pixhawk', M.MAV_SEVERITY_WARNING)
            return False
        if not self.fence_works(corners, wps):
            return False
        fr = LocalFrame(corners[0].x / 1e7, corners[0].y / 1e7)
        path = [fr.ne(w.x / 1e7, w.y / 1e7) for w in wps]
        spacing = 2 * self.a.min_half_lane
        if len(path) > 2:
            (n1, e1), (n2, e2), (n3, e3) = path[:3]
            L = math.dist(path[0], path[1])
            spacing = max(spacing, abs((n2 - n1) * (e3 - e1) - (e2 - e1) * (n3 - n1)) / L)
        wps_ll = [(w.x / 1e7, w.y / 1e7) for w in wps]
        csum = plan_checksum(wps_ll, last.z)
        self.plan = dict(frame=fr, path=path, handover=last.seq, alt=last.z, raw=items,
                         half=spacing / 2, fence=[fr.ne(c.x / 1e7, c.y / 1e7) for c in corners],
                         wp_count=len(wps), csum=csum)
        self.last_plan_tx = 0.0
        self.tracker = SurvivorTracker(self.a.merge, self.a.min_hits)
        self.say(f'plan ok: {len(wps)} points, {last.z:.0f} m, lane {spacing:.0f} m')
        return True

    # ---------------------------------------------------------- detections
    @staticmethod
    def at(buf, t):
        """Value of a (time, ...) buffer at time t, straight-line between samples."""
        i = bisect.bisect_left(buf, t, key=lambda r: r[0])
        if i == 0 or i >= len(buf):
            return None
        a, b = buf[i - 1], buf[i]
        if b[0] - a[0] > 0.5:
            return None
        u = (t - a[0]) / (b[0] - a[0] or 1)
        return [p + u * (q - p) for p, q in zip(a[1:], b[1:])]

    def on_detections(self, stamp, w, h, boxes):
        """boxes: list of (centre x, centre y, score) in pixels."""
        self.last_frame = time.time()
        self.frame_times.append(self.last_frame)
        if self.state != 'SEARCH' or not boxes:
            return
        t = stamp - self.a.latency
        with self.lock:
            att, gps = list(self.att), list(self.gps)
        g = self.at(gps, t)
        i = bisect.bisect_left(att, t, key=lambda r: r[0])
        if g is None or i == 0 or i >= len(att) or g[2] < 0.7 * self.plan['alt']:
            return
        _, roll, pitch, yaw = min(att[i - 1], att[i], key=lambda r: abs(r[0] - t))
        if max(abs(roll), abs(pitch)) > math.radians(self.a.max_tilt):
            if time.time() - self.told_tilt > 10:
                self.told_tilt = time.time()
                self.say('leaning too far to map people, fly slower')
            return
        n0, e0 = self.plan['frame'].ne(g[0], g[1])
        dets, spots = [], []
        for px, py, score in boxes:
            r = pixel_to_ground(px, py, w, h, self.a.hfov, roll, pitch, yaw, g[2],
                                self.a.cam_pitch, self.a.cam_yaw)
            if r is None:
                continue
            p = (n0 + r[0], e0 + r[1])
            if not inside(p, self.plan['fence']):
                continue
            off = math.hypot(px - w / 2, py - h / 2)
            dets.append((*p, score, off))
            spots.append(p)
        if not dets:
            return
        with self.lock:
            tracks = self.tracker.add_frame(dets, stamp)
            counts = [len({x[4] for x in k['hits']}) for k in tracks]
        for p, k, hits in zip(spots, tracks, counts):
            if hits >= self.a.min_hits and not k.get('told') and self.mine(p):
                k['told'] = True
                self.say('SURVIVOR %.6f %.6f' % self.plan['frame'].ll(*p))
                self.save()

    def mine(self, p):
        """Is this spot in my half? The other drone uses the same rule, and
        0.5 m extra means a person on the line is never missed by both."""
        d = min(seg_dist(p, a, b) for a, b in zip(self.plan['path'], self.plan['path'][1:]))
        return d <= self.plan['half'] + 0.5

    def save(self):
        with self.lock:
            rows = self.tracker.confirmed()
        for r in rows:
            # Keep permanent confirmation ID from SurvivorTracker (never re-number by hits)
            r['lat'], r['lon'] = self.plan['frame'].ll(r['n'], r['e'])
            r['mine'] = self.mine((r['n'], r['e']))
        with open(os.path.join(self.log_dir, 'survivors.json'), 'w') as f:
            json.dump(rows, f, indent=1)
        with open(os.path.join(self.log_dir, 'survivors.csv'), 'w', newline='') as f:
            c = csv.writer(f)
            c.writerow(['id', 'lat', 'lon', 'hits', 'best_score', 'my_area'])
            c.writerows([[r['id'], f"{r['lat']:.7f}", f"{r['lon']:.7f}", r['hits'],
                          f"{r['score']:.2f}", r['mine']] for r in rows])
        return rows

    def _compute_pad_wait_point(self, from_ne):
        """Pick a wait point at least PAD_WAIT_DIST_M (28 m) from home, inside fence."""
        home_ne = self.plan['frame'].ne(*self.home)
        fence = self.plan['fence']
        dx, dy = from_ne[0] - home_ne[0], from_ne[1] - home_ne[1]
        d = math.hypot(dx, dy)
        if d > 1.0:
            ux, uy = dx / d, dy / d
            cand = (home_ne[0] + ux * PAD_WAIT_DIST_M, home_ne[1] + uy * PAD_WAIT_DIST_M)
            if inside(cand, fence) and edge_dist(cand, fence) >= self.a.fence_gap:
                return self.plan['frame'].ll(*cand)
        # Fallback: sample angles around home
        for deg in range(0, 360, 15):
            ang = math.radians(deg)
            cand = (home_ne[0] + math.cos(ang) * PAD_WAIT_DIST_M,
                    home_ne[1] + math.sin(ang) * PAD_WAIT_DIST_M)
            if inside(cand, fence) and edge_dist(cand, fence) >= self.a.fence_gap:
                return self.plan['frame'].ll(*cand)
        return self.home

    # ---------------------------------------------------------- the handover
    def choose(self):
        """Which survivors get a kit: mine, inside the fence, reachable, in time."""
        here = self.plan['frame'].ne(*self.gps[-1][1:3])
        home = self.plan['frame'].ne(*self.home)
        fence = self.plan['fence']
        ok = []
        for s in [r for r in self.save() if r['mine']]:
            p = (s['n'], s['e'])
            if not inside(p, fence) or edge_dist(p, fence) < self.a.fence_gap:
                self.say(f"skip {s['id']}: too near the fence")
            else:
                ok.append(s)
        # More people than kits (or than time): the most certain ones come first
        ok.sort(key=lambda s: -s['sure'])
        if len(ok) > self.a.kits:
            self.say(f'{len(ok)} found, {self.a.kits} kits: most certain first')
        ok = ok[:self.a.kits]
        while ok:
            route = order_targets(here, ok)
            stops = [here] + [(q['n'], q['e']) for q in route] + [home]
            need = delivery_seconds(here, home, route, self.plan['alt'],
                                    self.a.drop_alt, self.a.speed)
            left = self.a.max_minutes * 60 - (time.time() - self.took_off_at)
            if need > left:
                self.say('not enough time for all, dropping the last one')
                ok.pop()
            elif not all(path_inside(p, q, fence, 1) for p, q in zip(stops, stops[1:])):
                self.say('route would cross the fence, dropping the last one')
                ok.pop()
            else:
                return route
        return []

    def handover(self):
        self.state = 'RETURNING'
        if not self.a.allow_delivery:
            return self.say('search done, delivery is switched off')
        if self.battery < self.a.min_battery:
            return self.say(f'battery {self.battery}% too low to deliver')
        if not self.bays_ok:
            return self.say('servo outputs not ready, no delivery')
        if self.home is None:
            return self.say('home unknown, no delivery')
        self.targets = self.choose()
        last_ne = ((self.targets[-1]['n'], self.targets[-1]['e'])
                   if self.targets else self.plan['frame'].ne(*self.gps[-1][1:3]))
        wait_ll = self.assigned_wait_ll or self._compute_pad_wait_point(last_ne)
        is_d2 = (self.m.target_system == 2)
        hold_s = PAD_WAIT_DEFAULT_S.get(self.m.target_system, 120)
        land_tail = pad_landing_items(self.plan['frame'], wait_ll, self.home,
                                      self.plan['alt'], hold_s,
                                      use_rtl_on_timeout=is_d2)
        if self.targets:
            self.items = delivery_items(self.plan['frame'], self.targets, self.plan['alt'],
                                        self.a.drop_alt, self.a.speed, self.a.first_servo,
                                        self.a.open, landing_tail=land_tail)
        else:
            # No own survivors: still use safe pad wait -> (D2: RTL rally | D1: LAND pad)
            self.items = list(land_tail)
        # LAND stands between "return home" and the deliveries. Without it, a drone
        # that never got the jump would land and stay armed, because ArduCopter
        # goes on to the next item. LAND makes it stop the motors.
        whole = self.search_items() + [item(LAND)]
        self.first, self.used = len(whole), 0
        tail_start = self.first + len(self.items) - len(land_tail)
        self.pad_wait_seq = tail_start
        # D1: [WAIT, PAD_OVER, LAND] -> PAD_OVER at +1
        # D2: [WAIT, RTL(->rally), PAD_OVER, LAND] -> PAD_OVER at +2
        self.pad_land_seq = tail_start + (2 if is_d2 else 1)
        self.pad_cleared = False
        whole += self.items
        self.whole, self.wait_ll, self.base_used = whole, wait_ll, 0
        self.dirty = True
        good = self.upload(whole) and self.stored(whole)
        if self.mode != AUTO:                   # the pilot or a failsafe acted first
            self.state = 'STOPPED'
            return self.say('mode changed, standing down')
        if good and self.seq == self.plan['handover'] and self.jump(self.first):
            if self.targets:
                self.state = 'DELIVER'
                return self.say(f'delivering {len(self.targets)} kits')
            self.state = 'PAD_WAIT'
            self.wait_started_at = time.time()
            return self.say(f'pad wait {hold_s}s')
        self.say('delivery plan not used, returning', M.MAV_SEVERITY_ERROR)
        self.pad_wait_seq = self.pad_land_seq = None
        self.dirty = not self.upload(self.search_items())

    # ---------------------------------------------------------- repeated status
    def _send_nidar_raw(self, text):
        if not self.sysid_known:
            return
        with self.lock:
            self.m.mav.statustext_send(M.MAV_SEVERITY_INFO, ('NIDAR ' + text)[:50].encode())

    def _cam_fps(self):
        now = time.time()
        recent = [t for t in self.frame_times if now - t <= 5.0]
        if not recent:
            return 0.0
        span = max(1.0, now - recent[0])
        return len(recent) / span

    def _survivor_snapshot(self):
        if self.tracker is not None and self.plan is not None:
            with self.lock:
                rows = self.tracker.confirmed()
            assigned = {t.get('id') for t in self.targets}
            delivered = {t.get('id') for t in self.targets[:self.used]}
            self.last_sure = {r['id']: r.get('sure', 0.0) for r in rows}
            snap = []
            for r in rows:
                sid = r['id']
                if not self.mine((r['n'], r['e'])):
                    continue
                lat, lon = self.plan['frame'].ll(r['n'], r['e'])
                st = 'DELIVERED' if sid in delivered else ('ASSIGNED' if sid in assigned else 'FOUND')
                snap.append((sid, lat, lon, st))
            self.last_surv_snapshot = snap
        return self.last_surv_snapshot

    def _repeat_messages(self):
        if not self.sysid_known or self.mode is None:
            return
        now = time.time()
        snap = self._survivor_snapshot()
        if now - self.last_status_tx >= 5.0:
            self.last_status_tx = now
            st = 'LANDED' if (not self.armed and self.ever_landed) else self.state
            sec = int(now - self.took_off_at) if self.took_off_at else self.last_elapsed
            fps = self._cam_fps()
            # Keep <= 50 chars including 'NIDAR ' prefix (e.g. r7k-12)
            self._send_nidar_raw(
                f'ST {st} r{self.session_code}-{self.flight_num} t={sec} s={len(snap)} k={self.used} fps={fps:.1f}'
            )
        if now - self.last_plan_tx >= 5.0:
            self.last_plan_tx = now
            b_flag = ('1' if self.bays_ok else '0') if self.bays_attempted else '?'
            if self.plan is not None:
                # Round 4 Item 4: repeat plan height, count, checksum, and bay status every 5 s
                self._send_nidar_raw(
                    f"PL n={self.plan['wp_count']} z={self.plan['alt']:.0f} c={self.plan['csum']} b={b_flag}"
                )
            else:
                self._send_nidar_raw(f'PL none b={b_flag}')
        if snap and self.flight_num > 0 and now - self.last_surv_tx >= 1.0:
            self.last_surv_tx = now
            idx = self.surv_tx_idx % len(snap)
            self.surv_tx_idx = idx + 1
            sid, lat, lon, st = snap[idx]
            # Keep <= 50 chars including 'NIDAR ' prefix (e.g. r7k-12)
            self._send_nidar_raw(f'SR {sid} r{self.session_code}-{self.flight_num} {lat:.6f} {lon:.6f} {st}')
        if self.a.share_kits and self.flight_num > 0:
            self._repeat_share_messages(now, snap)

    def _repeat_share_messages(self, now, snap):
        if snap and self.state != 'SEARCH' and now - self.last_sure_tx >= 1.0:
            self.last_sure_tx = now
            sid = snap[self.sure_tx_idx % len(snap)][0]
            self.sure_tx_idx += 1
            self._send_nidar_raw(f'SC {sid} r{self.session_code}-{self.flight_num} {self.last_sure.get(sid, 0):.2f}')
        notes = ([self.share_note] if self.share_note else []) + self.share_served
        if notes and now - self.last_share_tx >= 1.5:
            self.last_share_tx = now
            self._send_nidar_raw(notes[self.share_tx_idx % len(notes)])
            self.share_tx_idx += 1

    def step(self):
        self.pump(0.05)
        self._repeat_messages()
        if self.mode is not None and time.time() - self.asked > 3 and not (
                self.att and self.gps and self.home and time.time() - self.att[-1][0] < 1):
            self.asked = time.time()
            self.ask_for_data()
        if not self.armed:
            if self.took_off_at:
                self._survivor_snapshot()
                self.last_elapsed = int(time.time() - self.took_off_at)
                self.ever_landed = True
                self.say('landed')
                self.took_off_at, self.plan, self.state = None, None, 'WAIT_PLAN'
                self.next_try = time.time() + 5
            if self.plan is None and self.mode is not None and time.time() > getattr(self, 'next_try', 0):
                self.next_try = time.time() + 5
                if self.load_plan():
                    self.state = 'READY'
                    if self.dirty and self.upload(self.search_items()):
                        self.dirty = False
                    self.close_bays()
            elif self.plan and time.time() > getattr(self, 'recheck', 0):
                self.recheck = time.time() + 20     # a new plan may have been loaded
                old = (self.plan['path'], self.plan['alt'])
                keep, self.plan = self.plan, None
                if not self.load_quiet(old, keep):
                    self.state = 'WAIT_PLAN'
            return
        if self.took_off_at is None:
            self.took_off_at = time.time()
            if self.state != 'READY':
                self.state = 'STOPPED'
                self.say('no plan was loaded, watching only', M.MAV_SEVERITY_WARNING)
        if self.state == 'READY' and self.mode == AUTO:
            self.ever_landed = False
            self.last_elapsed = 0
            self.flight_num += 1
            self.last_surv_snapshot = []
            self.targets = []
            self.used = 0
            self.pad_wait_seq = self.pad_land_seq = None
            self.pad_cleared = False
            self.wait_started_at = None
            self.wait_extended_count = 0
            self._reset_share()
            if self.plan is not None:
                self.tracker = SurvivorTracker(self.a.merge, self.a.min_hits)
            self.state = 'SEARCH'
            self.say(f'search started r{self.session_code}-{self.flight_num}')
        if self.state == 'DELIVER':
            done = self.base_used + sum(1 for i in self.items[:max(0, self.seq - self.first)] if i['cmd'] == SERVO)
            if done > self.used:
                self.used = done
                self.say(f'KIT {done} of {len(self.targets)} dropped')
                target = self.targets[done - 1] if done - 1 < len(self.targets) else {}
                if 'label' in target:                 # a person of the other drone
                    self.share_served.append(f"SK {done} {target['label']} r{self.session_code}-{self.flight_num}")
                    self.say(self.share_served[-1])
                else:
                    self.say(f"KIT {done} S{target.get('id', done)}")
        if self.state == 'DELIVER' and self.mode == AUTO and self.used >= len(self.targets) \
                and self.pad_wait_seq is not None and self.seq >= self.pad_wait_seq:
            if self.pad_cleared and self.pad_land_seq is not None:
                self.jump(self.pad_land_seq)
                self.state = 'LANDING'
                self.say('pad cleared, landing')
            else:
                self.state = 'PAD_WAIT'
                self.wait_started_at = time.time()
                self.say('all kits dropped, waiting for pad')
        if self.state == 'PAD_WAIT' and self.mode == AUTO and self.pad_land_seq is not None:
            if self.seq >= self.pad_land_seq:
                self.state = 'LANDING'
                self.say('pad wait ended, landing')
        if self.share_job is not None:
            self._start_helping()
        if self.state in ('SEARCH', 'DELIVER', 'PAD_WAIT', 'LANDING') and self.mode != AUTO:
            self.state = 'STOPPED'
            self.say('flight mode changed, standing down')
        if self.state == 'SEARCH':
            if time.time() - self.last_frame > 5 and time.time() - getattr(self, 'warned', 0) > 10:
                self.warned = time.time()
                self.say('NO CAMERA PICTURES', M.MAV_SEVERITY_CRITICAL)
            if self.seq == self.plan['handover'] and self.gps:
                here = self.plan['frame'].ne(*self.gps[-1][1:3])
                if math.dist(here, self.plan['path'][-1]) < 2.5:
                    self.handover()

    def load_quiet(self, old, keep):
        say, self.say = self.say, lambda *a, **k: None
        try:
            ok = self.load_plan()
        finally:
            self.say = say
        if ok and (self.plan['path'], self.plan['alt']) != old:
            self.last_plan_tx = 0.0
            self.say('new plan read')
        if not ok:
            self.plan = None
            self.say('plan could not be read again')
        return ok


def options():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--baud', type=int, default=921600)
    ap.add_argument('--hfov', type=float, default=53, help='MEASURED camera width angle')
    ap.add_argument('--cam-pitch', type=float, default=0, help='degrees tilted forward')
    ap.add_argument('--cam-yaw', type=float, default=0, help='degrees turned clockwise')
    ap.add_argument('--latency', type=float, default=0.1, help='camera delay, seconds')
    ap.add_argument('--max-tilt', type=float, default=35, help='degrees')
    ap.add_argument('--min-hits', type=int, default=4, help='pictures needed to confirm')
    ap.add_argument('--merge', type=float, default=5,
                    help='metres: same person (two people in one picture are never joined)')
    ap.add_argument('--min-half-lane', type=float, default=5)
    ap.add_argument('--allow-delivery', action='store_true')
    ap.add_argument('--kits', type=int, default=5)
    ap.add_argument('--share-kits', action='store_true',
                    help='may drop left-over kits for the other drone when the ground station asks')
    ap.add_argument('--first-servo', type=int, default=9,
                    help='output of bay 1; 9 is AUX 1 on the Pixhawk 6C')
    ap.add_argument('--closed', type=int, default=1000, help='servo pulse, door closed')
    ap.add_argument('--open', type=int, default=2000, help='servo pulse, door open')
    ap.add_argument('--drop-alt', type=float, default=8)
    ap.add_argument('--speed', type=float, default=5)
    ap.add_argument('--fence-gap', type=float, default=3)
    ap.add_argument('--min-battery', type=int, default=45, help='percent')
    ap.add_argument('--max-minutes', type=float, default=28)
    ap.add_argument('--gcs-sysid', type=int, default=DEFAULT_GCS_SYSID,
                    help='ground station MAVLink system ID allowed to send USER commands')
    ap.add_argument('--log', default=os.path.expanduser('~/nidar_logs'))
    return ap


def new_log(base):
    d = os.path.join(base, time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(d, exist_ok=True)
    return d


def main():
    a = options().parse_args()
    import rclpy
    from rclpy.node import Node
    from vision_msgs.msg import Detection2DArray
    ob = Onboard(a, new_log(a.log))
    rclpy.init()
    node = Node('nidar_onboard_mission')

    def cb(msg):
        w, h = (int(v) for v in msg.header.frame_id.split('|')[-1].split('x'))
        ob.on_detections(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, w, h,
                         [(d.bbox.center.position.x, d.bbox.center.position.y,
                           d.results[0].hypothesis.score) for d in msg.detections])
    node.create_subscription(Detection2DArray, '/nidar/detections', cb, 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print('waiting for the Pixhawk on', a.port, flush=True)
    try:
        while True:
            ob.step()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
