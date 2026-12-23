#!/usr/bin/env python3
"""Puts a search plan and its fence on an ArduCopter Pixhawk, then reads both back.
Close Mission Planner first: only one program can use the port.

  python upload_plan.py search_drone1.plan --port COM5
"""
import argparse
import json
import os
import time

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil

M = mavutil.mavlink


def rows(plan):
    home = plan['mission']['plannedHomePosition']
    route = [(0, 16, [0] * 4, *home)] + [
        (i['frame'], i['command'], i['params'][:4], *i['params'][4:])
        for i in plan['mission']['items']]
    edge = plan['geoFence']['polygons'][0]['polygon']
    return route, [(0, 5001, [len(edge), 0, 0, 0], *c, 0) for c in edge]


def send(m, items, kind):
    m.mav.mission_count_send(m.target_system, 1, len(items), kind)
    while True:
        r = m.recv_match(type=['MISSION_REQUEST', 'MISSION_REQUEST_INT', 'MISSION_ACK'],
                         blocking=True, timeout=5)
        if r is None:
            raise SystemExit('FAILED: the Pixhawk stopped answering. Try again.')
        if r.mission_type != kind:
            continue
        if r.get_type() == 'MISSION_ACK':
            if r.type != M.MAV_MISSION_ACCEPTED:
                raise SystemExit(f'FAILED: the Pixhawk refused the plan (code {r.type}).')
            return
        frame, cmd, p, lat, lon, alt = items[r.seq]
        m.mav.mission_item_int_send(m.target_system, 1, r.seq, frame, cmd, 0, 1, *p,
                                    round(lat * 1e7), round(lon * 1e7), alt, kind)


def check(m, items, kind):
    m.mav.mission_request_list_send(m.target_system, 1, kind)
    c = m.recv_match(type='MISSION_COUNT', blocking=True, timeout=5)
    if c is None or c.count != len(items):
        raise SystemExit('FAILED: the plan on the Pixhawk is not complete.')
    for n, (frame, cmd, p, lat, lon, alt) in enumerate(items):
        got = None
        for _ in range(4):
            m.mav.mission_request_int_send(m.target_system, 1, n, kind)
            got = m.recv_match(type='MISSION_ITEM_INT', blocking=True, timeout=1)
            if got and got.seq == n:
                break
        if n == 0 and kind == 0:
            continue                    # the Pixhawk replaces item 0 with its own home
        if not got or got.seq != n or got.command != cmd or abs(got.x - lat * 1e7) > 2 \
                or abs(got.y - lon * 1e7) > 2 or abs(got.z - alt) > 0.05:
            raise SystemExit(f'FAILED: item {n} on the Pixhawk is different. Try again.')
    m.mav.mission_ack_send(m.target_system, 1, 0, kind)


def upload(port, baud, path):
    with open(path) as f:
        route, fence = rows(json.load(f))
    m = mavutil.mavlink_connection(port, baud=baud, source_system=255)
    end = time.time() + 20
    while time.time() < end:
        hb = m.recv_match(type='HEARTBEAT', blocking=True, timeout=2)
        if hb and hb.get_srcComponent() == 1:
            break
    else:
        raise SystemExit('FAILED: no Pixhawk on this port. Is Mission Planner still open?')
    if hb.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
        raise SystemExit('STOP: this Pixhawk does not run ArduPilot.')
    if hb.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED:
        raise SystemExit('STOP: the drone is armed. Disarm it first.')
    m.target_system = hb.get_srcSystem()
    m.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    for items, kind in ((fence, 1), (route, 0)):
        send(m, items, kind)
        check(m, items, kind)
    m.close()
    print(f'OK: {len(route) - 1} mission items and {len(fence)} fence corners stored and checked.')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('plan')
    ap.add_argument('--port', required=True, help='for example COM5, or /dev/ttyUSB0')
    ap.add_argument('--baud', type=int, default=115200)
    a = ap.parse_args()
    upload(a.port, a.baud, a.plan)
