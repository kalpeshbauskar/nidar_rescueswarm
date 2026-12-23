#!/usr/bin/env python3
"""Kit drop report from the simulator's flight log. Only reads files.

  python3 kit_report.py
"""
import argparse
import math
import os

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil

G = 9.81


def metres(a, b):
    """North and east metres from a to b."""
    return ((b[0] - a[0]) * 111320.0,
            (b[1] - a[1]) * 111320.0 * math.cos(math.radians(a[0])))


def clock(s):
    return f'{int(s // 60)} min {int(s % 60):02d} s'


def read(path, first, open_pwm, closed_pwm, sysid=None):
    """Splits the log into flights (armed to disarmed)."""
    log = mavutil.mavlink_connection(path)
    flights, f, pos, last = [], None, None, {}
    mid = (open_pwm + closed_pwm) / 2
    is_open = (lambda v: v > mid) if open_pwm > closed_pwm else (lambda v: 0 < v < mid)
    while True:
        m = log.recv_match(type=['HEARTBEAT', 'GLOBAL_POSITION_INT', 'SERVO_OUTPUT_RAW'])
        if m is None:
            break
        if sysid is not None and m.get_srcSystem() != sysid:
            continue
        t, kind = m._timestamp, m.get_type()
        if kind == 'HEARTBEAT':
            if m.get_srcComponent() != 1 or m.type == 6:
                continue
            armed = bool(m.base_mode & 128)
            if armed and f is None:
                f = dict(start=t, end=None, up=None, auto=None, drops=[], servo=False)
                flights.append(f)
            elif not armed and f:
                f['end'], f = t, None
            if f and f['auto'] is None and m.custom_mode == 3:
                f['auto'] = t
        elif kind == 'GLOBAL_POSITION_INT':
            pos = (m.lat / 1e7, m.lon / 1e7, m.relative_alt / 1000, m.vx / 100, m.vy / 100)
            if f and f['up'] is None and pos[2] > 1:
                f['up'] = t
        else:
            for k in range(5):
                v = getattr(m, f'servo{first + k}_raw', 0) or 0
                if v and f:
                    f['servo'] = True
                was = last.get(k)
                last[k] = is_open(v) if v else was
                if f and was is False and last[k] and pos:
                    f['drops'].append(dict(t=t, bay=k + 1, pos=pos))
    return [x for x in flights if x['up']]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--log', default='~/ardupilot/ArduCopter/mav.tlog')
    ap.add_argument('--survivors', default='~/sim_test/survivors.txt')
    ap.add_argument('--first-servo', type=int, default=9)
    ap.add_argument('--open', type=int, default=2000)
    ap.add_argument('--closed', type=int, default=1000)
    ap.add_argument('--sysid', type=int, default=None, help='optional MAVLink system ID filter')
    a = ap.parse_args()
    with open(os.path.expanduser(a.survivors)) as fh:
        people = [tuple(float(v) for v in ln.split(',')[:2]) for ln in fh
                  if ln.strip() and not ln.startswith('#')]
    flights = read(os.path.expanduser(a.log), a.first_servo, a.open, a.closed, a.sysid)
    if not flights:
        raise SystemExit('No flight found in this log.')
    f = next((x for x in reversed(flights) if x['drops']), flights[-1])
    print(f'Flights in this log: {len(flights)}. Showing flight {flights.index(f) + 1}.')
    if not f['drops']:
        print('NO KIT DROPS in this log.' if f['servo'] else
              'No servo data in this log, so drops cannot be measured.')
    print('\n=== KIT DROPS ===')
    prev, errs, served = f['up'], [], set()
    for n, d in enumerate(f['drops'], 1):
        lat, lon, h, vn, ve = d['pos']
        fall = math.sqrt(2 * max(h, 0) / G)
        land = (lat + vn * fall / 111320.0,
                lon + ve * fall / (111320.0 * math.cos(math.radians(lat))))
        i = min(range(len(people)), key=lambda k: math.hypot(*metres(people[k], land)))
        dn, de = metres(people[i], land)
        e = math.hypot(dn, de)
        errs.append(e)
        again = ' (SECOND KIT for this person)' if i in served else ''
        served.add(i)
        zone = ('A, 20 marks' if e <= 1 else 'B, 14 marks' if e <= 2 else
                'C, 8 marks' if e <= 3 else 'outside, 0 marks')
        print(f'Kit {n} (bay {d["bay"]}) for S{i + 1}{again}')
        print(f'   released at   {lat:.7f}, {lon:.7f}, height {h:.1f} m')
        print(f'   lands at      {land[0]:.7f}, {land[1]:.7f}')
        print(f'   deviation     {e:.2f} m  ({abs(dn):.2f} m {"north" if dn >= 0 else "south"}, '
              f'{abs(de):.2f} m {"east" if de >= 0 else "west"})  zone {zone}')
        print(f'   time          {clock(d["t"] - f["up"])} after take-off'
              + (f', {d["t"] - prev:.0f} s after the previous kit' if n > 1 else ''))
        prev = d['t']
    print('\n=== SUMMARY ===')
    print(f'People served:      {len(served)} of {len(people)}')
    if errs:
        print(f'Average deviation:  {sum(errs) / len(errs):.2f} m, largest {max(errs):.2f} m')
        print(f'Take-off to last kit:  {clock(f["drops"][-1]["t"] - f["up"])}')
        print(f'First to last kit:     {clock(f["drops"][-1]["t"] - f["drops"][0]["t"])}')
    if f['end']:
        print(f'Take-off to landing:   {clock(f["end"] - f["up"])}')
    else:
        print('The drone has not landed yet, so there is no total time.')
    print('Landing points are calculated for still air: no wind and no bouncing.')


if __name__ == '__main__':
    main()
