#!/usr/bin/env python3
"""Two-drone mission report from both simulators' MAVLink telemetry logs
(and optional Onboard survivors.json logs). Only reads files.

  python3 tools/two_drone_report.py \\
      --log1 ~/sim_test/drone1/mav.tlog \\
      --log2 ~/sim_test/drone2/mav.tlog \\
      --survivors ~/sim_test/survivors_10.txt
"""
import argparse
import bisect
import json
import math
import os
import sys

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from kit_report import G, clock, metres


def read_survivors(path):
    with open(os.path.expanduser(path), encoding='utf-8-sig') as fh:
        pts = [tuple(float(v) for v in ln.split('#', 1)[0].split(',')[:2])
               for ln in fh if ln.split('#', 1)[0].strip()]
    if not pts:
        raise SystemExit(f'{path}: no survivor coordinates found')
    return pts


def resolve_survivors_json(path):
    """Accepts a survivors.json file, a run directory, or a parent nidar_logs dir."""
    if not path:
        return None
    p = os.path.expanduser(path)
    if os.path.isfile(p):
        return p
    direct = os.path.join(p, 'survivors.json')
    if os.path.isfile(direct):
        return direct
    if os.path.isdir(p):
        candidates = []
        for entry in os.listdir(p):
            cand = os.path.join(p, entry, 'survivors.json')
            if os.path.isfile(cand):
                candidates.append(cand)
        if candidates:
            return max(candidates, key=os.path.getmtime)
    raise SystemExit(f'Could not find survivors.json under: {p}')


def load_reported_survivors(path):
    resolved = resolve_survivors_json(path)
    if resolved is None:
        return None, []
    with open(resolved) as fh:
        rows = json.load(fh)
    return resolved, rows


def read_drone_log(path, first_servo, open_pwm, closed_pwm, airborne_alt,
                   sysid=None, flight_num=None):
    """Reads flights, full position timeline, and kit drops from one mav.tlog.

    G10: Always selects the LATEST airborne flight by default (or --flight N),
    and slices samples strictly to that flight window so flights never mix.
    """
    expanded = os.path.expanduser(path)
    if not os.path.isfile(expanded):
        raise SystemExit(f'Log file not found: {expanded}')
    log = mavutil.mavlink_connection(expanded)
    flights = []
    cur = None
    armed = False
    pos = None
    last_home = None
    samples = []
    last_servo = {}
    mid = (open_pwm + closed_pwm) / 2.0
    is_open = (lambda v: v > mid) if open_pwm > closed_pwm else (lambda v: 0 < v < mid)

    while True:
        m = log.recv_match(type=['HEARTBEAT', 'HOME_POSITION', 'GLOBAL_POSITION_INT', 'SERVO_OUTPUT_RAW'])
        if m is None:
            break
        if sysid is not None and m.get_srcSystem() != sysid:
            continue
        t, kind = m._timestamp, m.get_type()
        if kind == 'HOME_POSITION':
            if pos is None or True:
                h_ll = (m.latitude / 1e7, m.longitude / 1e7)
                if cur is not None and cur.get('home') is None:
                    cur['home'] = h_ll
                last_home = h_ll
        elif kind == 'HEARTBEAT':
            if m.get_srcComponent() != 1 or m.type == 6:
                continue
            armed = bool(m.base_mode & 128)
            if armed and cur is None:
                cur = dict(start=t, end=None, up=None, auto=None, drops=[], servo=False,
                           sysid=m.get_srcSystem(),
                           home=last_home,
                           land_pos=None)
                flights.append(cur)
            elif not armed and cur is not None:
                cur['end'] = t
                if pos is not None:
                    cur['land_pos'] = (pos[0], pos[1], pos[2])
                cur = None
            if cur is not None and cur['auto'] is None and m.custom_mode == 3:
                cur['auto'] = t
        elif kind == 'GLOBAL_POSITION_INT':
            pos = (m.lat / 1e7, m.lon / 1e7, m.relative_alt / 1000.0,
                   m.vx / 100.0, m.vy / 100.0)
            samples.append((t, pos[0], pos[1], pos[2], armed))
            if cur is not None and cur['home'] is None and pos[2] < 0.5:
                cur['home'] = (pos[0], pos[1])
            if cur is not None and cur['up'] is None and pos[2] > airborne_alt:
                cur['up'] = t
        elif kind == 'SERVO_OUTPUT_RAW':
            for k in range(5):
                v = getattr(m, f'servo{first_servo + k}_raw', 0) or 0
                if v and cur is not None:
                    cur['servo'] = True
                was = last_servo.get(k)
                last_servo[k] = is_open(v) if v else was
                if cur is not None and was is False and last_servo[k] and pos is not None:
                    cur['drops'].append(dict(t=t, bay=k + 1, pos=pos))

    airborne_flights = [f for f in flights if f['up'] is not None]
    if not airborne_flights:
        raise SystemExit(f'No airborne flight found in {expanded}')
    if flight_num is not None:
        if flight_num < 1 or flight_num > len(airborne_flights):
            raise SystemExit(f'{expanded}: --flight {flight_num} out of range (1..{len(airborne_flights)})')
        flight = airborne_flights[flight_num - 1]
    else:
        flight = airborne_flights[-1]
    # Prefer the exact post-disarm ground position (<= 2 s after disarm) over the
    # last in-flight packet emitted before the disarming heartbeat.
    if flight['end'] is not None:
        post = [s for s in samples if flight['end'] <= s[0] <= flight['end'] + 2.0]
        if post:
            flight['land_pos'] = (post[0][1], post[0][2], post[0][3])
    # Keep ALL samples (caller slices to [first_arm, last_disarm] so ground waits
    # during the other drone's launch & landing are NEVER missed!)
    win_start = flight['start'] - 5.0
    win_end = (flight['end'] + 5.0) if flight['end'] is not None else float('inf')
    flight_samples = [s for s in samples if win_start <= s[0] <= win_end]
    return dict(flight=flight, flight_count=len(airborne_flights),
                flight_index=airborne_flights.index(flight) + 1,
                samples=flight_samples, all_samples=samples, path=expanded)


def interp_sample(samples, times, t):
    """Linearly interpolates (lat, lon, alt, armed) at timestamp t."""
    i = bisect.bisect_left(times, t)
    if i == 0 or i >= len(samples):
        return None
    a, b = samples[i - 1], samples[i]
    dt = b[0] - a[0]
    if dt <= 0 or dt > 5.0:
        return None
    u = (t - a[0]) / dt
    lat = a[1] + u * (b[1] - a[1])
    lon = a[2] + u * (b[2] - a[2])
    alt = a[3] + u * (b[3] - a[3])
    armed = a[4] if u < 0.5 else b[4]
    return (lat, lon, alt, armed)


def analyze_separation_and_pad(s1, s2, first_up, last_end, airborne_alt):
    """Computes closest approach and simultaneous ground/air overlaps."""
    t1_list = [r[0] for r in s1]
    t2_list = [r[0] for r in s2]
    t_start = max(t1_list[0], t2_list[0])
    t_end = min(t1_list[-1], t2_list[-1])
    if t_end <= t_start:
        return None

    # Use union of timestamps from both logs inside the overlap window.
    grid = sorted({t for t in (t1_list + t2_list) if t_start <= t <= t_end})

    min_both_air = None
    min_any_air = None
    min_overall = None
    prev_t = None
    pre_pad_s = 0.0
    mission_pad_s = 0.0
    mission_pad_span = None
    both_air_s = 0.0

    for t in grid:
        p1 = interp_sample(s1, t1_list, t)
        p2 = interp_sample(s2, t2_list, t)
        if p1 is None or p2 is None:
            prev_t = t
            continue
        dn, de = metres((p1[0], p1[1]), (p2[0], p2[1]))
        dh = math.hypot(dn, de)
        dv = abs(p1[2] - p2[2])
        d3 = math.hypot(dh, dv)
        rec = dict(t=t, d3=d3, dh=dh, dv=dv, alt1=p1[2], alt2=p2[2])

        if min_overall is None or d3 < min_overall['d3']:
            min_overall = rec
        air1 = p1[2] > airborne_alt
        air2 = p2[2] > airborne_alt
        if (air1 or air2) and (min_any_air is None or d3 < min_any_air['d3']):
            min_any_air = rec
        if air1 and air2 and (min_both_air is None or d3 < min_both_air['d3']):
            min_both_air = rec

        if prev_t is not None:
            dt = t - prev_t
            if 0 < dt <= 5.0:
                if air1 and air2:
                    both_air_s += dt
                elif (not air1) and (not air2):
                    if t < first_up:
                        pre_pad_s += dt
                    elif first_up <= t <= last_end:
                        mission_pad_s += dt
                        if mission_pad_span is None:
                            mission_pad_span = [t, t]
                        else:
                            mission_pad_span[1] = t
        prev_t = t

    return dict(
        overlap_start=t_start, overlap_end=t_end,
        min_both_air=min_both_air, min_any_air=min_any_air, min_overall=min_overall,
        pre_pad_s=pre_pad_s, mission_pad_s=mission_pad_s,
        mission_pad_span=mission_pad_span, both_air_s=both_air_s,
    )


def match_found_survivors(people, rows_by_drone, match_radius):
    """Matches confirmed survivors from both drones against truth."""
    candidates = []
    for label, rows in rows_by_drone:
        for ri, r in enumerate(rows):
            candidates.append((label, ri, r))

    pairs = []
    for ti, tp in enumerate(people):
        for ci, (label, ri, r) in enumerate(candidates):
            dn, de = metres(tp, (r['lat'], r['lon']))
            d = math.hypot(dn, de)
            if d <= match_radius:
                pairs.append((d, ti, ci))
    pairs.sort()

    matched_true = {}
    matched_cand = set()
    for d, ti, ci in pairs:
        if ti not in matched_true and ci not in matched_cand:
            matched_true[ti] = (candidates[ci], d)
            matched_cand.add(ci)

    false_items = [candidates[ci] for ci in range(len(candidates)) if ci not in matched_cand]
    return matched_true, false_items


def drop_landing_point(drop):
    lat, lon, h, vn, ve = drop['pos']
    fall = math.sqrt(2.0 * max(h, 0.0) / G)
    return (lat + vn * fall / 111320.0,
            lon + ve * fall / (111320.0 * math.cos(math.radians(lat))))


def zone_name(err):
    if err <= 1.0:
        return 'A, 20 marks'
    if err <= 2.0:
        return 'B, 14 marks'
    if err <= 3.0:
        return 'C, 8 marks'
    return 'outside, 0 marks'


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--log1', default='~/sim_test/drone1/mav.tlog')
    ap.add_argument('--log2', default='~/sim_test/drone2/mav.tlog')
    ap.add_argument('--survivors', default='~/sim_test/survivors_10.txt')
    ap.add_argument('--nidar-log1', default=None,
                    help='optional Drone 1 survivors.json, run dir, or nidar_logs dir')
    ap.add_argument('--nidar-log2', default=None,
                    help='optional Drone 2 survivors.json, run dir, or nidar_logs dir')
    ap.add_argument('--first-servo', type=int, default=9)
    ap.add_argument('--open', type=int, default=2000)
    ap.add_argument('--closed', type=int, default=1000)
    ap.add_argument('--match-radius', type=float, default=6.0)
    ap.add_argument('--airborne-alt', type=float, default=1.0)
    ap.add_argument('--flight', type=int, default=None,
                    help='airborne flight number (1..N) to report; defaults to the latest flight')
    a = ap.parse_args()

    people = read_survivors(a.survivors)
    d1 = read_drone_log(a.log1, a.first_servo, a.open, a.closed, a.airborne_alt, flight_num=a.flight)
    d2 = read_drone_log(a.log2, a.first_servo, a.open, a.closed, a.airborne_alt, flight_num=a.flight)
    f1, f2 = d1['flight'], d2['flight']

    first_arm = min(f1['start'], f2['start'])
    first_up = min(f1['up'], f2['up'])
    end1 = f1['end'] or d1['samples'][-1][0]
    end2 = f2['end'] or d2['samples'][-1][0]
    last_end = max(end1, end2)
    both_landed = (f1['end'] is not None) and (f2['end'] is not None)

    # Round 4 Item 3: Slice separation samples to [first_arm, last_end] (NOT per-flight overlap!)
    # so D2 sitting on the ground at D1 launch & D1 disarmed during D2 landing are INCLUDED.
    s1_full = [s for s in d1['all_samples'] if first_arm <= s[0] <= last_end]
    s2_full = [s for s in d2['all_samples'] if first_arm <= s[0] <= last_end]

    # Determine landing positions, distance from own pad, and landing order
    order_pairs = sorted([(end1, 1, f1, d1), (end2, 2, f2, d2)], key=lambda x: x[0])
    land_order = {order_pairs[0][1]: '1st', order_pairs[1][1]: '2nd'}

    print('=== TWO-DRONE FLIGHT TIMING ===')
    print(f'Drone 1 (sysid {f1["sysid"]}): flight {d1["flight_index"]}/{d1["flight_count"]}, '
          f'arm +{clock(f1["start"] - first_arm)}, take-off +{clock(f1["up"] - first_up)}, '
          f'duration {clock(end1 - f1["up"])}, landed {land_order[1]}'
          + ('' if f1['end'] else ' (NOT LANDED)'))
    print(f'Drone 2 (sysid {f2["sysid"]}): flight {d2["flight_index"]}/{d2["flight_count"]}, '
          f'arm +{clock(f2["start"] - first_arm)}, take-off +{clock(f2["up"] - first_up)}, '
          f'duration {clock(end2 - f2["up"])}, landed {land_order[2]}'
          + ('' if f2['end'] else ' (NOT LANDED)'))
    print(f'First arming to last disarm:   {clock(last_end - first_arm)}')
    total_label = 'First take-off to last landing' if both_landed else 'First take-off to last log sample'
    total_s = last_end - first_up
    print(f'{total_label}: {clock(total_s)}')
    if both_landed:
        if total_s <= 15 * 60:
            print('  Time check: within 15 min bonus limit')
        elif total_s <= 30 * 60:
            print('  Time check: within 30 min mission limit (over 15 min bonus)')
        else:
            print('  Time check: OVER 30 min mission limit')

    print('\n=== LANDING POSITIONS & ORDER ===')
    for did, f, d in ((1, f1, d1), (2, f2, d2)):
        lp = f.get('land_pos')
        if lp is None and d['samples']:
            lp = d['samples'][-1][1:4]
        hm = f.get('home')
        if hm is None and d['samples']:
            hm = d['samples'][0][1:3]
        if lp is not None and hm is not None:
            dn, de = metres(hm, lp[:2])
            dp = math.hypot(dn, de)
            print(f'Drone {did} ({land_order[did]} to land): '
                  f'({lp[0]:.7f}, {lp[1]:.7f})  dist from own pad={dp:.2f} m '
                  f'({abs(dn):.2f} m {"N" if dn >= 0 else "S"}, {abs(de):.2f} m {"E" if de >= 0 else "W"})')
        elif lp is not None:
            print(f'Drone {did} ({land_order[did]} to land): ({lp[0]:.7f}, {lp[1]:.7f})  pad unknown')
        else:
            print(f'Drone {did} ({land_order[did]} to land): landing position unknown')

    sep = analyze_separation_and_pad(s1_full, s2_full, first_up, last_end, a.airborne_alt)
    print('\n=== SEPARATION & PAD CHECK (first arming to last disarm) ===')
    if not s1_full or not s2_full:
        sep = None
    if sep is None:
        print('Logs do not overlap in time; cannot measure separation or pad overlap.')
    else:
        if sep['min_both_air']:
            r = sep['min_both_air']
            print(f'Smallest airborne distance (both > {a.airborne_alt:.1f} m): '
                  f'{r["d3"]:.2f} m 3D  ({r["dh"]:.2f} m horiz, {r["dv"]:.2f} m vert) '
                  f'at +{clock(r["t"] - first_up)}  [D1={r["alt1"]:.1f} m, D2={r["alt2"]:.1f} m]')
        else:
            print('Smallest airborne distance (both flying): N/A (never both airborne at once)')
        if sep['min_any_air']:
            r = sep['min_any_air']
            print(f'Smallest distance (at least one airborne): '
                  f'{r["d3"]:.2f} m 3D  ({r["dh"]:.2f} m horiz, {r["dv"]:.2f} m vert) '
                  f'at +{clock(r["t"] - first_up)}  [D1={r["alt1"]:.1f} m, D2={r["alt2"]:.1f} m]')
        if sep['min_overall']:
            r = sep['min_overall']
            print(f'Smallest overall distance (incl. ground):  '
                  f'{r["d3"]:.2f} m 3D  ({r["dh"]:.2f} m horiz, {r["dv"]:.2f} m vert) '
                  f'[D1={r["alt1"]:.1f} m, D2={r["alt2"]:.1f} m]')
        else:
            print('Smallest overall distance (incl. ground):  N/A (sparse timestamps)')
        print(f'Both on pad BEFORE first take-off:  '
              f'{"YES" if sep["pre_pad_s"] > 0 else "NO"} ({clock(sep["pre_pad_s"])})')
        print(f'Both on pad DURING mission window:  '
              f'{"YES" if sep["mission_pad_s"] > 0 else "NO"} ({clock(sep["mission_pad_s"])})')
        print(f'Both airborne simultaneously:       '
              f'{"YES" if sep["both_air_s"] > 0 else "NO"} ({clock(sep["both_air_s"])})')

    # Survivors found (from Onboard survivors.json if provided)
    rows_by_drone = []
    p1_json, r1 = load_reported_survivors(a.nidar_log1)
    p2_json, r2 = load_reported_survivors(a.nidar_log2)
    if p1_json:
        rows_by_drone.append(('D1', [r for r in r1 if r.get('mine', True)]))
    if p2_json:
        rows_by_drone.append(('D2', [r for r in r2 if r.get('mine', True)]))

    print('\n=== SURVIVORS FOUND ===')
    if rows_by_drone:
        matched_true, false_items = match_found_survivors(people, rows_by_drone, a.match_radius)
        print(f'Confirmed survivors found: {len(matched_true)} of {len(people)} '
              f'(match radius {a.match_radius:.1f} m)')
        for ti, (lat, lon) in enumerate(people):
            if ti in matched_true:
                (label, _, r), err = matched_true[ti]
                print(f'  S{ti + 1:2d} ({lat:.6f}, {lon:.6f}): FOUND by {label}  error={err:.2f} m  hits={r["hits"]}')
            else:
                print(f'  S{ti + 1:2d} ({lat:.6f}, {lon:.6f}): MISSED')
        print(f'False survivors: {len(false_items)}')
        for label, _, r in false_items:
            print(f'  {label} ({r["lat"]:.6f}, {r["lon"]:.6f})  hits={r["hits"]}')
    else:
        print('No --nidar-log1 / --nidar-log2 passed; showing survivor coverage from kit drops below.')

    # Combine kit drops chronologically
    all_drops = ([('D1', d) for d in f1['drops']] + [('D2', d) for d in f2['drops']])
    all_drops.sort(key=lambda item: item[1]['t'])
    print('\n=== KIT DROPS ===')
    if not all_drops:
        print('NO KIT DROPS found in either flight log.')
    served = set()
    errs = []
    zones = {}
    for n, (label, d) in enumerate(all_drops, 1):
        lat, lon, h, _, _ = d['pos']
        land = drop_landing_point(d)
        si = min(range(len(people)), key=lambda k: math.hypot(*metres(people[k], land)))
        dn, de = metres(people[si], land)
        e = math.hypot(dn, de)
        errs.append(e)
        again = ' (DUPLICATE for this person)' if si in served else ''
        served.add(si)
        z = zone_name(e)
        zones[z] = zones.get(z, 0) + 1
        print(f'Kit {n:2d} ({label}, bay {d["bay"]}) for S{si + 1}{again}')
        print(f'   released at  {lat:.7f}, {lon:.7f}, height {h:.1f} m')
        print(f'   lands at     {land[0]:.7f}, {land[1]:.7f}')
        print(f'   deviation    {e:.2f} m  ({abs(dn):.2f} m {"north" if dn >= 0 else "south"}, '
              f'{abs(de):.2f} m {"east" if de >= 0 else "west"})  zone {z}')
        print(f'   time         {clock(d["t"] - first_up)} after first take-off')

    print('\n=== SUMMARY ===')
    print(f'Kits dropped:       {len(all_drops)} (D1={len(f1["drops"])}, D2={len(f2["drops"])})')
    print(f'People served:      {len(served)} of {len(people)}')
    if errs:
        print(f'Average deviation:  {sum(errs) / len(errs):.2f} m, largest {max(errs):.2f} m')
        for z in ('A, 20 marks', 'B, 14 marks', 'C, 8 marks', 'outside, 0 marks'):
            if zones.get(z):
                print(f'  Zone {z}: {zones[z]}')
    print(f'Landing points are calculated for still air: no wind and no bouncing.')


if __name__ == '__main__':
    main()
