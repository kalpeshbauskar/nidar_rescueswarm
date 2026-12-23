#!/usr/bin/env python3
"""Turns the organiser's area file into search plans for ArduCopter.
Runs on the ground laptop. Needs only Python 3 and nidar_core.py.

  python3 make_search_plan.py area.kml --home 18.123456,73.123456
"""
import argparse
import json
import math
from nidar_core import (LocalFrame, RTL, SPEED, TAKEOFF, WAYPOINT, inside, item,
                        lanes, path_inside, poly_area, read_boundary, swath)


def qgc_item(it, n):
    p = it['p']
    return dict(type='SimpleItem', autoContinue=True, command=it['cmd'],
                doJumpId=n, frame=it['frame'],
                params=p + [it['lat'], it['lon'], it['alt']],
                AMSLAltAboveTerrain=None, Altitude=it['alt'], AltitudeMode=1)


def build(boundary, home, part, parts, alt, speed, hfov, overlap, margin, scale, hold):
    fr = LocalFrame(*home)
    poly = [fr.ne(*p) for p in boundary]
    if not inside((0, 0), poly):
        raise SystemExit('STOP: the home point is outside the boundary. '
                         'The fence would trigger at take-off.')
    area = [(n * scale, e * scale) for n, e in poly]     # shrinks towards home
    spacing = swath(alt, hfov) * (1 - overlap)
    pts, step = lanes(area, spacing, margin, part, parts)
    if not pts:
        raise SystemExit('STOP: the area is too small for these settings.')
    if math.dist((0, 0), pts[-1]) < math.dist((0, 0), pts[0]):
        pts.reverse()
    route = [(0, 0)] + pts + [(0, 0)]
    bad = [i for i in range(1, len(route))
           if not path_inside(route[i - 1], route[i], poly, 0.0)]
    items = [item(TAKEOFF, *home, alt), item(SPEED, p1=1, p2=speed)]
    items += [item(WAYPOINT, *fr.ll(*p), alt) for p in pts]
    items[-1]['p'][0] = hold      # the Jetson plans deliveries during this wait
    items.append(item(RTL))
    metres = sum(math.dist(route[i - 1], route[i]) for i in range(1, len(route)))
    secs = metres / speed + 3 * len(pts) + alt / 1.5 + alt / 0.8 + hold
    plan = dict(
        fileType='Plan', groundStation='QGroundControl', version=1,
        geoFence=dict(version=2, circles=[], polygons=[
            dict(version=1, inclusion=True, polygon=[list(p) for p in boundary])]),
        rallyPoints=dict(version=2, points=[]),
        mission=dict(version=2, firmwareType=3, vehicleType=2,
                     globalPlanAltitudeMode=1, cruiseSpeed=speed, hoverSpeed=speed,
                     plannedHomePosition=[*home, 0],
                     items=[qgc_item(it, i + 1) for i, it in enumerate(items)]))
    return plan, dict(metres=metres, minutes=secs / 60, lane=step, lanes=len(pts) // 2,
                      area_ha=poly_area(area) / 1e4 / parts, bad=bad)


def write_waypoints(name, plan):
    """The same route and fence as text files that Mission Planner opens."""
    home = plan['mission']['plannedHomePosition']
    fence = plan['geoFence']['polygons'][0]['polygon']
    route = [(0, 16, [0] * 4, *home)] + [
        (i['frame'], i['command'], i['params'][:4], *i['params'][4:])
        for i in plan['mission']['items']]
    edge = [(0, 16, [0] * 4, *home)] + [(3, 5001, [len(fence), 0, 0, 0], *c, 0) for c in fence]
    for end, rows in (('.waypoints', route), ('_fence.waypoints', edge)):
        with open(name + end, 'w', newline='\r\n') as f:
            f.write('QGC WPL 110\n')
            for n, (frame, cmd, p, lat, lon, alt) in enumerate(rows):
                f.write('\t'.join([str(n), str(int(n == 0)), str(frame), str(cmd)]
                                  + [f'{v:.8f}' for v in (*p, lat, lon)]
                                  + [f'{alt:.3f}', '1']) + '\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('boundary', help='.kml, .kmz, or a text file of lat,lon lines')
    ap.add_argument('--home', required=True, help='launch point as lat,lon')
    ap.add_argument('--drones', type=int, default=2)
    ap.add_argument('--alt', type=float, default=25, help='drone 1 height, metres')
    ap.add_argument('--alt-step', type=float, default=5, help='extra height per drone')
    ap.add_argument('--speed', type=float, default=5)
    ap.add_argument('--hfov', type=float, default=53,
                    help='MEASURED camera width angle, degrees')
    ap.add_argument('--overlap', type=float, default=0.2)
    ap.add_argument('--margin', type=float, default=8,
                    help='metres kept from the boundary at lane ends')
    ap.add_argument('--scale', type=float, default=1, help='0.2 = small test pattern')
    ap.add_argument('--out', default='search')
    a = ap.parse_args()
    home = tuple(float(v) for v in a.home.split(','))
    boundary = read_boundary(a.boundary)
    for d in range(a.drones):
        plan, info = build(boundary, home, d, a.drones, a.alt + d * a.alt_step,
                           a.speed, a.hfov, a.overlap, a.margin, a.scale, 20)
        name = f'{a.out}_drone{d + 1}.plan'
        with open(name, 'w') as f:
            json.dump(plan, f, indent=1)
        write_waypoints(name[:-5], plan)
        print(f"{name}: {info['area_ha']:.2f} ha, {info['lanes']} lanes "
              f"{info['lane']:.1f} m apart, {info['metres']:.0f} m, "
              f"about {info['minutes']:.1f} min, height {a.alt + d * a.alt_step:.0f} m")
        if info['bad']:
            print('  WARNING: part of the route crosses the boundary. '
                  'Look at it in Mission Planner and do not fly it as it is.')


if __name__ == '__main__':
    main()
