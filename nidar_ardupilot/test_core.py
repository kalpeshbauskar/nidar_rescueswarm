"""Quick self-test. Run: python3 test_core.py"""
import json
import math
import os
import tempfile
import make_search_plan as mp
from nidar_core import *


def test_camera():
    assert pixel_to_ground(960, 540, 1920, 1080, 60, 0, 0, 0, 25) == (0, 0)
    n, e = pixel_to_ground(1920, 540, 1920, 1080, 60, 0, 0, 0, 25)
    assert abs(n) < 1e-9 and abs(e - 25 * math.tan(math.radians(30))) < 1e-6
    n, e = pixel_to_ground(960, 0, 1920, 1080, 60, 0, 0, math.pi / 2, 25)
    assert e > 5 and abs(n) < 1e-6                 # nose east, top of picture = east
    n, _ = pixel_to_ground(960, 540, 1920, 1080, 60, 0, math.radians(10), 0, 25)
    assert abs(n - 25 * math.tan(math.radians(10))) < 1e-6      # nose up looks ahead
    n, e = pixel_to_ground(960, 540, 1920, 1080, 60, math.radians(10), 0, 0, 25)
    assert e < -4                                  # right side down looks left


def test_delivery():
    fr = LocalFrame(18.52, 73.85)
    d = delivery_items(fr, [dict(n=5, e=5)] * 5, 25, 8, 5, 9, 2000)
    assert [i['p'][0] for i in d if i['cmd'] == SERVO] == [9, 13, 10, 12, 11]
    assert d[-1]['cmd'] == RTL and all(i['p'][1] == 2000 for i in d if i['cmd'] == SERVO)
    assert all(d[n - 1]['alt'] == 8 for n, i in enumerate(d) if i['cmd'] == SERVO)


def test_plan_covers_everything():
    fr = LocalFrame(18.52, 73.85)
    for shape in ([(-10, -150), (-10, 160), (280, 160), (280, -150)],
                  [(-10, -100), (-20, 170), (250, 200), (330, 20), (200, -140)]):
        poly = [fr.ll(*p) for p in shape]
        half, paths = swath(25, 53) / 2, []
        for d in range(2):
            plan, info = mp.build(poly, (18.52, 73.85), d, 2, 25, 5, 53, .2, 8, 1, 20)
            assert not info['bad']
            w = [i for i in plan['mission']['items'] if i['command'] == WAYPOINT]
            paths.append([fr.ne(i['params'][4], i['params'][5]) for i in w])
            assert all(inside(p, shape) for p in paths[-1])
        miss = tot = 0
        for n in range(-20, 331, 3):
            for e in range(-150, 201, 3):
                if inside((n, e), shape):
                    tot += 1
                    miss += all(seg_dist((n, e), p[i], p[i + 1]) > half
                                for p in paths for i in range(len(p) - 1))
        assert miss / tot < 0.01, miss / tot


def test_files():
    with tempfile.TemporaryDirectory() as d:
        k = os.path.join(d, 'a.kml')
        open(k, 'w').write('<coordinates>73.1,18.1,0 73.2,18.1,0 73.2,18.2,0 73.1,18.1,0</coordinates>')
        assert read_boundary(k) == [(18.1, 73.1), (18.1, 73.2), (18.2, 73.2)]
        t = os.path.join(d, 'a.txt')
        open(t, 'w').write('18.1, 73.1\n18.1,73.2\n18.2 73.2\n')
        assert len(read_boundary(t)) == 3


def test_tracker():
    t = SurvivorTracker(3, 5)
    for i in range(10):
        t.add(10 + .2 * (i % 3), 5, .7, i, i)
    t.add(50, 50, .9, 1, 1)                        # one false alarm
    for _ in range(9):
        t.add(80, 5, .9, 1, 7)                     # many boxes, but one picture
    c = t.confirmed()
    assert len(c) == 1 and abs(c[0]['e'] - 5) < .01


if __name__ == '__main__':
    for n, f in list(globals().items()):
        if n.startswith('test_'):
            f()
            print('ok ', n)
