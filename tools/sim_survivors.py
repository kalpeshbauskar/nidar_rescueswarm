#!/usr/bin/env python3
"""Runs the real Onboard mission software against ArduCopter 4.4.4 SITL
without ROS or a camera, simulating person detections from survivors.txt.

- Mission software (Onboard) connects to --port (default tcp:127.0.0.1:5762).
- Ground-truth telemetry reader connects to --truth-port (default tcp:127.0.0.1:5763).
- Only (px, py, score) pixel detections are passed to Onboard.on_detections().
  True survivor coordinates and truth telemetry are never passed to Onboard.
- Refuses any non-local port so it can never connect to a real drone.
"""
import bisect
import collections
import json
import math
import os
import random
import re
import sys
import time
from urllib.parse import urlparse

os.environ.setdefault('MAVLINK20', '1')
from pymavlink import mavutil

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, 'nidar_ardupilot'))

from nidar_core import LocalFrame
from onboard_mission import Onboard, new_log, options

M = mavutil.mavlink
LOCAL_SCHEMES = ('tcp', 'udp', 'udpin', 'udpout')
LOCAL_HOSTS = ('127.0.0.1', 'localhost')


def require_local_sim_port(port, label):
    """Allow only loopback network links; refuse serial ports or remote hosts."""
    if '://' in port:
        parsed = urlparse(port)
        scheme, host, port_num = parsed.scheme.lower(), parsed.hostname, parsed.port
    else:
        parts = port.split(':')
        if len(parts) != 3:
            raise SystemExit(
                f'REFUSED: {label} ({port}) is not a local simulator address '
                f'(expected e.g. tcp:127.0.0.1:5762).'
            )
        scheme, host, port_str = parts[0].lower(), parts[1], parts[2]
        if not port_str.isdigit():
            raise SystemExit(f'REFUSED: {label} ({port}) has an invalid port number.')
        port_num = int(port_str)
    if scheme not in LOCAL_SCHEMES or (host or '').lower() not in LOCAL_HOSTS:
        raise SystemExit(
            f'REFUSED: {label} ({port}) must be a local simulator link '
            f'on 127.0.0.1 or localhost. Never connect to a real drone.'
        )
    if not (1 <= port_num <= 65535):
        raise SystemExit(f'REFUSED: {label} ({port}) port out of range.')


def read_survivors(path):
    """Reads lat,lon coordinates from a text file (ignores blanks and # comments)."""
    pts = []
    with open(path, encoding='utf-8-sig') as f:
        for lineno, raw in enumerate(f, 1):
            line = raw.split('#', 1)[0].strip()
            if not line:
                continue
            parts = [p for p in re.split(r'[,\s]+', line) if p]
            if len(parts) < 2:
                raise SystemExit(f'{path}:{lineno}: expected "lat,lon", got {raw!r}')
            pts.append((float(parts[0]), float(parts[1])))
    if not pts:
        raise SystemExit(f'{path}: no survivor coordinates found')
    return pts


def ground_to_pixel(dn, de, w, h, hfov_deg, roll, pitch, yaw, alt,
                    cam_pitch_deg=0.0, cam_yaw_deg=0.0):
    """Inverse of nidar_core.pixel_to_ground().

    Projects a flat-ground target at (dn, de) metres north/east of the drone
    into image coordinates (px, py). Returns None if behind the camera, alt <= 0,
    or outside the w x h frame.
    """
    if alt <= 0.0:
        return None
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    # Rotate world NED vector (dn, de, alt) into body frame via R^T.
    bx = (cp * cy) * dn + (cp * sy) * de + (-sp) * alt
    by = (sr * sp * cy - cr * sy) * dn + (sr * sp * sy + cr * cy) * de + (sr * cp) * alt
    bz = (cr * sp * cy + sr * sy) * dn + (cr * sp * sy - sr * cy) * de + (cr * cp) * alt

    # Undo cam_yaw_deg (reverse rotation around body z).
    a = math.radians(cam_yaw_deg)
    ca, sa = math.cos(a), math.sin(a)
    bx, by = bx * ca + by * sa, -bx * sa + by * ca

    # Undo cam_pitch_deg (reverse rotation around body y).
    a = math.radians(cam_pitch_deg)
    ca, sa = math.cos(a), math.sin(a)
    bx, bz = bx * ca - bz * sa, bx * sa + bz * ca

    if bz <= 0.0:
        return None

    f = (w / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    px = w / 2.0 + f * (by / bz)
    py = h / 2.0 - f * (bx / bz)
    if not (0.0 <= px < w and 0.0 <= py < h):
        return None
    return (px, py)


def lerp_angle(a, b, u):
    """Linearly interpolates two angles in radians along the shortest arc."""
    diff = (b - a + math.pi) % (2.0 * math.pi) - math.pi
    return a + u * diff


class TruthStream:
    """Read-only MAVLink listener for the drone's true position and attitude."""

    def __init__(self, port):
        self.m = mavutil.mavlink_connection(
            port, source_system=250, source_component=M.MAV_COMP_ID_USER1)
        self.att = collections.deque(maxlen=1200)
        self.gps = collections.deque(maxlen=600)
        self.requested = False
        self.connected = False

    def close(self):
        try:
            self.m.close()
        except Exception:
            pass

    def _request_streams(self):
        for msg_id, hz in ((30, 20), (33, 10)):
            self.m.mav.command_long_send(
                self.m.target_system, 1, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                msg_id, 1e6 / hz, 0, 0, 0, 0, 0)
        self.requested = True

    def pump(self):
        """Drains all pending packets from the truth link without blocking."""
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_srcComponent() != 1:
                continue
            k, now = msg.get_type(), time.time()
            if k == 'HEARTBEAT':
                if msg.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                    raise SystemExit('STOP: truth link is not connected to ArduPilot.')
                self.m.target_system = msg.get_srcSystem()
                self.m.target_component = 1
                self.connected = True
                if not self.requested:
                    self._request_streams()
            elif k == 'ATTITUDE':
                self.att.append((now, msg.roll, msg.pitch, msg.yaw))
            elif k == 'GLOBAL_POSITION_INT':
                self.gps.append((now, msg.lat / 1e7, msg.lon / 1e7, msg.relative_alt / 1e3))

    def state_at(self, t):
        """Returns (lat, lon, alt, roll, pitch, yaw) interpolated at time t, or None."""
        ig = bisect.bisect_left(self.gps, t, key=lambda r: r[0])
        ia = bisect.bisect_left(self.att, t, key=lambda r: r[0])
        if ig == 0 or ig >= len(self.gps) or ia == 0 or ia >= len(self.att):
            return None
        g0, g1 = self.gps[ig - 1], self.gps[ig]
        a0, a1 = self.att[ia - 1], self.att[ia]
        if (g1[0] - g0[0]) > 0.5 or (a1[0] - a0[0]) > 0.5:
            return None
        ug = (t - g0[0]) / (g1[0] - g0[0] or 1.0)
        ua = (t - a0[0]) / (a1[0] - a0[0] or 1.0)
        lat = g0[1] + ug * (g1[1] - g0[1])
        lon = g0[2] + ug * (g1[2] - g0[2])
        alt = g0[3] + ug * (g1[3] - g0[3])
        roll = a0[1] + ua * (a1[1] - a0[1])
        pitch = a0[2] + ua * (a1[2] - a0[2])
        yaw = lerp_angle(a0[3], a1[3], ua)
        return (lat, lon, alt, roll, pitch, yaw)


def simulate_frame(true_survivors, truth_state, a, rng):
    """Generates noisy (px, py, score) boxes for one simulated camera frame."""
    lat, lon, alt, roll, pitch, yaw = truth_state
    if alt < 1.0:
        return [], 0, 0, 0

    fr = LocalFrame(lat, lon)
    boxes = []
    true_sent = 0
    missed_drop = 0
    false_sent = 0

    for slat, slon in true_survivors:
        dn, de = fr.ne(slat, slon)
        proj = ground_to_pixel(
            dn, de, a.width, a.height, a.hfov, roll, pitch, yaw, alt,
            a.cam_pitch, a.cam_yaw)
        if proj is None:
            continue
        if rng.random() < a.miss_rate:
            missed_drop += 1
            continue
        px = proj[0] + rng.gauss(0.0, a.pixel_noise)
        py = proj[1] + rng.gauss(0.0, a.pixel_noise)
        px = max(0.0, min(float(a.width - 1), px))
        py = max(0.0, min(float(a.height - 1), py))
        score = rng.uniform(0.55, 0.95)
        boxes.append((px, py, score))
        true_sent += 1

    if rng.random() < a.false_rate:
        fpx = rng.uniform(0.0, float(a.width - 1))
        fpy = rng.uniform(0.0, float(a.height - 1))
        fscore = rng.uniform(0.40, 0.70)
        boxes.append((fpx, fpy, fscore))
        false_sent += 1

    return boxes, true_sent, missed_drop, false_sent


def collect_reported(log_dir, tracker, frame_ref):
    """Loads confirmed survivors from Onboard's tracker (falling back to survivors.json)."""
    rows = []
    if tracker is not None and frame_ref is not None:
        for r in tracker.confirmed():
            lat, lon = frame_ref.ll(r['n'], r['e'])
            rows.append(dict(lat=lat, lon=lon, hits=r['hits'], score=r['score']))
    json_path = os.path.join(log_dir, 'survivors.json')
    if not rows and os.path.exists(json_path):
        with open(json_path) as f:
            for r in json.load(f):
                rows.append(dict(lat=r['lat'], lon=r['lon'], hits=r['hits'], score=r['score']))
    return rows


def print_report(true_survivors, reported, match_radius, kits_dropped, allow_delivery,
                 stats, log_dir):
    fr = LocalFrame(*true_survivors[0])
    true_ne = [fr.ne(lat, lon) for lat, lon in true_survivors]
    rep_ne = [fr.ne(r['lat'], r['lon']) for r in reported]

    # Greedy closest-pair matching within match_radius.
    pairs = []
    for ti, tp in enumerate(true_ne):
        for ri, rp in enumerate(rep_ne):
            d = math.dist(tp, rp)
            if d <= match_radius:
                pairs.append((d, ti, ri))
    pairs.sort()

    matched_true = {}
    matched_rep = set()
    for d, ti, ri in pairs:
        if ti not in matched_true and ri not in matched_rep:
            matched_true[ti] = (ri, d)
            matched_rep.add(ri)

    false_rows = [r for ri, r in enumerate(reported) if ri not in matched_rep]

    print('\n=== SIMULATION REPORT ===')
    errors = []
    for ti, (lat, lon) in enumerate(true_survivors):
        if ti in matched_true:
            ri, d = matched_true[ti]
            r = reported[ri]
            errors.append(d)
            print(f'S{ti + 1} ({lat:.6f}, {lon:.6f}): FOUND   '
                  f'error={d:.2f} m  reported=({r["lat"]:.6f}, {r["lon"]:.6f})  hits={r["hits"]}')
        else:
            print(f'S{ti + 1} ({lat:.6f}, {lon:.6f}): MISSED')

    print(f'\nFound:           {len(matched_true)} / {len(true_survivors)}')
    if errors:
        print(f'Position error:  mean={sum(errors) / len(errors):.2f} m, max={max(errors):.2f} m')
    else:
        print('Position error:  N/A (no survivors found)')
    print(f'False survivors: {len(false_rows)}')
    for fi, r in enumerate(false_rows, 1):
        print(f'  F{fi} ({r["lat"]:.6f}, {r["lon"]:.6f})  hits={r["hits"]}  score={r["score"]:.2f}')
    delivery_note = 'enabled' if allow_delivery else 'disabled'
    print(f'Kits dropped:    {kits_dropped} (delivery {delivery_note})')
    print(f'Sim detections:  frames={stats["frames"]}, true_sent={stats["true_sent"]}, '
          f'missed_10pct={stats["missed_drop"]}, false_sent={stats["false_sent"]}')
    print(f'Logs saved in:   {log_dir}')


def parse_args():
    ap = options()
    ap.description = __doc__
    ap.set_defaults(port='tcp:127.0.0.1:5762')
    ap.add_argument('--survivors', default='/home/aastha/sim_test/survivors.txt',
                    help='file with true survivor lat,lon per line')
    ap.add_argument('--truth-port', default='tcp:127.0.0.1:5763',
                    help='MAVLink port for reading true position and attitude')
    ap.add_argument('--width', type=int, default=1920, help='picture width, pixels')
    ap.add_argument('--height', type=int, default=1080, help='picture height, pixels')
    ap.add_argument('--fps', type=float, default=5.0, help='simulated camera frames per second')
    ap.add_argument('--pixel-noise', type=float, default=4.0, help='pixel noise std dev')
    ap.add_argument('--miss-rate', type=float, default=0.10, help='chance to miss a visible person')
    ap.add_argument('--false-rate', type=float, default=0.08, help='chance of a false box per frame')
    ap.add_argument('--match-radius', type=float, default=6.0, help='metres to match report to truth')
    ap.add_argument('--seed', type=int, default=None, help='random seed for repeatable runs')
    return ap.parse_args()


def main():
    a = parse_args()
    require_local_sim_port(a.port, '--port')
    require_local_sim_port(a.truth_port, '--truth-port')
    if a.port == a.truth_port:
        raise SystemExit('STOP: --port and --truth-port must be different TCP/UDP endpoints.')
    if a.fps <= 0:
        raise SystemExit('STOP: --fps must be > 0.')

    a.survivors = os.path.expanduser(a.survivors)
    a.log = os.path.expanduser(a.log)
    true_survivors = read_survivors(a.survivors)
    rng = random.Random(a.seed)
    log_dir = new_log(a.log)

    print(f'Loaded {len(true_survivors)} survivors from {a.survivors}', flush=True)
    print(f'Mission software port: {a.port} (allow_delivery={a.allow_delivery})', flush=True)
    print(f'Ground-truth port:     {a.truth_port}', flush=True)
    print(f'Camera: {a.width}x{a.height}, hfov={a.hfov} deg, '
          f'noise={a.pixel_noise} px, miss={a.miss_rate:.0%}, false={a.false_rate:.0%}/frame, '
          f'fps={a.fps}', flush=True)
    print(f'Logs:   {log_dir}', flush=True)

    truth = TruthStream(a.truth_port)
    ob = Onboard(a, log_dir)

    frame_period = 1.0 / a.fps
    capture_delay = max(a.latency, 0.15)
    next_frame_at = time.time()
    saw_flight = False
    kits_dropped = 0
    last_tracker = None
    last_frame_ref = None
    stats = dict(frames=0, true_sent=0, missed_drop=0, false_sent=0)

    print('Waiting for ArduCopter simulator (start/arm in Mission Planner or MAVProxy)...', flush=True)
    try:
        while True:
            ob.step()
            truth.pump()
            if ob.armed:
                saw_flight = True
            if ob.used > kits_dropped:
                kits_dropped = ob.used
            if ob.plan is not None:
                last_frame_ref = ob.plan['frame']
                last_tracker = ob.tracker

            now = time.time()
            if now >= next_frame_at:
                next_frame_at = max(now, next_frame_at + frame_period)
                t_capture = now - capture_delay
                truth_state = truth.state_at(t_capture)
                if truth_state is not None:
                    boxes, ts, md, fs = simulate_frame(true_survivors, truth_state, a, rng)
                    stats['frames'] += 1
                    stats['true_sent'] += ts
                    stats['missed_drop'] += md
                    stats['false_sent'] += fs
                    # Pass capture timestamp shifted by Onboard's latency setting so
                    # Onboard matches the picture against the right GPS/attitude sample.
                    ob.on_detections(t_capture + a.latency, a.width, a.height, boxes)

            if saw_flight and not ob.armed:
                print('Drone landed; finishing simulation report.', flush=True)
                break
    except KeyboardInterrupt:
        print('\nInterrupted; printing report for data collected so far.', flush=True)
    finally:
        truth.close()
        try:
            ob.m.close()
        except Exception:
            pass

    reported = collect_reported(log_dir, last_tracker, last_frame_ref)
    print_report(true_survivors, reported, a.match_radius, kits_dropped,
                 a.allow_delivery, stats, log_dir)


if __name__ == '__main__':
    main()
