#!/usr/bin/env python3
"""Photograph random survivors in Gazebo and write YOLO labels automatically.

No PX4, no ROS and no flying: a bare camera with the same lens, size and tilt as
the drone camera is moved to random places above random survivors. Every image has
new survivor positions, headings and postures. Every --per-world images, the ground,
light and clutter change too.

The simulator's true positions are used here ONLY to write training labels.
The detector that flies never sees them.

    python3 training/capture_sim_dataset.py --out datasets/sim_aerial --images 1500
    python3 training/capture_sim_dataset.py --out /tmp/look --images 8 --preview
"""
import argparse, math, os, subprocess, sys, threading, time
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))
from simulation.scenery import clutter, ground_plane, ground_texture
HUMANS = REPO / "simulation/imported/humans"
W, H, HFOV = 1280, 960, math.radians(63.0)      # must match build_world.py
MOUNT_PITCH = 1.3090                             # 75 deg down = 15 deg forward of straight down
F = W / (2 * math.tan(HFOV / 2))
HALF = 60.0                                      # half size of the capture ground, metres
N_PEOPLE, N_CLUTTER = 8, 45


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (f(a) for a in (r, p, y) for f in (math.cos, math.sin))
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


def quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (f(a / 2) for a in (r, p, y) for f in (math.cos, math.sin))
    return (cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy)


def build_world(path, rng, models, engine):
    tex = path.with_suffix(".png")
    kind = ground_texture(tex, rng)
    sun = rng.uniform(0.55, 1.0)
    d = (rng.uniform(-.8, .8), rng.uniform(-.8, .8), -1.0)
    amb = rng.uniform(.35, .75)
    parts = [f"""<?xml version="1.0"?><sdf version="1.9"><world name="capture">
<physics name="p" type="ode"><max_step_size>0.02</max_step_size><real_time_factor>0</real_time_factor></physics>
<gravity>0 0 0</gravity>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>{engine}</render_engine></plugin>
<scene><ambient>{amb} {amb} {amb} 1</ambient><background>.6 .7 .9 1</background><shadows>true</shadows></scene>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 50 0 0 0</pose>
<diffuse>{sun} {sun} {sun*.95} 1</diffuse><specular>.1 .1 .1 1</specular><direction>{d[0]} {d[1]} {d[2]}</direction></light>
{ground_plane("ground", tex, 0, 0, 2*HALF+80, 2*HALF+80)}
<model name="cam"><static>true</static><pose>0 0 25 0 {MOUNT_PITCH} 0</pose><link name="l">
<sensor name="c" type="camera"><topic>/capture/image</topic><update_rate>20</update_rate><always_on>1</always_on>
<camera><horizontal_fov>{HFOV}</horizontal_fov><image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>
<clip><near>.05</near><far>350</far></clip></camera></sensor></link></model>"""]
    for i, m in enumerate(models):
        parts.append(f'<model name="person_{i}"><static>true</static><pose>0 {i} 0 0 0 0</pose>'
                     f'<include merge="true"><uri>model://{m}</uri></include></model>')
    for i in range(N_CLUTTER):
        parts.append(clutter(f"clutter_{i}", rng, *rng.uniform(-HALF, HALF, 2)))
    parts.append("</world></sdf>")
    path.write_text("\n".join(parts))
    return kind


def person_box(hull, pos, rot, cam_pos, cam_rot):
    """Tight pixel box around one person, or None if not usefully visible."""
    p = ((hull @ rot.T + pos) - cam_pos) @ cam_rot
    if (p[:, 0] < 0.3).any():
        return None
    u, v = (W - 1) / 2 - F * p[:, 1] / p[:, 0], (H - 1) / 2 - F * p[:, 2] / p[:, 0]
    x1, y1, x2, y2 = u.min(), v.min(), u.max(), v.max()
    full = (x2 - x1) * (y2 - y1)
    x1, x2, y1, y2 = max(x1, 0), min(x2, W - 1), max(y1, 0), min(y2, H - 1)
    if x2 - x1 < 4 or y2 - y1 < 4 or (x2 - x1) * (y2 - y1) < 0.4 * full:
        return None
    return x1, y1, x2, y2


def overlap(a, b):
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    return w > 0 and h > 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--images", type=int, default=1500)
    ap.add_argument("--per-world", type=int, default=50, help="new ground, light and clutter after this many images")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--alt", type=float, nargs=2, default=(4, 30), help="lowest and highest camera height, metres")
    ap.add_argument("--val", type=float, default=0.15, help="share of WORLDS (not images) kept for validation")
    ap.add_argument("--engine", default="ogre2", choices=["ogre2", "ogre"], help="use ogre if ogre2 gives black pictures or crashes")
    ap.add_argument("--preview", action="store_true", help="also save copies with the boxes drawn")
    a = ap.parse_args()

    os.environ.setdefault("GZ_IP", "127.0.0.1")
    os.environ["GZ_PARTITION"] = f"nidar_capture_{os.getpid()}"   # cannot collide with a running mission
    os.environ["GZ_SIM_RESOURCE_PATH"] = f"{HUMANS}:{os.environ.get('GZ_SIM_RESOURCE_PATH', '')}"
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.boolean_pb2 import Boolean

    hulls = dict(np.load(REPO / "simulation/vision_data/human_hulls.npz"))
    rng = np.random.default_rng(a.seed)
    out = a.out.resolve()
    tmp = out / "_worlds"
    tmp.mkdir(parents=True, exist_ok=True)

    lock, latest = threading.Condition(), {"n": 0, "msg": None}

    def on_image(m):
        with lock:
            latest["n"] += 1
            latest["msg"] = m
            lock.notify_all()

    poses = {}
    node = Node()
    node.subscribe(Image, "/capture/image", on_image)
    node.subscribe(Pose_V, "/world/capture/pose/info", lambda m: poses.update(
        {p.name: (p.position.x, p.position.y, p.position.z) for p in m.pose}))
    done = people = 0
    n_worlds = math.ceil(a.images / a.per_world)
    for wi in range(n_worlds):
        split = "val" if wi < round(n_worlds * a.val) else "train"
        for k in ("images", "labels"):
            (out / k / split).mkdir(parents=True, exist_ok=True)
        names = [str(rng.choice(list(hulls))) for _ in range(N_PEOPLE)]
        wpath = tmp / f"w{a.seed}_{wi}.sdf"
        kind = build_world(wpath, rng, names, a.engine)
        log = open(tmp / "gz.log", "w")
        cmd = ["gz", "sim", "-s", "-r", "--render-engine", a.engine, str(wpath)]
        gz = subprocess.Popen(cmd + (["--headless-rendering"] if os.environ.get("GZ_HEADLESS") else []),
                              stdout=log, stderr=log, start_new_session=True)
        try:
            start = latest["n"]
            t0 = time.time()
            while latest["n"] < start + 3:
                if time.time() - t0 > 90 or gz.poll() is not None:
                    sys.exit(f"Gazebo sent no camera pictures. Read {tmp/'gz.log'}")
                time.sleep(.2)
            for _ in range(min(a.per_world, a.images - done)):
                alt = rng.uniform(*a.alt) if rng.random() < .5 else rng.uniform(18, max(18.1, a.alt[1]))
                cpos = np.array([*rng.uniform(-HALF + 25, HALF - 25, 2), alt])
                cr, cp, cy = rng.normal(0, .06), MOUNT_PITCH + rng.normal(0, .10), rng.uniform(-math.pi, math.pi)
                crot = rpy(cr, cp, cy)
                req = Pose_V()

                def add(name, pos, r, p, y):
                    m = req.pose.add()
                    m.name = name
                    m.position.x, m.position.y, m.position.z = map(float, pos)
                    m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = quat(r, p, y)
                add("cam", cpos, cr, cp, cy)
                boxes, n_show = [], int(rng.choice([0, 1, 1, 2, 3, 5]))   # some frames are empty on purpose
                centre = cpos[:2] + math.tan(math.pi/2 - MOUNT_PITCH) * alt * np.array([math.cos(cy), math.sin(cy)])
                for i, nm in enumerate(names):
                    yaw = rng.uniform(-math.pi, math.pi)
                    lying = rng.random() < .45
                    r, p = (0.0, float(rng.choice([-1, 1])) * math.pi/2) if lying else (0.0, 0.0)
                    if i < n_show:
                        reach = .62 * alt
                        xy = centre + rng.uniform(-reach, reach, 2)
                    else:
                        xy = np.array([500.0 + 5 * i, 500.0])
                    rot = rpy(r, p, yaw)
                    z = -(hulls[nm] @ rot.T)[:, 2].min() + .01        # rest on the ground
                    pos = np.array([*xy, z])
                    add(f"person_{i}", pos, r, p, yaw)
                    if i < n_show:
                        b = person_box(hulls[nm], pos, rot, cpos, crot)
                        if b:
                            boxes.append(b)
                for _try in range(5):            # a busy computer can answer late
                    ok, rep = node.request("/world/capture/set_pose_vector", req, Pose_V, Boolean, 4000)
                    if ok and rep.data:
                        break
                else:
                    sys.exit("Gazebo refused to move the models")
                with lock:                       # skip frames rendered before the move
                    n0 = latest["n"]
                    if not lock.wait_for(lambda: latest["n"] >= n0 + 3, 20):
                        sys.exit("Camera stopped")
                    m = latest["msg"]
                want = {p.name: (p.position.x, p.position.y, p.position.z) for p in req.pose}
                t1 = time.time()                 # a label is only true if Gazebo really moved everything
                while any(np.linalg.norm(np.subtract(poses.get(k, (1e9,)*3), v)) > .02 for k, v in want.items()):
                    if time.time() - t1 > 5:
                        sys.exit("Gazebo did not move the models, so labels would be wrong. Stopping.")
                    time.sleep(.02)
                img = cv2.cvtColor(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3), cv2.COLOR_RGB2BGR)
                if any(overlap(x, y) for i, x in enumerate(boxes) for y in boxes[:i]):
                    continue                     # hidden people make wrong labels
                stem = f"sim_s{a.seed}_{done:05d}"
                cv2.imwrite(str(out / "images" / split / f"{stem}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
                (out / "labels" / split / f"{stem}.txt").write_text("".join(
                    f"0 {(b[0]+b[2])/2/W:.6f} {(b[1]+b[3])/2/H:.6f} {(b[2]-b[0])/W:.6f} {(b[3]-b[1])/H:.6f}\n" for b in boxes))
                if a.preview:
                    (out / "preview").mkdir(exist_ok=True)
                    for b in boxes:
                        cv2.rectangle(img, (int(b[0])-2, int(b[1])-2), (int(b[2])+2, int(b[3])+2), (0, 255, 255), 1)
                    cv2.putText(img, f"{alt:.0f} m {kind}", (10, 30), 0, 1, (255, 255, 255), 2)
                    cv2.imwrite(str(out / "preview" / f"{stem}.jpg"), img)
                done += 1
                people += len(boxes)
        finally:
            os.killpg(gz.pid, 9)
            gz.wait()
        print(f"world {wi+1}/{n_worlds} ({kind}, {split}): {done} images, {people} people", flush=True)
    if done < a.images * .5:
        print("WARNING: many pictures were skipped; close other programs and run again")
    (out / "data.yaml").write_text(f"path: {out}\ntrain: images/train\nval: images/val\nnc: 1\nnames:\n  0: person\n")
    print(f"Done: {done} images, {people} labelled people in {out}")
    os._exit(0)                                  # gz transport threads can hang at exit


if __name__ == "__main__":
    main()
