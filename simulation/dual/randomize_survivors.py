#!/usr/bin/env python3
"""Put the survivors somewhere new before a TEST flight.

    python3 randomize_survivors.py              new layout (prints its seed)
    python3 randomize_survivors.py --seed 42    the same layout again, to replay a failure

This does not train the model. It stops the mission from passing by memorising
one fixed layout, which matches the NIDAR rule that positions are undisclosed.
Only build_world.py and score_mission.py may use these positions.
"""
import argparse, json, math, random, time
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
CONFIG = ROOT / "config.json"
HULLS = ROOT.parent / "vision_data/human_hulls.npz"

ap = argparse.ArgumentParser()
ap.add_argument("--seed", type=int)
ap.add_argument("--count", type=int, default=10, help="NIDAR: up to 10")
ap.add_argument("--min-gap", type=float, default=8.0, help="smallest distance between two survivors, metres")
ap.add_argument("--lying", type=float, default=0.5, help="share of survivors lying down")
ap.add_argument("--ground", default="random", help="random, grass, mud, sand, concrete, water, brown_water, sim_blue")
ap.add_argument("--clutter", type=int, default=150, help="boxes and barrels that are not people")
a = ap.parse_args()
seed = a.seed if a.seed is not None else int(time.time()) % 1_000_000
rng = random.Random(seed)
hulls = dict(np.load(HULLS))
cfg = json.loads(CONFIG.read_text())
prof = cfg["profiles"][cfg["active_profile"]]
zones = prof["zones"]
E0, E1 = min(z["east_min"] for z in zones) + 5, max(z["east_max"] for z in zones) - 5
N0, N1 = min(z["north_min"] for z in zones) + 5, max(z["north_max"] for z in zones) - 5
# mission.py ignores sightings within 12 m of the launch pad, so keep a clear 20 m there
people = []
for _ in range(100000):
    if len(people) == a.count:
        break
    e, n = rng.uniform(E0, E1), rng.uniform(N0, N1)
    if math.hypot(e, n + 5) < 20 or any(math.hypot(e - p["east"], n - p["north"]) < a.min_gap for p in people):
        continue
    model = rng.choice(sorted(hulls))
    pitch = rng.choice([-1, 1]) * math.pi / 2 if rng.random() < a.lying else 0.0
    h = hulls[model]                              # rest the body on the ground after tipping it over
    z = -float((-math.sin(pitch) * h[:, 0] + math.cos(pitch) * h[:, 2]).min()) + 0.01
    # the model's origin is at the feet; the scorer must measure to the middle of the body
    bx, by, yaw = float((math.cos(pitch) * h[:, 0] + math.sin(pitch) * h[:, 2]).mean()), float(h[:, 1].mean()), rng.uniform(-math.pi, math.pi)
    be, bn = e + bx * math.cos(yaw) - by * math.sin(yaw), n + bx * math.sin(yaw) + by * math.cos(yaw)
    i = len(people) + 1
    people.append({"id": i, "name": f"survivor_{i}", "east": round(e, 2), "north": round(n, 2), "z": round(z, 3),
                   "pitch": round(pitch, 4), "yaw": round(yaw, 3), "model": model,
                   "body_east": round(be, 2), "body_north": round(bn, 2),
                   "sector": 1 if e < 0 else 2})
if len(people) < a.count:
    raise SystemExit("Could not fit everyone. Use a smaller --min-gap.")
prof["survivors"] = people
cfg["scene"] = {"seed": seed, "ground": a.ground, "clutter": a.clutter}
CONFIG.write_text(json.dumps(cfg, indent=2) + "\n")
print(f"SURVIVOR SEED {seed}: {len(people)} people, {sum(p['pitch'] != 0 for p in people)} lying, "
      f"{sum(p['east'] < 0 for p in people)} west / {sum(p['east'] >= 0 for p in people)} east")
