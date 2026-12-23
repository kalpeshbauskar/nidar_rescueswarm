#!/usr/bin/env python3
"""Referee: compare what the drones FOUND with where the survivors really were.

    python3 score_mission.py [run folder]     (default: latest_run)

Marks follow NIDAR rulebook 2026-27 v2.2, phase 4D: 25 per geotagged survivor and
20/14/8 per kit within 1/2/3 m. The rulebook gives no distance for a "correct"
geotag, so 3 m is OUR assumption (--geotag).
"""
import argparse, json, math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ap = argparse.ArgumentParser()
ap.add_argument("run", nargs="?", type=Path, default=ROOT / "latest_run")
ap.add_argument("--geotag", type=float, default=3.0)
a = ap.parse_args()
cfg = json.loads((ROOT / "config.json").read_text())
truth = {p["name"]: (p.get("body_north", p["north"]), p.get("body_east", p["east"])) for p in cfg["profiles"][cfg["active_profile"]]["survivors"]}
res = a.run / "mission-result.json"
if not res.exists():
    raise SystemExit(f"{res} not found. Did the mission finish?")
res = json.loads(res.read_text())
found, false, kits, wasted = {}, 0, {}, 0
for c in res["controllers"]:
    if c.get("error"):
        print(f"Drone {c['drone']} stopped early: {c['error']}")
    shown = {e["target"] for e in map(json.loads, (a.run / f"drone{c['drone']}-events.jsonl").read_text().splitlines())
             if e.get("event") == "camera_detection"}
    for k, d in enumerate(c["detections"]):
        if k not in shown or d.get("rejected"):
            continue                              # never confirmed, or thrown out after the close look
        name, dist = min(((s, math.hypot(d["n"] - n, d["e"] - e)) for s, (n, e) in truth.items()), key=lambda x: x[1])
        if dist <= a.geotag:
            found[name] = min(dist, found.get(name, 9e9))
        else:
            false += 1
    for drop in c["drops"]:
        pos = res["physical_poses"].get(drop["parcel"])   # where the kit really came to rest
        if not pos:
            continue
        name, dist = min(((s, math.hypot(pos[1] - n, pos[0] - e)) for s, (n, e) in truth.items()), key=lambda x: x[1])
        if dist > 10:
            wasted += 1                           # dropped where nobody was
            continue
        kits[name] = min(dist, kits.get(name, 9e9))
print(f"\nLayout seed: {cfg.get('scene', {}).get('seed', 'fixed layout')}")
pts = 0
for name in sorted(truth, key=lambda s: int(s.split("_")[1])):
    z = kits.get(name, 9e9)
    k = 20 if z <= 1 else 14 if z <= 2 else 8 if z <= 3 else 0
    pts += k + (25 if name in found else 0)
    print(f"  {name:12s} " + (f"found, geotag off by {found[name]:.1f} m" if name in found else "MISSED".ljust(26)).ljust(28) +
          (f" kit {z:.1f} m away, {k} marks" if name in kits else " no kit"))
print(f"\nFound {len(found)}/{len(truth)}   False alarms {false}   Kits in zone {sum(z <= 3 for z in kits.values())}   Kits wasted {wasted}   "
      f"Marks {pts}/{45 * len(truth)}")
