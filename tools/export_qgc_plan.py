#!/usr/bin/env python3
"""Export the NIDAR search lawnmower pattern to a QGroundControl .plan file.

Coordinate conversion uses a flat-earth equirectangular approximation around
the specified home coordinate (matching ``mission.py`` with R = 6,371,000 m):
    dlat_deg = degrees(north_m / R_EARTH)
    dlon_deg = degrees(east_m / (R_EARTH * cos(radians(home_lat))))

At the NIDAR search-field scale (~300 m x 300 m), flat-earth error relative to
WGS-84 geodesics is < 0.01 m, which is negligible compared to standard GNSS
accuracy (~1.5-2.5 m).
"""

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from simulation.dual.search_pattern import generate_lawnmower_route
from simulation.hardware.config import get_phase1_performance_summary

R_EARTH_M = 6371000.0
DEFAULT_CONFIG_PATH = REPO_ROOT / "simulation" / "dual" / "config.json"
FENCE_MARGIN_M = 20.0
MAX_ENDURANCE_FRACTION = 0.60


def local_ne_to_latlon(
    north_m: float,
    east_m: float,
    home_lat: float,
    home_lon: float,
) -> Tuple[float, float]:
    """Convert local North/East metres to WGS-84 lat/lon using flat-earth approximation."""
    lat = home_lat + math.degrees(north_m / R_EARTH_M)
    lon = home_lon + math.degrees(east_m / (R_EARTH_M * math.cos(math.radians(home_lat))))
    return lat, lon


def compute_path_length_m(route_ne: List[Tuple[float, float]]) -> Tuple[float, float]:
    """Return (horizontal_total_m, pattern_only_m) including transit from/to home (0, 0)."""
    if not route_ne:
        return 0.0, 0.0
    pattern_m = 0.0
    for (n0, e0), (n1, e1) in zip(route_ne, route_ne[1:]):
        pattern_m += math.hypot(n1 - n0, e1 - e0)
    to_first = math.hypot(route_ne[0][0], route_ne[0][1])
    to_home = math.hypot(route_ne[-1][0], route_ne[-1][1])
    return to_first + pattern_m + to_home, pattern_m


def estimate_flight_time_sec(
    horizontal_path_m: float,
    speed_mps: float,
    alt_m: float,
    climb_speed_mps: float = 1.5,
    descent_speed_mps: float = 1.0,
) -> float:
    """Estimate mission flight time (takeoff climb + horizontal route + landing descent)."""
    horiz_s = horizontal_path_m / speed_mps
    climb_s = alt_m / climb_speed_mps
    desc_s = alt_m / descent_speed_mps
    return horiz_s + climb_s + desc_s


def load_zone_for_drone(drone_num: int, config_path: Path = DEFAULT_CONFIG_PATH) -> Dict[str, float]:
    """Load the configured search zone dictionary for drone 1 or drone 2."""
    cfg = json.loads(config_path.read_text(encoding="utf-8"))
    zones = cfg.get("zones", [])
    idx = drone_num - 1
    if not (0 <= idx < len(zones)):
        raise ValueError(f"Zone for drone {drone_num} not found in {config_path}")
    return zones[idx]


def build_qgc_plan(
    drone_num: int,
    home_lat: float,
    home_lon: float,
    alt_m: float = 25.0,
    speed_mps: float = 5.0,
    scale: float = 1.0,
    fence_margin_m: float = FENCE_MARGIN_M,
    max_altitude_m: Optional[float] = None,
    config_path: Path = DEFAULT_CONFIG_PATH,
) -> Tuple[Dict[str, object], Dict[str, float]]:
    """Build a QGroundControl .plan JSON dictionary and flight metrics."""
    if drone_num not in (1, 2):
        raise ValueError(f"--drone must be 1 or 2, got {drone_num}")
    if alt_m <= 0:
        raise ValueError(f"--alt must be positive, got {alt_m}")
    if speed_mps <= 0:
        raise ValueError(f"--speed must be positive, got {speed_mps}")
    if scale <= 0:
        raise ValueError(f"--scale must be positive, got {scale}")

    drone_index = drone_num - 1
    zone = load_zone_for_drone(drone_num, config_path=config_path)
    route_ne = generate_lawnmower_route(drone_index, zone, scale=scale)

    if max_altitude_m is None:
        max_altitude_m = round(alt_m + 15.0, 1)

    items: List[Dict[str, object]] = []
    jump_id = 1

    def _simple_item(command: int, frame: int, params: List[Optional[float]], alt: Optional[float] = None) -> Dict[str, object]:
        nonlocal jump_id
        item: Dict[str, object] = {
            "AMSLAltAboveTerrain": None,
            "Altitude": alt,
            "AltitudeMode": 1,
            "autoContinue": True,
            "command": command,
            "doJumpId": jump_id,
            "frame": frame,
            "params": params,
            "type": "SimpleItem",
        }
        jump_id += 1
        return item

    # 1. MAV_CMD_NAV_TAKEOFF (22), MAV_FRAME_GLOBAL_RELATIVE_ALT (3)
    items.append(_simple_item(22, 3, [0, 0, 0, None, home_lat, home_lon, alt_m], alt=alt_m))
    # 2. MAV_CMD_DO_CHANGE_SPEED (178), MAV_FRAME_MISSION (2), groundspeed type=1
    items.append(_simple_item(178, 2, [1, speed_mps, -1, 0, 0, 0, 0], alt=None))
    # 3. MAV_CMD_NAV_WAYPOINT (16) for each lawnmower vertex
    for north_m, east_m in route_ne:
        lat, lon = local_ne_to_latlon(north_m, east_m, home_lat, home_lon)
        items.append(_simple_item(16, 3, [0, 0, 0, None, lat, lon, alt_m], alt=alt_m))
    # 4. MAV_CMD_NAV_RETURN_TO_LAUNCH (20), MAV_FRAME_MISSION (2)
    items.append(_simple_item(20, 2, [0, 0, 0, 0, 0, 0, 0], alt=None))

    # Geofence inclusion polygon: pattern bounding box + margin (always includes home)
    norths = [p[0] for p in route_ne] + [0.0]
    easts = [p[1] for p in route_ne] + [0.0]
    n_min = min(norths) - fence_margin_m
    n_max = max(norths) + fence_margin_m
    e_min = min(easts) - fence_margin_m
    e_max = max(easts) + fence_margin_m

    fence_corners_ne = [
        (n_min, e_min),
        (n_min, e_max),
        (n_max, e_max),
        (n_max, e_min),
    ]
    fence_polygon = [
        list(local_ne_to_latlon(n, e, home_lat, home_lon))
        for n, e in fence_corners_ne
    ]

    horiz_total_m, pattern_only_m = compute_path_length_m(route_ne)
    max_wp_dist_m = max((math.hypot(n, e) for n, e in route_ne), default=0.0)
    min_gf_hor_dist_m = max_wp_dist_m + 30.0
    est_time_sec = estimate_flight_time_sec(horiz_total_m, speed_mps, alt_m)
    p1_summary = get_phase1_performance_summary()
    est_endurance_sec = float(p1_summary["hover_endurance_sec"])
    endurance_pct = (est_time_sec / est_endurance_sec) * 100.0

    plan: Dict[str, object] = {
        "fileType": "Plan",
        "geoFence": {
            "circles": [],
            "maxAltitude": max_altitude_m,
            "polygons": [
                {
                    "inclusion": True,
                    "polygon": fence_polygon,
                    "version": 1,
                }
            ],
            "version": 2,
        },
        "groundStation": "QGroundControl",
        "mission": {
            "cruiseSpeed": speed_mps,
            "firmwareType": 12,
            "globalPlanAltitudeMode": 1,
            "hoverSpeed": speed_mps,
            "items": items,
            "plannedHomePosition": [home_lat, home_lon, 0.0],
            "vehicleType": 2,
            "version": 2,
        },
        "rallyPoints": {
            "points": [],
            "version": 2,
        },
        "version": 1,
    }

    metrics = {
        "waypoint_count": len(route_ne),
        "item_count": len(items),
        "pattern_length_m": round(pattern_only_m, 2),
        "total_path_length_m": round(horiz_total_m, 2),
        "estimated_time_sec": round(est_time_sec, 1),
        "estimated_time_min": round(est_time_sec / 60.0, 2),
        "phase1_endurance_sec": round(est_endurance_sec, 1),
        "phase1_endurance_min": round(est_endurance_sec / 60.0, 2),
        "endurance_fraction_pct": round(endurance_pct, 1),
        "max_altitude_m": max_altitude_m,
        "max_wp_dist_m": round(max_wp_dist_m, 2),
        "min_gf_max_hor_dist_m": round(min_gf_hor_dist_m, 2),
        "fence_bounds_ne_m": (n_min, n_max, e_min, e_max),
    }
    return plan, metrics


def main() -> int:
    parser = argparse.ArgumentParser(description="Export NIDAR search route as a QGroundControl .plan file.")
    parser.add_argument("--drone", type=int, choices=(1, 2), required=True, help="Drone number (1 or 2).")
    parser.add_argument("--home-lat", type=float, required=True, help="Home latitude (deg).")
    parser.add_argument("--home-lon", type=float, required=True, help="Home longitude (deg).")
    parser.add_argument("--alt", type=float, default=25.0, help="Relative mission altitude in metres (default: 25).")
    parser.add_argument("--speed", type=float, default=5.0, help="Cruise speed in m/s (default: 5).")
    parser.add_argument("--scale", type=float, default=1.0, help="Pattern scale factor (default: 1.0).")
    parser.add_argument("--out", type=Path, required=True, help="Output .plan file path.")
    parser.add_argument("--force", action="store_true", help="Write plan even if estimated time exceeds 60%% of Phase-1 endurance.")
    args = parser.parse_args()

    plan, m = build_qgc_plan(
        drone_num=args.drone,
        home_lat=args.home_lat,
        home_lon=args.home_lon,
        alt_m=args.alt,
        speed_mps=args.speed,
        scale=args.scale,
    )

    print(f"Drone {args.drone} | scale={args.scale} | alt={args.alt} m | speed={args.speed} m/s")
    print(f"Waypoints        : {m['waypoint_count']} (+TAKEOFF, DO_CHANGE_SPEED, RTL = {m['item_count']} items)")
    print(f"Pattern length   : {m['pattern_length_m']:.1f} m")
    print(f"Total path length: {m['total_path_length_m']:.1f} m (incl. home transit)")
    print(f"Est. flight time : {m['estimated_time_min']:.2f} min ({m['estimated_time_sec']:.1f} s) [ESTIMATE]")
    print(
        f"Phase-1 endurance: {m['phase1_endurance_min']:.2f} min ({m['phase1_endurance_sec']:.1f} s) "
        f"at 80% usable capacity [SIMULATION_DERIVED / ESTIMATE]"
    )
    print(f"Endurance usage  : {m['endurance_fraction_pct']:.1f}% (limit: {MAX_ENDURANCE_FRACTION*100:.0f}%)")
    print(f"Geofence max alt : {m['max_altitude_m']:.1f} m | margin: {FENCE_MARGIN_M:.1f} m")
    print(f"Max WP dist home : {m['max_wp_dist_m']:.2f} m -> min GF_MAX_HOR_DIST (+30m margin): {m['min_gf_max_hor_dist_m']:.2f} m")

    if m["estimated_time_sec"] > MAX_ENDURANCE_FRACTION * m["phase1_endurance_sec"] and not args.force:
        print(
            f"REFUSED: estimated mission time ({m['estimated_time_min']:.2f} min) exceeds "
            f"{MAX_ENDURANCE_FRACTION*100:.0f}% of Phase-1 estimated endurance "
            f"({MAX_ENDURANCE_FRACTION * m['phase1_endurance_min']:.2f} min). Use --force to override.",
            file=sys.stderr,
        )
        return 1

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(plan, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
