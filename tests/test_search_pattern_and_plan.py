"""Tests for Task C: shared lawnmower search pattern and QGC .plan exporter."""

import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from simulation.dual.search_pattern import generate_lawnmower_route
from tools.export_qgc_plan import (
    build_qgc_plan,
    load_zone_for_drone,
    local_ne_to_latlon,
)


def _legacy_mission_route(drone_index: int, zone: dict):
    """Exact copy of the original lines 798-810 from simulation/dual/mission.py."""
    route = []
    num_lanes = 5
    lane_width = (zone["east_max"] - zone["east_min"]) / num_lanes
    for k in range(num_lanes):
        if drone_index == 0:
            east = zone["east_max"] - (k + 0.5) * lane_width
        else:
            east = zone["east_min"] + (k + 0.5) * lane_width
        start, end = (-144, 144) if k % 2 == 0 else (144, -144)
        route.extend([(start, east), (end, east)])
    return route


def _point_in_polygon(lat: float, lon: float, polygon: list) -> bool:
    """Ray-casting point-in-polygon check for (lat, lon) pairs."""
    inside = False
    n = len(polygon)
    j = n - 1
    for i in range(n):
        yi, xi = polygon[i]
        yj, xj = polygon[j]
        if ((yi > lat) != (yj > lat)) and (
            lon < (xj - xi) * (lat - yi) / (yj - yi) + xi
        ):
            inside = not inside
        j = i
    return inside


def test_route_matches_legacy_point_for_point_both_drones():
    for drone_index in (0, 1):
        zone = load_zone_for_drone(drone_index + 1)
        old = _legacy_mission_route(drone_index, zone)
        new = generate_lawnmower_route(drone_index, zone)
        assert new == old, f"Drone {drone_index + 1} route mismatch: {new} != {old}"
        assert len(new) == 10


def test_mission_py_imports_search_pattern():
    mission_src = (REPO_ROOT / "simulation" / "dual" / "mission.py").read_text(encoding="utf-8")
    assert "from simulation.dual.search_pattern import generate_lawnmower_route" in mission_src
    assert "self.route.extend(generate_lawnmower_route(self.i, self.z, num_lanes=num_lanes))" in mission_src


@pytest.mark.parametrize("drone_num", [1, 2])
@pytest.mark.parametrize("scale", [0.15, 1.0])
def test_exported_qgc_plan_reload_and_geofence(tmp_path: Path, drone_num: int, scale: float):
    home_lat = 47.397971057728974
    home_lon = 8.546163739800146
    alt_m = 25.0
    out_file = tmp_path / f"drone{drone_num}_s{scale}.plan"

    res = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "tools" / "export_qgc_plan.py"),
            "--drone", str(drone_num),
            "--home-lat", str(home_lat),
            "--home-lon", str(home_lon),
            "--alt", str(alt_m),
            "--speed", "5.0",
            "--scale", str(scale),
            "--out", str(out_file),
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "Wrote" in res.stdout
    data = json.loads(out_file.read_text(encoding="utf-8"))

    assert data["fileType"] == "Plan"
    assert data["version"] == 1
    items = data["mission"]["items"]

    # TAKEOFF + DO_CHANGE_SPEED + 10 waypoints + RTL = 13 items
    assert len(items) == 13
    assert items[0]["command"] == 22   # MAV_CMD_NAV_TAKEOFF
    assert items[1]["command"] == 178  # MAV_CMD_DO_CHANGE_SPEED
    assert items[-1]["command"] == 20  # MAV_CMD_NAV_RETURN_TO_LAUNCH

    wp_items = [it for it in items if it["command"] == 16]
    assert len(wp_items) == 10

    fence = data["geoFence"]
    assert fence["maxAltitude"] > alt_m
    poly = fence["polygons"][0]["polygon"]
    assert fence["polygons"][0]["inclusion"] is True

    # Home must be inside the geofence
    assert _point_in_polygon(home_lat, home_lon, poly)

    # Every waypoint must match target altitude and be strictly inside the geofence
    for wp in wp_items:
        lat, lon, alt = wp["params"][4], wp["params"][5], wp["params"][6]
        assert math.isclose(alt, alt_m, abs_tol=1e-6)
        assert _point_in_polygon(lat, lon, poly), f"WP ({lat}, {lon}) outside geofence!"


def test_exporter_refuses_over_60pct_endurance(tmp_path: Path):
    out_file = tmp_path / "too_slow.plan"
    # Very slow speed (0.5 m/s) pushes full-scale mission far above 60% of 43.16 min endurance
    res = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "tools" / "export_qgc_plan.py"),
            "--drone", "1",
            "--home-lat", "47.397971",
            "--home-lon", "8.546164",
            "--alt", "25.0",
            "--speed", "0.5",
            "--scale", "1.0",
            "--out", str(out_file),
        ],
        capture_output=True,
        text=True,
    )
    assert res.returncode != 0
    assert "REFUSED" in res.stderr
    assert not out_file.exists()

    # With --force it must succeed
    res_force = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "tools" / "export_qgc_plan.py"),
            "--drone", "1",
            "--home-lat", "47.397971",
            "--home-lon", "8.546164",
            "--alt", "25.0",
            "--speed", "0.5",
            "--scale", "1.0",
            "--out", str(out_file),
            "--force",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    assert out_file.exists()
