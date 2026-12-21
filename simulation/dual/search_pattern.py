"""Pure lawnmower search-pattern generation shared by mission.py and QGC export tools."""

from typing import Dict, List, Tuple


def generate_lawnmower_route(
    drone_index: int,
    zone: Dict[str, float],
    num_lanes: int = 5,
    north_min: float = -144,
    north_max: float = 144,
    scale: float = 1.0,
) -> List[Tuple[float, float]]:
    """Generate lawnmower search waypoints as (north_m, east_m) tuples.

    Reproduces the exact route geometry used by ``mission.py``:
    - ``num_lanes = 5`` evenly spaced lanes across ``zone['east_min']..zone['east_max']``.
    - Drone 1 (``drone_index == 0``) sweeps Westward outward from ``zone['east_max']``.
    - Drone 2 (``drone_index != 0``) sweeps Eastward outward from ``zone['east_min']``.
    - Alternating North/South legs from ``north_min`` (-144 m) to ``north_max`` (+144 m).

    When ``scale != 1.0``, coordinates are scaled proportionally about local origin (0, 0)
    so smaller test fields can run the same pattern shape safely.
    """
    if num_lanes <= 0:
        raise ValueError(f"num_lanes must be positive, got {num_lanes}")
    if scale <= 0:
        raise ValueError(f"scale must be positive, got {scale}")

    route: List[Tuple[float, float]] = []
    lane_width = (zone["east_max"] - zone["east_min"]) / num_lanes
    for k in range(num_lanes):
        if drone_index == 0:
            east = zone["east_max"] - (k + 0.5) * lane_width
        else:
            east = zone["east_min"] + (k + 0.5) * lane_width
        start, end = (north_min, north_max) if k % 2 == 0 else (north_max, north_min)
        if scale == 1.0:
            route.extend([(start, east), (end, east)])
        else:
            route.extend([(start * scale, east * scale), (end * scale, east * scale)])
    return route
