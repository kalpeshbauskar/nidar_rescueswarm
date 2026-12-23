"""Unit tests for coordinated dual-drone mission logic in simulation/dual/mission.py.

Loads the real simulation/dual/mission.py module with lightweight stubs for
ROS 2 / PX4 / Gazebo so tests run fast without a simulator.
"""

import importlib.util
import json
import sys
import threading
import time
import types
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
MISSION_PATH = REPO_ROOT / "simulation" / "dual" / "mission.py"


def _load_mission_module():
    """Import simulation/dual/mission.py with stubbed ROS/PX4/Gazebo dependencies."""
    saved = {}
    stubs = {}

    def _pkg(name):
        m = types.ModuleType(name)
        m.__path__ = []
        return m

    rclpy = _pkg("rclpy")
    rclpy.init = lambda *a, **kw: None
    rclpy.ok = lambda: False
    rclpy.shutdown = lambda *a, **kw: None
    stubs["rclpy"] = rclpy

    rclpy_node = _pkg("rclpy.node")

    class _DummyRosNode:
        def __init__(self, name):
            self._name = name
            self._logger = MagicMock()

        def get_logger(self):
            return self._logger

    rclpy_node.Node = _DummyRosNode
    stubs["rclpy.node"] = rclpy_node

    rclpy_qos = _pkg("rclpy.qos")
    rclpy_qos.qos_profile_sensor_data = object()
    stubs["rclpy.qos"] = rclpy_qos

    rclpy_exec = _pkg("rclpy.executors")
    rclpy_exec.SingleThreadedExecutor = MagicMock
    stubs["rclpy.executors"] = rclpy_exec

    px4_msgs = _pkg("px4_msgs")
    px4_msg = _pkg("px4_msgs.msg")
    for cls_name in (
        "VehicleLocalPosition",
        "VehicleStatus",
        "VehicleAttitude",
        "VehicleLandDetected",
        "VehicleCommand",
        "OffboardControlMode",
        "TrajectorySetpoint",
    ):
        setattr(px4_msg, cls_name, MagicMock)
    px4_msg.VehicleCommand.VEHICLE_CMD_DO_SET_MODE = 176
    px4_msg.VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
    px4_msg.VehicleCommand.VEHICLE_CMD_NAV_LAND = 21
    stubs["px4_msgs"] = px4_msgs
    stubs["px4_msgs.msg"] = px4_msg

    std_msgs = _pkg("std_msgs")
    std_msg = _pkg("std_msgs.msg")
    std_msg.String = MagicMock
    stubs["std_msgs"] = std_msgs
    stubs["std_msgs.msg"] = std_msg

    vision_msgs = _pkg("vision_msgs")
    vision_msg = _pkg("vision_msgs.msg")
    vision_msg.Detection2DArray = MagicMock
    stubs["vision_msgs"] = vision_msgs
    stubs["vision_msgs.msg"] = vision_msg

    gz = _pkg("gz")
    gz_t = _pkg("gz.transport13")
    gz_t.Node = MagicMock
    gz_m = _pkg("gz.msgs10")
    for sub_name, attr in (
        ("image_pb2", "Image"),
        ("empty_pb2", "Empty"),
        ("stringmsg_pb2", "StringMsg"),
        ("pose_v_pb2", "Pose_V"),
        ("actuators_pb2", "Actuators"),
    ):
        sm = _pkg(f"gz.msgs10.{sub_name}")
        setattr(sm, attr, MagicMock)
        stubs[f"gz.msgs10.{sub_name}"] = sm
    stubs["gz"] = gz
    stubs["gz.transport13"] = gz_t
    stubs["gz.msgs10"] = gz_m

    for name, mod in stubs.items():
        if name in sys.modules:
            saved[name] = sys.modules[name]
        sys.modules[name] = mod

    try:
        spec = importlib.util.spec_from_file_location("nidar_mission_under_test", MISSION_PATH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        for name in stubs:
            if name in saved:
                sys.modules[name] = saved[name]
            else:
                sys.modules.pop(name, None)


MISSION = _load_mission_module()
ZONES = [
    {"id": 0, "east_min": -160, "east_max": 0},
    {"id": 1, "east_min": 0, "east_max": 160},
]


def _make_fake_drone(i: int, phase: str = "SEARCH", pos=(0.0, 0.0, -25.0)):
    """Construct a bare Drone instance without calling __init__ (no ROS/GZ)."""
    d = MISSION.Drone.__new__(MISSION.Drone)
    d.i = i
    d.fleet_size = 2
    d.zones = ZONES
    d.z = ZONES[i]
    d.cruise_alt = MISSION.cruise_altitude_for_drone(i, 25.0)
    d.phase = phase
    d.done = False
    d.error = None
    d.start = time.monotonic()
    d.since = d.start
    d.last_tick = d.start
    d.last_status = d.start
    d.last_cmd = d.start
    d.p_at = d.start
    d.att_at = d.start
    d.camera_at = d.start
    d.global_p = np.array(pos, dtype=float)
    d.offset = np.zeros(3)
    d.home = np.array([-5.0, -5.0 if i == 0 else 5.0, 0.0])
    d.target = np.array([pos[0], pos[1], -d.cruise_alt], dtype=float)
    d.stable = None
    d.route = [(-144.0, -10.0 if i == 0 else 10.0), (144.0, -10.0 if i == 0 else 10.0)]
    d.index = 0
    d.target_id = None
    d.active_target = None
    d.delivery_queue = []
    d.scan_done = False
    d.scan_done_at = None
    d.peers_ready_at = None
    d.deliver_done = False
    d.resume = None
    d.packages_used = 0
    d.packages_total = 5
    d.drops = []
    d.detections = []
    d.peer_states = {}
    d.poses = [(time.time(), d.global_p.copy(), [1.0, 0.0, 0.0, 0.0])]
    d.img_w = 1280
    d.img_h = 960
    d.lock = threading.RLock()
    d.events_log = []
    d.event = lambda ev, **kw: d.events_log.append((ev, kw))
    d.publish = lambda: None
    d.command = lambda *a, **kw: None
    d.battery_integrator = types.SimpleNamespace(
        update=lambda *a, **kw: None,
        soc=0.95,
        usable_energy_remaining_wh=350.0,
    )
    d.payload_tracker = types.SimpleNamespace(current_auw_kg=8.15)
    d.p = types.SimpleNamespace(xy_valid=True, z_valid=True, vx=0.0, vy=0.0, vz=0.0)
    d.s = types.SimpleNamespace(nav_state=14, arming_state=2)
    d.att = types.SimpleNamespace(q=[1.0, 0.0, 0.0, 0.0])
    d._logger = MagicMock()
    d.get_logger = lambda: d._logger
    return d


def _make_det_msg(pixels, stamp_s=None, conf=0.9, size=(20.0, 30.0)):
    if stamp_s is None:
        stamp_s = time.time()
    sec = int(stamp_s)
    nsec = int((stamp_s - sec) * 1e9)
    dets = []
    for u, v in pixels:
        dets.append(
            types.SimpleNamespace(
                bbox=types.SimpleNamespace(
                    center=types.SimpleNamespace(position=types.SimpleNamespace(x=float(u), y=float(v))),
                    size_x=float(size[0]),
                    size_y=float(size[1]),
                ),
                results=[types.SimpleNamespace(hypothesis=types.SimpleNamespace(score=float(conf)))],
            )
        )
    return types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=sec, nanosec=nsec)),
        detections=dets,
    )


def test_target_in_other_drones_half_is_not_owned():
    """A confirmed detection in Drone 2's half (even seen by Drone 1) belongs only to Drone 2."""
    d1 = _make_fake_drone(0, phase="WAIT_SCAN", pos=(0.0, -10.0, -25.0))
    d2 = _make_fake_drone(1, phase="WAIT_SCAN", pos=(0.0, 10.0, -30.0))

    # Drone 1 saw a target inside Drone 2's half (E=+21.2, like seed 992988)
    d1.detections = [{"n": 32.7, "e": 21.2, "hits": 5, "delivered": False, "rejected": False, "co_seen": set()}]
    d2.detections = []
    d1.peer_states = {1: {"detections_list": []}}
    d2.peer_states = {
        0: {
            "detections_list": [
                {"id": 0, "n": 32.7, "e": 21.2, "hits": 5, "delivered": False, "rejected": False, "co_seen": []}
            ]
        }
    }

    q1 = d1.build_delivery_queue()
    q2 = d2.build_delivery_queue()
    assert q1 == [], f"Drone 1 should not own a target at E=+21.2, got {q1}"
    assert len(q2) == 1
    assert q2[0]["owner"] == 1
    assert abs(q2[0]["e"] - 21.2) < 1e-6


def test_one_person_seen_by_both_drones_across_centre_line_merges_to_one_owner():
    """Same person seen near E=0 by both drones merges into one target with exactly one owner."""
    per_drone = {
        0: [{"id": 0, "n": 50.0, "e": -1.2, "hits": 4, "co_seen": []}],
        1: [{"id": 2, "n": 50.5, "e": 0.8, "hits": 4, "co_seen": []}],
    }
    merged = MISSION.merge_fleet_detections(per_drone, ZONES, merge_radius_m=5.0, min_hits=3)
    assert len(merged) == 1, f"Expected 1 merged target across centre line, got {merged}"
    assert merged[0]["owner"] == 0  # mean E = -0.2 < 0 -> Drone 1 only
    assert merged[0]["member_ids"] == {0: 0, 1: 2}

    # Same check slightly on Drone 2's side
    per_drone_east = {
        0: [{"id": 0, "n": 50.0, "e": -0.5, "hits": 3, "co_seen": []}],
        1: [{"id": 1, "n": 50.2, "e": 1.3, "hits": 5, "co_seen": []}],
    }
    merged_east = MISSION.merge_fleet_detections(per_drone_east, ZONES, merge_radius_m=5.0, min_hits=3)
    assert len(merged_east) == 1
    assert merged_east[0]["owner"] == 1  # hit-weighted mean E > 0 -> Drone 2 only


def test_two_people_8m_apart_never_merge():
    """Two people 8 m apart stay separate in both yolo_callback and fleet merge."""
    d1 = _make_fake_drone(0, phase="SEARCH", pos=(0.0, -50.0, -25.0))
    now_t = time.time()
    d1.poses = [(now_t, np.array([0.0, -50.0, -25.0]), [1.0, 0.0, 0.0, 0.0])]

    # Compute two image pixels whose ground projections are ~8 m apart in East
    # At alt=25 m, f ~ 1044 px -> 8 m is ~330 px horizontally
    msg = _make_det_msg([(475.0, 480.0), (805.0, 480.0)], stamp_s=now_t)
    d1.yolo_callback(msg)
    assert len(d1.detections) == 2
    sep = np.hypot(d1.detections[0]["n"] - d1.detections[1]["n"], d1.detections[0]["e"] - d1.detections[1]["e"])
    assert sep > 6.5
    assert 1 in d1.detections[0]["co_seen"]
    assert 0 in d1.detections[1]["co_seen"]

    # Confirm both hits and verify merge_fleet_detections keeps them separate
    for _ in range(3):
        d1.yolo_callback(msg)
    merged = MISSION.merge_fleet_detections(
        {
            0: [
                {"id": 0, "n": d1.detections[0]["n"], "e": d1.detections[0]["e"], "hits": 4, "co_seen": d1.detections[0]["co_seen"]},
                {"id": 1, "n": d1.detections[1]["n"], "e": d1.detections[1]["e"], "hits": 4, "co_seen": d1.detections[1]["co_seen"]},
            ]
        },
        ZONES,
        merge_radius_m=5.0,
        min_hits=3,
    )
    assert len(merged) == 2


def test_same_frame_people_even_within_merge_radius_never_merge():
    """Two boxes in the same camera frame closer than merge_radius_m stay separate."""
    d1 = _make_fake_drone(0, phase="SEARCH", pos=(0.0, -50.0, -25.0))
    now_t = time.time()
    d1.poses = [(now_t, np.array([0.0, -50.0, -25.0]), [1.0, 0.0, 0.0, 0.0])]
    # ~100 px apart at 25 m alt -> ~2.4 m apart (< 5 m merge_radius_m)
    msg = _make_det_msg([(590.0, 480.0), (690.0, 480.0)], stamp_s=now_t)
    for _ in range(3):
        d1.yolo_callback(msg)
    assert len(d1.detections) == 2
    assert 1 in d1.detections[0]["co_seen"]
    assert 0 in d1.detections[1]["co_seen"]

    merged = MISSION.merge_fleet_detections(
        {
            0: [
                {"id": 0, "n": d1.detections[0]["n"], "e": d1.detections[0]["e"], "hits": 3, "co_seen": d1.detections[0]["co_seen"]},
                {"id": 1, "n": d1.detections[1]["n"], "e": d1.detections[1]["e"], "hits": 3, "co_seen": d1.detections[1]["co_seen"]},
            ]
        },
        ZONES,
        merge_radius_m=5.0,
        min_hits=3,
    )
    assert len(merged) == 2


def test_no_approach_before_scan_ends_and_waits_for_peer():
    """During SEARCH, confirmed detections never trigger APPROACH until scan ends and peer finishes."""
    d1 = _make_fake_drone(0, phase="SEARCH", pos=(0.0, -10.0, -25.0))
    d1.detections = [{"n": 20.0, "e": -10.0, "hits": 10, "delivered": False, "rejected": False, "co_seen": set()}]
    d1.target = np.array([-144.0, -10.0, -25.0])

    # Confirmed target present, still mid-scan -> must stay in SEARCH
    d1.tick()
    assert d1.phase == "SEARCH"

    # Arrive at waypoint 0 -> advances to waypoint 1, still SEARCH
    d1.global_p = np.array([-144.0, -10.0, -25.0])
    d1.stable = time.monotonic() - 1.0
    d1.tick()
    assert d1.phase == "SEARCH"
    assert d1.index == 1

    # Arrive at final waypoint -> transitions to WAIT_SCAN (NOT APPROACH)
    d1.target = np.array([144.0, -10.0, -25.0])
    d1.global_p = np.array([144.0, -10.0, -25.0])
    d1.stable = time.monotonic() - 1.0
    d1.tick()
    assert d1.phase == "WAIT_SCAN"
    assert d1.scan_done is True

    # Peer not finished yet -> stay in WAIT_SCAN
    d1.peer_states = {1: {"mission": {"scan_done": False}, "detections_list": []}}
    d1.tick()
    assert d1.phase == "WAIT_SCAN"

    # Peer finishes -> after settle window, transition to APPROACH at cruise_alt
    d1.peer_states = {1: {"mission": {"scan_done": True}, "detections_list": []}}
    d1.tick()
    d1.peers_ready_at = time.monotonic() - (MISSION.SCAN_SETTLE_SEC + 0.1)
    d1.tick()
    assert d1.phase == "APPROACH"
    assert d1.target[2] == -25.0


def test_different_altitudes_and_1_5m_descend_gate_and_return_order():
    """Drone 1=25 m, Drone 2=30 m; no DESCEND beyond 1.5 m; Drone 2 returns after Drone 1 is DONE."""
    assert MISSION.cruise_altitude_for_drone(0, 25.0) == 25.0
    assert MISSION.cruise_altitude_for_drone(1, 25.0) == 30.0
    assert MISSION.MERGE_M == 5.0

    # Verify merge_radius_m=5 in config.json and mission.py never reads true survivors
    cfg = json.loads((REPO_ROOT / "simulation" / "dual" / "config.json").read_text())
    assert cfg["merge_radius_m"] == 5
    src = MISSION_PATH.read_text(encoding="utf-8")
    assert "['survivors']" not in src and '["survivors"]' not in src

    # APPROACH stays high when 5 m away, descends when within 1.5 m
    d2 = _make_fake_drone(1, phase="APPROACH", pos=(45.0, 20.0, -30.0))
    d2.active_target = {"n": 50.0, "e": 20.0, "local_idx": 0, "delivered": False, "rejected": False, "close_look": -1e9}
    d2.target = np.array([50.0, 20.0, -30.0])
    d2.tick()
    assert d2.phase == "APPROACH"
    d2.global_p = np.array([48.7, 20.0, -30.0])  # 1.3 m away horizontally
    d2.tick()
    assert d2.phase == "DESCEND"
    assert d2.target[2] == -4.0

    # WAIT_RETURN holds Drone 2 until Drone 1 is DONE
    d2.phase = "WAIT_RETURN"
    d2.since = time.monotonic()
    d2.peer_states = {0: {"mission": {"phase": "RETURN"}, "rx_time": time.monotonic()}}
    d2.tick()
    assert d2.phase == "WAIT_RETURN"
    d2.peer_states = {0: {"mission": {"phase": "DONE"}, "rx_time": time.monotonic()}}
    d2.tick()
    assert d2.phase == "RETURN"
    assert d2.target[2] == -30.0
