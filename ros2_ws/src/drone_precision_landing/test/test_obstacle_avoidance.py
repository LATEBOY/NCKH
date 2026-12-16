"""Unit tests for static obstacle avoidance, safe routing, and marker-loss grace handling."""

import math
from pathlib import Path
import sys
import types
import yaml

import pytest

# Allow running tests without sourcing px4_msgs/rclpy when testing pure logic
PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))


def _ensure_ros_stubs() -> None:
    if "rclpy" not in sys.modules:
        rclpy_mod = types.ModuleType("rclpy")
        node_mod = types.ModuleType("rclpy.node")
        qos_mod = types.ModuleType("rclpy.qos")

        class _StubNode:
            pass

        class _StubQoS:
            def __init__(self, **kwargs):
                pass

        class _StubEnum:
            BEST_EFFORT = 1
            TRANSIENT_LOCAL = 1
            KEEP_LAST = 1

        node_mod.Node = _StubNode
        qos_mod.QoSProfile = _StubQoS
        qos_mod.QoSDurabilityPolicy = _StubEnum
        qos_mod.QoSHistoryPolicy = _StubEnum
        qos_mod.QoSReliabilityPolicy = _StubEnum
        rclpy_mod.node = node_mod
        rclpy_mod.qos = qos_mod
        sys.modules["rclpy"] = rclpy_mod
        sys.modules["rclpy.node"] = node_mod
        sys.modules["rclpy.qos"] = qos_mod

    if "std_msgs" not in sys.modules:
        std_msgs = types.ModuleType("std_msgs")
        std_msg = types.ModuleType("std_msgs.msg")
        std_msg.String = type("String", (), {})
        std_msgs.msg = std_msg
        sys.modules["std_msgs"] = std_msgs
        sys.modules["std_msgs.msg"] = std_msg

    if "px4_msgs" not in sys.modules:
        px4_msgs = types.ModuleType("px4_msgs")
        px4_msg = types.ModuleType("px4_msgs.msg")
        for name in (
            "OffboardControlMode",
            "TrajectorySetpoint",
            "VehicleAttitude",
            "VehicleCommand",
            "VehicleLocalPosition",
            "VehicleStatus",
        ):
            setattr(px4_msg, name, type(name, (), {}))
        px4_msgs.msg = px4_msg
        sys.modules["px4_msgs"] = px4_msgs
        sys.modules["px4_msgs.msg"] = px4_msg


_ensure_ros_stubs()

from drone_precision_landing.mission_state_machine import (  # noqa: E402
    MissionState,
    MissionStateMachine,
    _generate_lawnmower,
    _px4_topic,
    apply_obstacle_velocity_guard,
    parse_static_obstacles,
    plan_safe_route,
    segment_circle_hit,
)

ARENA_OBSTACLES = [
    (5.0, 5.0, 0.60, 5.0),  # obstacle_center_tower
    (2.5, 5.0, 0.35, 4.5),  # obstacle_south_pillar
    (5.0, 7.5, 0.60, 3.6),  # obstacle_east_box
]


def _assert_route_clear(start, wps, alt_m, obstacles, xy_margin=0.75, z_margin=0.60):
    pts = [start] + list(wps)
    for i in range(len(pts) - 1):
        for cn, ce, r, h in obstacles:
            if alt_m >= h + z_margin:
                continue
            hit, _, dist = segment_circle_hit(pts[i], pts[i + 1], (cn, ce), r + xy_margin)
            assert not hit, (
                f"Segment {pts[i]}->{pts[i+1]} collided with obs {(cn, ce, r, h)} "
                f"(dist={dist:.3f} < {r + xy_margin:.3f}) at alt={alt_m:.2f}m"
            )


def test_parse_static_obstacles_valid_and_invalid():
    assert parse_static_obstacles("") == []
    assert parse_static_obstacles("[]") == []
    parsed = parse_static_obstacles("[[5.0, 5.0, 0.6, 5.0], {\"north\": 2.5, \"east\": 5.0, \"radius\": 0.35, \"height\": 4.5}]")
    assert parsed == [(5.0, 5.0, 0.6, 5.0), (2.5, 5.0, 0.35, 4.5)]

    with pytest.raises(ValueError):
        parse_static_obstacles("[[5.0, 5.0, -0.5, 5.0]]")
    with pytest.raises(ValueError):
        parse_static_obstacles("{\"not\": \"a_list\"}")


def test_segment_circle_hit_geometry():
    hit, t, dist = segment_circle_hit((0.0, 0.0), (10.0, 0.0), (5.0, 0.0), 1.0)
    assert hit is True
    assert math.isclose(t, 0.5, abs_tol=1e-6)
    assert math.isclose(dist, 0.0, abs_tol=1e-6)

    # Clear parallel pass
    hit2, _, dist2 = segment_circle_hit((0.0, 2.0), (10.0, 2.0), (5.0, 0.0), 1.0)
    assert hit2 is False
    assert math.isclose(dist2, 2.0, abs_tol=1e-6)

    # Segment ends before obstacle
    hit3, t3, _ = segment_circle_hit((0.0, 0.0), (3.0, 0.0), (5.0, 0.0), 1.0)
    assert hit3 is False
    assert math.isclose(t3, 1.0, abs_tol=1e-6)


def test_plan_safe_route_ignores_obstacles_below_altitude():
    wps, alt = plan_safe_route(
        (2.5, 7.5), (7.5, 7.5), alt_m=4.5, obstacles=[(5.0, 7.5, 0.60, 3.6)], xy_margin=0.75, z_margin=0.60
    )
    assert wps == [(7.5, 7.5)]
    assert math.isclose(alt, 4.5)


def test_plan_safe_route_arena_pad_transits_and_lawnmower():
    # Pad 1 -> Pad 2 at 3.0m (blocked by south pillar; north side blocked by center tower -> detours South)
    wps12, alt12 = plan_safe_route((2.5, 2.5), (2.5, 7.5), 3.0, ARENA_OBSTACLES)
    assert len(wps12) > 1
    assert math.isclose(alt12, 3.0)
    assert all(p[0] < 2.5 for p in wps12[:-1])  # detoured South away from center tower
    _assert_route_clear((2.5, 2.5), wps12, alt12, ARENA_OBSTACLES)

    # Pad 2 -> Pad 3 at 3.0m (blocked by east box; west side blocked by center tower -> detours East)
    wps23, alt23 = plan_safe_route((2.5, 7.5), (7.5, 7.5), 3.0, ARENA_OBSTACLES)
    assert len(wps23) > 1
    assert math.isclose(alt23, 3.0)
    assert all(p[1] > 7.5 for p in wps23[:-1])  # detoured East away from center tower
    _assert_route_clear((2.5, 7.5), wps23, alt23, ARENA_OBSTACLES)

    # Pad 3 -> Pad 4 at 3.0m (no obstacle between them)
    wps34, alt34 = plan_safe_route((7.5, 7.5), (7.5, 2.5), 3.0, ARENA_OBSTACLES)
    assert wps34 == [(7.5, 2.5)]
    assert math.isclose(alt34, 3.0)

    # Diagonal Pad 1 -> Pad 3 through center tower
    wps13, alt13 = plan_safe_route((2.5, 2.5), (7.5, 7.5), 3.0, ARENA_OBSTACLES)
    assert len(wps13) > 1
    _assert_route_clear((2.5, 2.5), wps13, alt13, ARENA_OBSTACLES)

    # Lawnmower lane y=5.0 at 4.0m passes both south pillar and center tower
    wps_lane, alt_lane = plan_safe_route((0.0, 5.0), (10.0, 5.0), 4.0, ARENA_OBSTACLES)
    assert len(wps_lane) >= 3
    _assert_route_clear((0.0, 5.0), wps_lane, alt_lane, ARENA_OBSTACLES)


def test_plan_safe_route_climb_fallback_and_start_escape():
    # Goal inside obstacle -> safe climb above obstacle height + z_margin
    wps, alt = plan_safe_route((0.0, 0.0), (5.0, 5.0), 3.0, ARENA_OBSTACLES, xy_margin=0.75, z_margin=0.60)
    assert wps == [(5.0, 5.0)]
    assert alt >= 5.0 + 0.60

    # Start pushed inside inflated obstacle -> steps radially out and clears obstacle
    wps_esc, alt_esc = plan_safe_route((5.0, 6.0), (5.0, 9.5), 3.0, [(5.0, 5.0, 0.60, 5.0)])
    assert len(wps_esc) >= 2
    assert math.hypot(wps_esc[0][0] - 5.0, wps_esc[0][1] - 5.0) >= 0.60 + 0.75


def test_generate_lawnmower_nudges_blocked_endpoint():
    wps = _generate_lawnmower(0.0, 10.0, 0.0, 10.0, 2.5, obstacles=[(10.0, 5.0, 0.6, 5.0)], alt_m=4.0)
    for wx, wy in wps:
        assert math.hypot(wx - 10.0, wy - 5.0) >= 0.6 + 0.75


def test_apply_obstacle_velocity_guard():
    # Clear of obstacles -> unchanged
    vx, vy = apply_obstacle_velocity_guard((2.5, 2.5), 1.0, 0.25, -0.15, ARENA_OBSTACLES, 0.75, 0.60, 0.32)
    assert (vx, vy) == (0.25, -0.15)

    # Inside safety margin heading into center tower -> inward velocity removed, pushed outward
    vx2, vy2 = apply_obstacle_velocity_guard((5.0, 6.1), 2.0, 0.0, -0.30, ARENA_OBSTACLES, 0.75, 0.60, 0.32)
    assert vy2 > 0.0
    assert math.hypot(vx2, vy2) <= 0.32 + 1e-6

    # Above obstacle height + z_margin -> unchanged
    vx3, vy3 = apply_obstacle_velocity_guard((5.0, 6.1), 5.8, 0.0, -0.30, ARENA_OBSTACLES, 0.75, 0.60, 0.32)
    assert (vx3, vy3) == (0.0, -0.30)


def test_marker_loss_grace_window_and_coast():
    """Brief dropouts < marker_loss_grace_sec coast smoothly without incrementing marker_loss_count."""
    sm = object.__new__(MissionStateMachine)
    now_ns = [1_000_000_000]

    class _FakeClock:
        def now(self):
            return types.SimpleNamespace(nanoseconds=now_ns[0])

    class _FakeLogger:
        def info(self, msg):
            pass

        def warn(self, msg):
            pass

    sm.get_clock = lambda: _FakeClock()
    sm.get_logger = lambda: _FakeLogger()
    sm._pad_queue = [1, 2]
    sm._pad_idx = 0
    sm._state = MissionState.VISUAL_APPROACH
    sm._visible_pads = {}
    sm._local_pos = types.SimpleNamespace(x=2.30, y=2.50, z=-1.50, heading=0.0)
    sm._last_pad_ned = (2.50, 2.50)
    sm._last_vis_z = 1.50
    sm._last_horiz_err = 0.20
    sm._last_err_xy = (0.20, 0.0)
    sm._pad_approach_start_ns = now_ns[0]
    sm._lost_since_ns = None
    sm._was_marker_lost = False
    sm._marker_loss_count = 0
    sm._marker_loss_grace = 0.30
    sm._marker_loss_timeout = 2.0
    sm._marker_loss_low_alt_timeout = 0.60
    sm._blind_descent_on_loss = False
    sm._touchdown_alt = 0.38
    sm._tol_final = 0.04
    sm._kp_xy = 0.55
    sm._ki_xy = 0.10
    sm._int_err_xy = (0.0, 0.0)
    sm._max_vel = 0.32
    sm._vz_near = 0.10
    sm._static_obstacles = []
    sm._obs_xy_margin = 0.75
    sm._obs_z_margin = 0.60
    sm._recovering_transit = False
    sm._detour_wps = []
    sm._detour_goal = None

    published = []
    sm._publish_vel_setpoint = lambda vx, vy, vz, yaw=0.0: published.append((vx, vy, vz))

    # Tick 1 (0.0 s lost): within grace -> count stays 0, coasts toward pad (+N) with vz=0
    sm._handle_visual_approach()
    assert sm._marker_loss_count == 0
    assert sm._state == MissionState.VISUAL_APPROACH
    assert published[-1][0] > 0.0 and published[-1][2] == 0.0

    # Tick 2 (0.20 s lost): still within 0.30s grace -> count still 0
    now_ns[0] += int(0.20 * 1e9)
    sm._handle_visual_approach()
    assert sm._marker_loss_count == 0

    # Tick 3 (0.35 s lost): exceeds grace -> counted exactly once, still not aborted
    now_ns[0] += int(0.15 * 1e9)
    sm._handle_visual_approach()
    assert sm._marker_loss_count == 1
    assert sm._state == MissionState.VISUAL_APPROACH

    # Tick 4 (0.50 s lost): remains 1 (not double-counted)
    now_ns[0] += int(0.15 * 1e9)
    sm._handle_visual_approach()
    assert sm._marker_loss_count == 1

    # Tick 5 (2.10 s lost): exceeds timeout -> recovers to TRANSIT_TO_PAD
    now_ns[0] += int(1.60 * 1e9)
    sm._handle_visual_approach()
    assert sm._state == MissionState.TRANSIT_TO_PAD
    assert sm._recovering_transit is True


def test_yaml_configs_obstacle_consistency():
    sitl_cfg = yaml.safe_load((PKG_ROOT / "config" / "mission_params.yaml").read_text(encoding="utf-8"))
    real_cfg = yaml.safe_load((PKG_ROOT / "config" / "mission_params_real.yaml").read_text(encoding="utf-8"))

    sitl_params = sitl_cfg["mission_state_machine"]["ros__parameters"]
    real_params = real_cfg["mission_state_machine"]["ros__parameters"]

    assert parse_static_obstacles(sitl_params["static_obstacles_json"]) == ARENA_OBSTACLES
    assert parse_static_obstacles(real_params["static_obstacles_json"]) == []
    assert sitl_params["marker_loss_grace_sec"] == pytest.approx(0.30)
    assert real_params["marker_loss_grace_sec"] == pytest.approx(0.30)


def test_px4_topic_version_suffix():
    v0 = type("MsgV0", (), {"MESSAGE_VERSION": 0})
    v1 = type("MsgV1", (), {"MESSAGE_VERSION": 1})
    v4 = type("MsgV4", (), {"MESSAGE_VERSION": 4})
    legacy = type("MsgLegacy", (), {})
    assert _px4_topic("/fmu/out/vehicle_attitude", v0) == "/fmu/out/vehicle_attitude"
    assert _px4_topic("/fmu/out/vehicle_local_position", v1) == "/fmu/out/vehicle_local_position_v1"
    assert _px4_topic("/fmu/out/vehicle_status", v4) == "/fmu/out/vehicle_status_v4"
    assert _px4_topic("/fmu/out/vehicle_status", legacy) == "/fmu/out/vehicle_status"
