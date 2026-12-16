"""Unit tests for modular PID, EKF, Obstacle Avoidance (A* + APF), 8-Pad Arena Spawner, and resilience."""

import importlib.util
import math
from pathlib import Path
import sys
import types
import yaml

import pytest

from drone_precision_landing.arena_spawner import generate_random_layout, render_world_sdf
from drone_precision_landing.delivery_manager import DeliveryManager, DeliveryStatus
from drone_precision_landing.ekf_estimator import EKFConfig, TargetPoseEKF
from drone_precision_landing.obstacle_avoidance import Obstacle, ObstacleAvoidancePlanner
from drone_precision_landing.pid_controller import (
    PIDConfig,
    PrecisionLandingPID,
    SmoothCarrotPlanner,
)
from drone_precision_landing.safety_monitor import SafetyConfig, SafetyMonitor


def _import_mission_state_machine():
    """Import mission_state_machine, stubbing px4_msgs only when ROS overlay is unsourced."""
    if importlib.util.find_spec("px4_msgs") is None and "px4_msgs" not in sys.modules:
        px4_msgs = types.ModuleType("px4_msgs")
        px4_msg = types.ModuleType("px4_msgs.msg")
        for name in (
            "BatteryStatus",
            "OffboardControlMode",
            "TrajectorySetpoint",
            "VehicleAttitude",
            "VehicleCommand",
            "VehicleGlobalPosition",
            "VehicleLocalPosition",
            "VehicleStatus",
        ):
            setattr(px4_msg, name, type(name, (), {}))
        px4_msgs.msg = px4_msg
        sys.modules["px4_msgs"] = px4_msgs
        sys.modules["px4_msgs.msg"] = px4_msg
    from drone_precision_landing import mission_state_machine as msm

    return msm


def test_pid_clamps_velocity_and_smooth_descent():
    cfg = PIDConfig(kp_xy=0.55, ki_xy=0.10, kd_xy=0.24, max_horiz_vel_mps=0.32, touchdown_altitude_m=0.38)
    pid = PrecisionLandingPID(cfg)

    vx, vy, vz = pid.compute_velocity(err_n=2.0, err_e=-2.0, z_vis=2.0, dt_ctrl=0.05, vision_stamp_ns=1_000_000_000)
    assert abs(vx) <= cfg.max_horiz_vel_mps + 1e-6
    assert abs(vy) <= cfg.max_horiz_vel_mps + 1e-6
    assert vz == 0.0  # Large horizontal error pauses descent

    # Aligned at mid altitude -> descends smoothly
    vx2, vy2, vz2 = pid.compute_velocity(err_n=0.01, err_e=0.01, z_vis=1.5, dt_ctrl=0.05, vision_stamp_ns=1_050_000_000)
    assert vz2 > 0.0

    # At touchdown altitude -> vz stops
    _, _, vz3 = pid.compute_velocity(err_n=0.01, err_e=0.01, z_vis=0.35, dt_ctrl=0.05, vision_stamp_ns=1_100_000_000)
    assert vz3 == 0.0


def test_smooth_carrot_respects_speed_and_takeoff_guard():
    carrot = SmoothCarrotPlanner(cruise_speed_mps=1.0, climb_speed_mps=0.5)
    # On ground -> climbs straight up first without moving XY
    cx, cy, cz = carrot.step(current_ned=(0.0, 0.0, -0.1), target_ned=(5.0, 5.0, -4.0), dt=0.1)
    assert cx == 0.0 and cy == 0.0
    assert math.isclose(cz, -0.15, abs_tol=1e-6)


def test_ekf_smooths_noisy_pose_and_rejects_outlier():
    ekf = TargetPoseEKF()
    x, y, z = ekf.update(pad_id=1, x_meas=0.10, y_meas=-0.05, z_meas=1.50, now_s=1.0)
    assert math.isclose(z, 1.50, abs_tol=1e-6)

    # Single-frame outlier spike should be gated
    x2, y2, z2 = ekf.update(pad_id=1, x_meas=4.0, y_meas=-0.05, z_meas=1.45, now_s=1.05)
    assert x2 < 1.0
    assert z2 > 0.5

    # Predict-only during brief occlusion
    pred = ekf.predict_only(pad_id=1, now_s=1.10)
    assert pred is not None and pred[2] > 0.05

    # Stale state resets cleanly after > reset_timeout_sec (0.5 s) with zero lag
    ekf_fast = TargetPoseEKF(EKFConfig(reset_timeout_sec=0.5))
    ekf_fast.update(pad_id=1, x_meas=0.0, y_meas=0.0, z_meas=2.0, now_s=1.0)
    rx, ry, rz = ekf_fast.update(pad_id=1, x_meas=0.45, y_meas=-0.30, z_meas=1.2, now_s=1.6)
    assert math.isclose(rx, 0.45, abs_tol=1e-6)
    assert math.isclose(ry, -0.30, abs_tol=1e-6)
    assert math.isclose(rz, 1.2, abs_tol=1e-6)


def test_obstacle_avoidance_astar_routes_around_pillar():
    obs = [Obstacle(name="pillar_1", ned_x=5.0, ned_y=0.0, radius_m=0.6, height_m=5.0)]
    planner = ObstacleAvoidancePlanner(
        obstacles=obs,
        arena_bounds=(-1.0, 11.0, -4.0, 4.0),
        safety_margin_m=0.9,
        grid_resolution_m=0.25,
    )
    path = planner.plan_path(start=(0.0, 0.0), goal=(10.0, 0.0), altitude_m=3.0)
    assert len(path) >= 2
    assert math.hypot(path[-1][0] - 10.0, path[-1][1] - 0.0) < 0.01

    # Verify every segment of the planned path stays outside the inflated obstacle
    prev = (0.0, 0.0)
    for wp in path:
        assert planner.is_segment_clear(prev, wp, margin=0.85, altitude_m=3.0)
        prev = wp

    # APF shield pushes a carrot placed inside the obstacle back to safe radius
    safe_x, safe_y = planner.apply_apf_shield(drone_xy=(3.5, 0.0), carrot_xy=(4.5, 0.0), altitude_m=3.0)
    assert math.hypot(safe_x - 5.0, safe_y - 0.0) >= (0.6 + 0.9 - 1e-6)


def test_arena_spawner_8_pads_and_obstacles_respect_clearances():
    seed, pads, obstacles = generate_random_layout(
        num_pads=8, num_obstacles=6, arena_size_m=14.0, seed=123
    )
    assert seed == 123
    assert len(pads) == 8
    assert len(obstacles) >= 4
    assert [p.pad_id for p in pads] == [1, 2, 3, 4, 5, 6, 7, 8]
    assert [p.small_id for p in pads] == [11, 12, 13, 14, 15, 16, 17, 18]

    for p in pads:
        assert math.hypot(p.enu_x, p.enu_y) >= 2.2
        assert p.ned_x == p.enu_y and p.ned_y == p.enu_x
        for o in obstacles:
            assert math.hypot(p.enu_x - o.enu_x, p.enu_y - o.enu_y) >= 1.65 + o.radius_m - 1e-6

    sdf = render_world_sdf(pads, obstacles, arena_size_m=14.0)
    assert "raruco_pad_8" in sdf
    assert "obstacle_pillar_1" in sdf
    assert "gz-sim-wind-effects-system" in sdf
    assert "<linear_velocity>0 0 0</linear_velocity>" in sdf


def test_delivery_manager_optimizes_route_and_tracks_lifecycle():
    dm = DeliveryManager(initial_pad_ids=[1, 2, 3, 4], delivery_mode="multi_stop", home_ned=(0.0, 0.0))
    # Unordered pads: optimal tour from (0,0) returning to (0,0) visits nearest loop
    pad_positions = {
        1: (10.0, 10.0),
        2: (2.0, 0.0),
        3: (10.0, 0.0),
        4: (2.0, 10.0),
    }
    naive_cost = (
        math.hypot(10, 10)
        + math.hypot(8, 10)
        + math.hypot(8, 0)
        + math.hypot(8, 10)
        + math.hypot(2, 10)
    )
    seq, opt_cost = dm.optimize_route(start_xy=(0.0, 0.0), pad_positions=pad_positions, return_to_home=True)
    assert set(seq) == {1, 2, 3, 4}
    assert opt_cost < naive_cost - 10.0  # Significantly shorter than naive 1->2->3->4

    first = dm.start_next_order()
    assert first is not None and first.status == DeliveryStatus.IN_TRANSIT
    dm.mark_dropping()
    assert dm.current_order().status == DeliveryStatus.DROPPING
    dm.mark_delivered(err_xy_m=0.015)
    assert dm.summary_dict()["counts"]["delivered"] == 1

    # Dynamic order addition skips duplicates and appends new pad
    added = dm.add_orders([5, seq[1]])
    assert [o.pad_id for o in added] == [5]

    aborted = dm.abort_all_pending("low_battery")
    assert aborted == 4
    assert dm.summary_dict()["counts"]["aborted"] == 4


def test_safety_monitor_battery_rtl_and_landing_zone_checks():
    mon = SafetyMonitor(
        SafetyConfig(
            battery_min_remaining_pct=20.0,
            battery_reserve_per_meter_pct=0.5,
            battery_min_voltage_v=13.6,
            max_landing_tilt_deg=12.0,
            max_touchdown_speed_mps=0.55,
            min_pad_obstacle_clearance_m=0.85,
        )
    )
    # Battery healthy for short leg
    mon.update_battery(remaining_fraction=0.60, voltage_v=15.4, now_s=10.0)
    v1 = mon.check_battery_for_leg(cur_xy=(0.0, 0.0), target_xy=(5.0, 0.0), home_xy=(0.0, 0.0))
    assert v1.safe and v1.action == "PROCEED"

    # Battery insufficient for long leg + RTL (needs 20 + 40*0.5 = 40% > 32%)
    mon.update_battery(remaining_fraction=0.32, voltage_v=14.6, now_s=11.0)
    v2 = mon.check_battery_for_leg(cur_xy=(0.0, 0.0), target_xy=(20.0, 0.0), home_xy=(0.0, 0.0))
    assert not v2.safe and v2.action == "RTL"

    # Hard low-voltage RTL
    mon.update_battery(remaining_fraction=0.50, voltage_v=13.4, now_s=12.0)
    v3 = mon.check_battery_for_leg(cur_xy=(0.0, 0.0), target_xy=(1.0, 0.0), home_xy=(0.0, 0.0))
    assert not v3.safe and v3.action == "RTL"

    # Landing zone obstacle check -> ABORT_PAD
    obs_planner = ObstacleAvoidancePlanner(
        obstacles=[Obstacle(name="pillar", ned_x=5.0, ned_y=5.0, radius_m=0.5, height_m=5.0)]
    )
    z1 = mon.check_landing_zone(pad_ned_xy=(5.4, 5.0), obstacle_planner=obs_planner)
    assert not z1.safe and z1.action == "ABORT_PAD"

    # Excessive tilt (~25 deg roll) -> HOLD
    half_angle = math.radians(25.0) / 2.0
    q_tilted = (math.cos(half_angle), math.sin(half_angle), 0.0, 0.0)
    z2 = mon.check_landing_zone(pad_ned_xy=(1.0, 1.0), obstacle_planner=obs_planner, attitude_q=q_tilted)
    assert not z2.safe and z2.action == "HOLD"

    # Level & slow & clear -> PROCEED
    z3 = mon.check_landing_zone(
        pad_ned_xy=(1.0, 1.0),
        obstacle_planner=obs_planner,
        attitude_q=(1.0, 0.0, 0.0, 0.0),
        vel_xy=(0.1, 0.05),
    )
    assert z3.safe and z3.action == "PROCEED"


def test_px4_topic_version_suffix():
    msm = _import_mission_state_machine()
    v0 = type("MsgV0", (), {"MESSAGE_VERSION": 0})
    v1 = type("MsgV1", (), {"MESSAGE_VERSION": 1})
    v4 = type("MsgV4", (), {"MESSAGE_VERSION": 4})
    legacy = type("MsgLegacy", (), {})
    assert msm._px4_topic("/fmu/out/vehicle_attitude", v0) == "/fmu/out/vehicle_attitude"
    assert msm._px4_topic("/fmu/out/vehicle_local_position", v1) == "/fmu/out/vehicle_local_position_v1"
    assert msm._px4_topic("/fmu/out/battery_status", v1) == "/fmu/out/battery_status_v1"
    assert msm._px4_topic("/fmu/out/vehicle_status", v4) == "/fmu/out/vehicle_status_v4"
    assert msm._px4_topic("/fmu/out/vehicle_status", legacy) == "/fmu/out/vehicle_status"


def test_marker_loss_grace_window_and_coast():
    """Brief dropouts < marker_loss_grace_sec coast smoothly without incrementing marker_loss_count."""
    msm = _import_mission_state_machine()
    sm = object.__new__(msm.MissionStateMachine)
    now_ns = [1_000_000_000]

    class _FakeClock:
        def now(self):
            return types.SimpleNamespace(nanoseconds=now_ns[0])

    class _FakeLogger:
        def info(self, _msg):
            pass

        def warn(self, _msg):
            pass

    sm.get_clock = lambda: _FakeClock()
    sm.get_logger = lambda: _FakeLogger()
    sm._delivery = DeliveryManager(initial_pad_ids=[1, 2])
    sm._delivery.start_next_order()
    sm._delivery.mark_dropping()
    sm._state = msm.MissionState.VISUAL_APPROACH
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
    sm._pid_cfg = PIDConfig()
    sm._pad_retry_counts = {}
    sm._recovering_transit = False
    sm._active_route = []
    sm._route_goal = None

    published = []
    sm._publish_vel_setpoint = lambda vx, vy, vz, yaw=0.0: published.append((vx, vy, vz))

    # Tick 1 (0.0 s lost): within grace -> count stays 0, coasts toward pad (+N) with vz=0
    sm._handle_visual_approach()
    assert sm._marker_loss_count == 0
    assert sm._state == msm.MissionState.VISUAL_APPROACH
    assert published[-1][0] > 0.0 and published[-1][2] == 0.0

    # Tick 2 (0.20 s lost): still within 0.30s grace -> count still 0
    now_ns[0] += int(0.20 * 1e9)
    sm._handle_visual_approach()
    assert sm._marker_loss_count == 0

    # Tick 3 (0.35 s lost): exceeds grace -> counted exactly once, still in VISUAL_APPROACH
    now_ns[0] += int(0.15 * 1e9)
    sm._handle_visual_approach()
    assert sm._marker_loss_count == 1
    assert sm._state == msm.MissionState.VISUAL_APPROACH

    # Tick 4 (0.50 s lost): remains 1 (not double-counted)
    now_ns[0] += int(0.15 * 1e9)
    sm._handle_visual_approach()
    assert sm._marker_loss_count == 1

    # Tick 5 (2.10 s lost): exceeds timeout -> recovers to TRANSIT_TO_PAD
    now_ns[0] += int(1.60 * 1e9)
    sm._handle_visual_approach()
    assert sm._state == msm.MissionState.TRANSIT_TO_PAD
    assert sm._recovering_transit is True


def test_yaml_configs_modular_and_real_hardware_parity():
    pkg_root = Path(__file__).resolve().parents[1]
    sitl_cfg = yaml.safe_load((pkg_root / "config" / "mission_params.yaml").read_text(encoding="utf-8"))
    real_cfg = yaml.safe_load((pkg_root / "config" / "mission_params_real.yaml").read_text(encoding="utf-8"))

    for cfg in (sitl_cfg, real_cfg):
        v = cfg["vision_node"]["ros__parameters"]
        assert v["use_ekf_pose"] is True
        assert v["ekf_reset_timeout_sec"] == pytest.approx(0.5)
        assert v["large_marker_ids"] == [1, 2, 3, 4, 5, 6, 7, 8]
        assert v["small_marker_ids"] == [11, 12, 13, 14, 15, 16, 17, 18]

        m = cfg["mission_state_machine"]["ros__parameters"]
        for key in (
            "obstacle_map_path",
            "obstacle_safety_margin_m",
            "obstacle_grid_resolution_m",
            "delivery_mode",
            "return_to_home",
            "enable_route_optimization",
            "enable_battery_check",
            "battery_min_remaining_pct",
            "battery_reserve_per_meter_pct",
            "battery_min_voltage_v",
            "max_landing_tilt_deg",
            "max_touchdown_speed_mps",
            "min_pad_obstacle_clearance_m",
            "marker_loss_grace_sec",
            "marker_loss_timeout_sec",
            "marker_loss_low_alt_timeout_sec",
        ):
            assert key in m, f"Missing modular parameter '{key}'"
        assert m["marker_loss_grace_sec"] == pytest.approx(0.30)

    # Verify safe real-hardware defaults
    real_m = real_cfg["mission_state_machine"]["ros__parameters"]
    assert real_m["single_pad_mode"] is True
    assert real_m["manual_takeoff_handoff"] is True
    assert real_m["landing_mode"] == "auto_land"
    assert real_m["obstacle_map_path"] == ""
    assert real_m["target_pad_sequence"] == [1]
    assert real_m["battery_min_voltage_v"] >= 13.6
    assert real_cfg["vision_node"]["ros__parameters"]["publish_debug_image"] is False
