"""Mission state machine: Takeoff -> Search -> Route-Optimized Delivery -> Safety-Gated Landing -> RTL."""

import csv
from datetime import datetime
from enum import Enum, auto
import json
import math
import os
from typing import Dict, List, Optional, Tuple
import yaml

from drone_precision_landing.benchmark_logger import BenchmarkLogger
from drone_precision_landing.delivery_manager import DeliveryManager
from drone_precision_landing.obstacle_avoidance import ObstacleAvoidancePlanner
from drone_precision_landing.pid_controller import (
    PIDConfig,
    PrecisionLandingPID,
    SmoothCarrotPlanner,
)
from drone_precision_landing.safety_monitor import SafetyConfig, SafetyMonitor

from px4_msgs.msg import (
    BatteryStatus,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleAttitude,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Int32, String


def _px4_topic(base: str, msg_type) -> str:
    """Append PX4 uXRCE-DDS message version suffix (e.g. _v1, _v4) when MESSAGE_VERSION > 0."""
    ver = int(getattr(msg_type, "MESSAGE_VERSION", 0) or 0)
    return f"{base}_v{ver}" if ver > 0 else base


class MissionState(Enum):
    INIT = auto()
    ARM_AND_TAKEOFF = auto()
    GRID_SEARCH = auto()
    TRANSIT_TO_PAD = auto()
    VISUAL_APPROACH = auto()
    WAIT_REARM = auto()
    RETURN_HOME = auto()
    MISSION_COMPLETE = auto()


def _generate_lawnmower(
    x_min: float, x_max: float, y_min: float, y_max: float, spacing: float
) -> List[Tuple[float, float]]:
    waypoints: List[Tuple[float, float]] = []
    y = y_min
    forward = True
    while y <= y_max + 1e-6:
        if forward:
            waypoints.append((x_min, y))
            waypoints.append((x_max, y))
        else:
            waypoints.append((x_max, y))
            waypoints.append((x_min, y))
        forward = not forward
        y += spacing
    return waypoints


class MissionStateMachine(Node):
    """Autonomous delivery state machine with PID, A*+APF avoidance, route optimization, and safety checks."""

    def __init__(self) -> None:
        super().__init__("mission_state_machine")

        # Flight geometry & search parameters
        self.declare_parameter("search_altitude_m", 4.0)
        self.declare_parameter("transit_altitude_m", 3.0)
        self.declare_parameter("cruise_speed_mps", 0.9)
        self.declare_parameter("climb_speed_mps", 0.7)
        self.declare_parameter("lawnmower_x_min", 0.5)
        self.declare_parameter("lawnmower_x_max", 13.5)
        self.declare_parameter("lawnmower_y_min", 0.5)
        self.declare_parameter("lawnmower_y_max", 13.5)
        self.declare_parameter("lawnmower_lane_spacing_m", 2.6)
        self.declare_parameter("waypoint_tolerance_m", 0.45)

        # Obstacle avoidance parameters
        self.declare_parameter("obstacle_map_path", "config/arena_layout.json")
        self.declare_parameter("obstacle_safety_margin_m", 0.95)
        self.declare_parameter("obstacle_grid_resolution_m", 0.25)

        # Delivery & route optimization parameters
        self.declare_parameter("delivery_mode", "multi_stop")  # "multi_stop" | "hub_and_spoke"
        self.declare_parameter("return_to_home", True)
        self.declare_parameter("enable_route_optimization", True)
        self.declare_parameter("target_pad_sequence", [1, 2, 3, 4, 5, 6, 7, 8])

        # Safety monitor parameters (battery RTL + landing zone safety)
        self.declare_parameter("enable_battery_check", True)
        self.declare_parameter("battery_min_remaining_pct", 20.0)
        self.declare_parameter("battery_reserve_per_meter_pct", 0.25)
        self.declare_parameter("battery_min_voltage_v", 13.6)
        self.declare_parameter("max_landing_tilt_deg", 12.0)
        self.declare_parameter("max_touchdown_speed_mps", 0.55)
        self.declare_parameter("min_pad_obstacle_clearance_m", 0.85)

        # PID & precision landing parameters
        self.declare_parameter("kp_xy", 0.55)
        self.declare_parameter("ki_xy", 0.10)
        self.declare_parameter("kd_xy", 0.24)
        self.declare_parameter("max_horiz_vel_mps", 0.32)
        self.declare_parameter("descent_speed_far_mps", 0.28)
        self.declare_parameter("descent_speed_near_mps", 0.10)
        self.declare_parameter("align_tolerance_far_m", 0.35)
        self.declare_parameter("align_tolerance_final_m", 0.04)
        self.declare_parameter("touchdown_altitude_m", 0.38)
        self.declare_parameter("touchdown_timeout_sec", 10.0)
        self.declare_parameter("blind_descent_on_loss", False)
        self.declare_parameter("stable_hold_sec", 0.35)
        self.declare_parameter("marker_loss_grace_sec", 0.30)
        self.declare_parameter("marker_loss_timeout_sec", 2.0)
        self.declare_parameter("marker_loss_low_alt_timeout_sec", 0.60)

        # Logging & mission mode parameters
        self.declare_parameter("benchmark_csv_path", "logs/landing_benchmark.csv")
        self.declare_parameter("enable_benchmark_log", True)
        self.declare_parameter("benchmark_log_dir", "benchmark_logs")
        self.declare_parameter("config_tag", "delivery_8pad")
        self.declare_parameter("params_file_path", "")
        self.declare_parameter("landing_mode", "auto_land")
        self.declare_parameter("pad_transition_mode", "disarm_rearm")
        self.declare_parameter("rearm_wait_sec", 4.0)
        self.declare_parameter("single_pad_mode", False)
        self.declare_parameter("manual_takeoff_handoff", False)

        self._search_alt = float(self.get_parameter("search_altitude_m").value)
        self._transit_alt = float(self.get_parameter("transit_altitude_m").value)
        self._wp_tol = float(self.get_parameter("waypoint_tolerance_m").value)
        self._touchdown_timeout = float(self.get_parameter("touchdown_timeout_sec").value)
        self._blind_descent_on_loss = bool(self.get_parameter("blind_descent_on_loss").value)
        self._stable_hold = float(self.get_parameter("stable_hold_sec").value)
        self._marker_loss_grace = max(0.0, float(self.get_parameter("marker_loss_grace_sec").value))
        self._marker_loss_timeout = max(0.3, float(self.get_parameter("marker_loss_timeout_sec").value))
        self._marker_loss_low_alt_timeout = max(
            0.2, float(self.get_parameter("marker_loss_low_alt_timeout_sec").value)
        )
        self._benchmark_csv = str(self.get_parameter("benchmark_csv_path").value)
        self._landing_mode = str(self.get_parameter("landing_mode").value)
        self._transition_mode = str(self.get_parameter("pad_transition_mode").value)
        self._rearm_wait = float(self.get_parameter("rearm_wait_sec").value)
        self._return_to_home = bool(self.get_parameter("return_to_home").value)
        self._enable_route_opt = bool(self.get_parameter("enable_route_optimization").value)
        self._single_pad_mode = bool(self.get_parameter("single_pad_mode").value)
        self._manual_handoff = bool(self.get_parameter("manual_takeoff_handoff").value)

        init_pads = [int(p) for p in self.get_parameter("target_pad_sequence").value]
        if self._single_pad_mode and len(init_pads) > 1:
            init_pads = [init_pads[0]]

        # Modular sub-components
        self._pid_cfg = PIDConfig(
            kp_xy=float(self.get_parameter("kp_xy").value),
            ki_xy=float(self.get_parameter("ki_xy").value),
            kd_xy=float(self.get_parameter("kd_xy").value),
            max_horiz_vel_mps=float(self.get_parameter("max_horiz_vel_mps").value),
            descent_speed_far_mps=float(self.get_parameter("descent_speed_far_mps").value),
            descent_speed_near_mps=float(self.get_parameter("descent_speed_near_mps").value),
            align_tolerance_far_m=float(self.get_parameter("align_tolerance_far_m").value),
            align_tolerance_final_m=float(self.get_parameter("align_tolerance_final_m").value),
            touchdown_altitude_m=float(self.get_parameter("touchdown_altitude_m").value),
        )
        self._pid = PrecisionLandingPID(self._pid_cfg)
        self._carrot = SmoothCarrotPlanner(
            cruise_speed_mps=float(self.get_parameter("cruise_speed_mps").value),
            climb_speed_mps=float(self.get_parameter("climb_speed_mps").value),
        )
        self._avoidance = ObstacleAvoidancePlanner.from_layout_file(
            layout_path=str(self.get_parameter("obstacle_map_path").value),
            safety_margin_m=float(self.get_parameter("obstacle_safety_margin_m").value),
            grid_resolution_m=float(self.get_parameter("obstacle_grid_resolution_m").value),
        )
        self._delivery = DeliveryManager(
            initial_pad_ids=init_pads,
            delivery_mode=str(self.get_parameter("delivery_mode").value),
            home_ned=(0.0, 0.0),
        )
        self._safety = SafetyMonitor(
            SafetyConfig(
                enable_battery_check=bool(self.get_parameter("enable_battery_check").value),
                battery_min_remaining_pct=float(self.get_parameter("battery_min_remaining_pct").value),
                battery_reserve_per_meter_pct=float(self.get_parameter("battery_reserve_per_meter_pct").value),
                battery_min_voltage_v=float(self.get_parameter("battery_min_voltage_v").value),
                max_landing_tilt_deg=float(self.get_parameter("max_landing_tilt_deg").value),
                max_touchdown_speed_mps=float(self.get_parameter("max_touchdown_speed_mps").value),
                min_pad_obstacle_clearance_m=float(self.get_parameter("min_pad_obstacle_clearance_m").value),
            )
        )

        # Search waypoints & active obstacle-free sub-path
        self._waypoints = _generate_lawnmower(
            float(self.get_parameter("lawnmower_x_min").value),
            float(self.get_parameter("lawnmower_x_max").value),
            float(self.get_parameter("lawnmower_y_min").value),
            float(self.get_parameter("lawnmower_y_max").value),
            float(self.get_parameter("lawnmower_lane_spacing_m").value),
        )
        self._wp_idx = 0
        self._active_route: List[Tuple[float, float]] = []
        self._route_goal: Optional[Tuple[float, float]] = None

        # Runtime state
        self._state = MissionState.INIT
        self._next_state_after_rearm = MissionState.TRANSIT_TO_PAD
        self._local_pos: Optional[VehicleLocalPosition] = None
        self._attitude: Optional[VehicleAttitude] = None
        self._status: Optional[VehicleStatus] = None
        self._pad_map: Dict[int, dict] = {}
        self._visible_pads: Dict[int, dict] = {}
        self._pad_retry_counts: Dict[int, int] = {}

        self._offboard_counter = 0
        self._vision_stamp_ns = 0
        self._touchdown_hover_since_ns: Optional[int] = None
        self._pad_approach_start_ns: Optional[int] = None
        self._last_err_xy: Tuple[float, float] = (0.0, 0.0)
        self._last_pad_ned: Optional[Tuple[float, float]] = None
        self._stable_since_ns: Optional[int] = None
        self._lost_since_ns: Optional[int] = None
        self._wait_until_ns: Optional[int] = None
        self._last_vis_z = 99.0
        self._last_horiz_err = 99.0
        self._recovering_transit = False

        # Telemetry & benchmark tracking
        self._mission_start_ns: Optional[int] = None
        self._pad_lock_times: Dict[int, float] = {}
        self._vision_fps = 0.0
        self._prev_vision_stamp_ns: Optional[int] = None
        self._marker_loss_count = 0
        self._was_marker_lost = False
        self._last_cmd_vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._prev_logged_state: Optional[MissionState] = None

        self._bench_logger = BenchmarkLogger(
            enabled=bool(self.get_parameter("enable_benchmark_log").value),
            base_dir=str(self.get_parameter("benchmark_log_dir").value),
            config_tag=str(self.get_parameter("config_tag").value),
            config_snapshot=self._build_config_snapshot(),
        )
        if self._bench_logger.enabled:
            self.get_logger().info(f"Benchmark logging enabled -> {self._bench_logger.run_dir}")

        # ROS 2 pub/sub
        px4_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        for topic in dict.fromkeys(
            ("/fmu/out/vehicle_local_position", _px4_topic("/fmu/out/vehicle_local_position", VehicleLocalPosition))
        ):
            self.create_subscription(VehicleLocalPosition, topic, self._local_pos_cb, px4_qos)
        for topic in dict.fromkeys(
            ("/fmu/out/vehicle_attitude", _px4_topic("/fmu/out/vehicle_attitude", VehicleAttitude))
        ):
            self.create_subscription(VehicleAttitude, topic, self._attitude_cb, px4_qos)
        for topic in dict.fromkeys(
            (
                "/fmu/out/vehicle_status",
                "/fmu/out/vehicle_status_v1",
                _px4_topic("/fmu/out/vehicle_status", VehicleStatus),
            )
        ):
            self.create_subscription(VehicleStatus, topic, self._status_cb, px4_qos)
        for topic in dict.fromkeys(
            ("/fmu/out/battery_status", _px4_topic("/fmu/out/battery_status", BatteryStatus))
        ):
            self.create_subscription(BatteryStatus, topic, self._battery_cb, px4_qos)
        self.create_subscription(String, "/landmark_map/pads", self._map_cb, 10)
        self.create_subscription(String, "/vision/detections", self._vision_cb, 10)
        self.create_subscription(String, "/delivery/orders", self._orders_cb, 10)

        self._offboard_pub = self.create_publisher(
            OffboardControlMode, _px4_topic("/fmu/in/offboard_control_mode", OffboardControlMode), px4_qos
        )
        self._setpoint_pub = self.create_publisher(
            TrajectorySetpoint, _px4_topic("/fmu/in/trajectory_setpoint", TrajectorySetpoint), px4_qos
        )
        self._cmd_pub = self.create_publisher(
            VehicleCommand, _px4_topic("/fmu/in/vehicle_command", VehicleCommand), px4_qos
        )
        self._target_pad_pub = self.create_publisher(Int32, "/vision/target_pad_id", 10)
        self._delivery_status_pub = self.create_publisher(String, "/delivery/status", 10)

        self._dt = 0.05  # 20 Hz control loop
        self.create_timer(self._dt, self._control_loop)
        self.get_logger().info(
            f"mission_state_machine initialized: {len(init_pads)} delivery orders "
            f"(mode={self._delivery.delivery_mode}, opt={self._enable_route_opt}), "
            f"{len(self._avoidance.obstacles)} obstacles."
        )

    def _build_config_snapshot(self) -> dict:
        snapshot: dict = {
            "environment": "real" if self._manual_handoff or self._single_pad_mode else "sitl",
            "obstacles_loaded": len(self._avoidance.obstacles),
        }
        params_path = str(self.get_parameter("params_file_path").value)
        if params_path and os.path.isfile(params_path):
            try:
                with open(params_path, "r", encoding="utf-8") as f:
                    raw = yaml.safe_load(f) or {}
                for node_name in ("vision_node", "landmark_map_node"):
                    if node_name in raw and "ros__parameters" in raw[node_name]:
                        snapshot[node_name] = raw[node_name]["ros__parameters"]
            except Exception as exc:
                self.get_logger().warn(f"Failed to read params_file_path {params_path}: {exc}")

        snapshot["mission_state_machine"] = {
            "kp_xy": self._pid_cfg.kp_xy,
            "ki_xy": self._pid_cfg.ki_xy,
            "kd_xy": self._pid_cfg.kd_xy,
            "max_horiz_vel_mps": self._pid_cfg.max_horiz_vel_mps,
            "marker_loss_grace_sec": self._marker_loss_grace,
            "marker_loss_timeout_sec": self._marker_loss_timeout,
            "marker_loss_low_alt_timeout_sec": self._marker_loss_low_alt_timeout,
            "delivery_mode": self._delivery.delivery_mode,
            "return_to_home": self._return_to_home,
            "enable_route_optimization": self._enable_route_opt,
            "battery_min_remaining_pct": self._safety.cfg.battery_min_remaining_pct,
            "obstacle_safety_margin_m": self._avoidance.safety_margin,
            "landing_mode": self._landing_mode,
            "pad_transition_mode": self._transition_mode,
            "single_pad_mode": self._single_pad_mode,
            "manual_takeoff_handoff": self._manual_handoff,
            "target_pad_sequence": self._delivery.all_pad_ids(),
        }
        return snapshot

    def close_logger(self) -> None:
        status = "COMPLETE" if self._state == MissionState.MISSION_COMPLETE else "INTERRUPTED"
        self._bench_logger.close(mission_status=status)

    def _now_us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    def _local_pos_cb(self, msg: VehicleLocalPosition) -> None:
        self._local_pos = msg

    def _attitude_cb(self, msg: VehicleAttitude) -> None:
        self._attitude = msg

    def _status_cb(self, msg: VehicleStatus) -> None:
        self._status = msg

    def _battery_cb(self, msg: BatteryStatus) -> None:
        now_s = self.get_clock().now().nanoseconds * 1e-9
        self._safety.update_battery(
            remaining_fraction=float(msg.remaining),
            voltage_v=float(msg.voltage_v),
            now_s=now_s,
            connected=bool(msg.connected),
        )

    def _orders_cb(self, msg: String) -> None:
        """Accept dynamic delivery orders on /delivery/orders (JSON list or {'pads': [...]})."""
        try:
            parsed = json.loads(msg.data)
            pads = parsed.get("pads", []) if isinstance(parsed, dict) else parsed
            added = self._delivery.add_orders([int(p) for p in pads])
            if added:
                self.get_logger().info(f"Added dynamic delivery orders: {[o.pad_id for o in added]}")
                if self._enable_route_opt and self._local_pos is not None:
                    self._optimize_delivery_route()
                self._publish_delivery_status()
        except Exception as exc:
            self.get_logger().warn(f"Invalid /delivery/orders payload: {exc}")

    def _map_cb(self, msg: String) -> None:
        data = json.loads(msg.data)
        self._pad_map = {int(k): v for k, v in data.get("pads", {}).items()}
        if self._mission_start_ns is not None:
            now_ns = self.get_clock().now().nanoseconds
            for pid, info in self._pad_map.items():
                if info.get("locked", False) and pid not in self._pad_lock_times:
                    self._pad_lock_times[pid] = (now_ns - self._mission_start_ns) / 1e9

    def _vision_cb(self, msg: String) -> None:
        data = json.loads(msg.data)
        stamp_ns = int(data.get("stamp_ns", 0))
        if self._prev_vision_stamp_ns is not None and stamp_ns > self._prev_vision_stamp_ns:
            dt_s = (stamp_ns - self._prev_vision_stamp_ns) / 1e9
            if 0.005 <= dt_s <= 2.0:
                inst_fps = 1.0 / dt_s
                self._vision_fps = inst_fps if self._vision_fps == 0.0 else (0.3 * inst_fps + 0.7 * self._vision_fps)
        self._prev_vision_stamp_ns = stamp_ns
        self._vision_stamp_ns = stamp_ns
        self._visible_pads = {int(d["pad_id"]): d for d in data.get("detections", [])}

    def _publish_delivery_status(self) -> None:
        payload = self._delivery.summary_dict()
        payload["battery_pct"] = self._safety.remaining_pct
        payload["battery_v"] = self._safety.voltage_v
        msg = String()
        msg.data = json.dumps(payload)
        self._delivery_status_pub.publish(msg)

    def _optimize_delivery_route(self) -> None:
        if self._local_pos is None:
            return
        cur_xy = (float(self._local_pos.x), float(self._local_pos.y))
        pad_positions = {
            pid: (float(info["ned_x"]), float(info["ned_y"]))
            for pid, info in self._pad_map.items()
        }
        seq, total_dist = self._delivery.optimize_route(
            start_xy=cur_xy,
            pad_positions=pad_positions,
            planner=self._avoidance,
            altitude_m=self._transit_alt,
            return_to_home=self._return_to_home,
        )
        self.get_logger().info(
            f"Optimized delivery route (A*+2opt): {seq} | est. total distance = {total_dist:.1f} m"
        )

    def _body_to_ned_xy(self, xb: float, yb: float, zb: float) -> Tuple[float, float]:
        if self._attitude is not None:
            w, qx, qy, qz = (float(v) for v in self._attitude.q)
            r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
            r01 = 2.0 * (qx * qy - w * qz)
            r02 = 2.0 * (qx * qz + w * qy)
            r10 = 2.0 * (qx * qy + w * qz)
            r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
            r12 = 2.0 * (qy * qz - w * qx)
            return (r00 * xb + r01 * yb + r02 * zb, r10 * xb + r11 * yb + r12 * zb)
        yaw = float(self._local_pos.heading)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        return (xb * cos_y - yb * sin_y, xb * sin_y + yb * cos_y)

    def _send_vehicle_cmd(self, command: int, param1: float = 0.0, param2: float = 0.0) -> None:
        msg = VehicleCommand()
        msg.timestamp = self._now_us()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self._cmd_pub.publish(msg)

    def _publish_offboard_mode(self, velocity_mode: bool = False) -> None:
        msg = OffboardControlMode()
        msg.timestamp = self._now_us()
        msg.position = not velocity_mode
        msg.velocity = velocity_mode
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self._offboard_pub.publish(msg)

    def _publish_pos_setpoint(
        self,
        x: float,
        y: float,
        z_ned: float,
        yaw: float = 0.0,
        smooth: bool = False,
        apply_apf: bool = False,
    ) -> None:
        px, py, pz = float(x), float(y), float(z_ned)
        if smooth and self._local_pos is not None:
            cur = (float(self._local_pos.x), float(self._local_pos.y), float(self._local_pos.z))
            px, py, pz = self._carrot.step(cur, (px, py, pz), self._dt)
            if apply_apf:
                px, py = self._avoidance.apply_apf_shield(
                    (cur[0], cur[1]), (px, py), altitude_m=max(0.0, -cur[2])
                )
        else:
            self._carrot.reset()

        msg = TrajectorySetpoint()
        msg.timestamp = self._now_us()
        msg.position = [px, py, pz]
        msg.velocity = [math.nan, math.nan, math.nan]
        msg.yaw = float(yaw)
        self._setpoint_pub.publish(msg)

    def _publish_vel_setpoint(self, vx: float, vy: float, vz: float, yaw: float = 0.0) -> None:
        self._last_cmd_vel = (float(vx), float(vy), float(vz))
        msg = TrajectorySetpoint()
        msg.timestamp = self._now_us()
        msg.position = [math.nan, math.nan, math.nan]
        msg.velocity = [float(vx), float(vy), float(vz)]
        msg.yaw = float(yaw)
        self._setpoint_pub.publish(msg)

    def _clear_route(self) -> None:
        self._active_route.clear()
        self._route_goal = None

    def _follow_safe_route_to(self, goal_x: float, goal_y: float, altitude_m: float) -> bool:
        """Navigate along an A*+APF collision-free path to (goal_x, goal_y). Returns True on arrival."""
        cur_xy = (float(self._local_pos.x), float(self._local_pos.y))
        goal_xy = (float(goal_x), float(goal_y))

        if (
            self._route_goal is None
            or math.hypot(self._route_goal[0] - goal_xy[0], self._route_goal[1] - goal_xy[1]) > 0.35
            or not self._active_route
        ):
            self._active_route = self._avoidance.plan_path(cur_xy, goal_xy, altitude_m=altitude_m)
            self._route_goal = goal_xy

        wx, wy = self._active_route[0]
        self._publish_pos_setpoint(wx, wy, -altitude_m, smooth=True, apply_apf=True)

        if math.hypot(cur_xy[0] - wx, cur_xy[1] - wy) < self._wp_tol:
            self._active_route.pop(0)
            if not self._active_route:
                self._route_goal = None
                return True
        return False

    def _arm_and_offboard(self) -> None:
        self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)

    def _trigger_landing(self) -> None:
        if self._landing_mode == "auto_land":
            self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND, 0.0, 0.0)
        else:
            self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, 21196.0)

    def _current_pad(self) -> int:
        order = self._delivery.current_order()
        return order.pad_id if order is not None else -1

    def _notify_vision_target(self) -> None:
        pid = self._current_pad()
        if pid != -1:
            msg = Int32()
            msg.data = int(pid)
            self._target_pad_pub.publish(msg)

    def _control_loop(self) -> None:
        if self._local_pos is None or not (self._local_pos.xy_valid and self._local_pos.z_valid):
            return
        if self._mission_start_ns is None:
            self._mission_start_ns = self.get_clock().now().nanoseconds

        use_vel = self._state == MissionState.VISUAL_APPROACH
        self._publish_offboard_mode(velocity_mode=use_vel)
        if use_vel:
            self._carrot.reset()
        else:
            self._last_cmd_vel = (0.0, 0.0, 0.0)

        self._step_state_machine()
        self._record_telemetry_tick()

    def _record_telemetry_tick(self) -> None:
        if not self._bench_logger.enabled or self._mission_start_ns is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        t_sec = (now_ns - self._mission_start_ns) / 1e9
        target_pad_id = self._current_pad()
        det = self._visible_pads.get(target_pad_id) if target_pad_id != -1 else None

        if det is not None:
            err_x, err_y = self._body_to_ned_xy(float(det["x_body"]), float(det["y_body"]), float(det["z_body"]))
            err_xy = math.hypot(err_x, err_y)
            marker_scale = str(det.get("scale", "none"))
            marker_detected = True
        else:
            err_x, err_y, err_xy = None, None, None
            marker_scale = "none"
            marker_detected = False

        self._bench_logger.record_tick(
            timestamp_sec=t_sec,
            state=self._state.name,
            target_pad_id=target_pad_id,
            marker_scale=marker_scale,
            drone_x=float(self._local_pos.x),
            drone_y=float(self._local_pos.y),
            drone_z=float(self._local_pos.z),
            err_x=err_x,
            err_y=err_y,
            err_xy=err_xy,
            cmd_vx=self._last_cmd_vel[0],
            cmd_vy=self._last_cmd_vel[1],
            cmd_vz=self._last_cmd_vel[2],
            vision_fps=self._vision_fps,
            marker_detected=marker_detected,
        )
        if self._prev_logged_state != self._state:
            self._bench_logger.flush_timeseries()
            if self._state == MissionState.MISSION_COMPLETE:
                self._bench_logger.write_summaries(mission_status="COMPLETE")
            self._prev_logged_state = self._state

    def _start_next_delivery(self, wait_rearm_first: bool = False) -> None:
        """Select next pending order, run battery safety check, and transition state."""
        self._reset_approach_state()
        self._clear_route()
        self._pad_approach_start_ns = None
        self._last_err_xy = (0.0, 0.0)
        self._marker_loss_count = 0
        self._recovering_transit = False

        order = self._delivery.start_next_order()
        if order is None:
            self._publish_delivery_status()
            if self._return_to_home:
                if wait_rearm_first and self._transition_mode == "disarm_rearm":
                    self._schedule_rearm(MissionState.RETURN_HOME)
                else:
                    self._state = MissionState.RETURN_HOME
                    self.get_logger().info("All deliveries done -> RETURN_HOME (0, 0)")
            else:
                self._state = MissionState.MISSION_COMPLETE
                self.get_logger().info("State -> MISSION_COMPLETE (All orders processed)")
            return

        # Pre-leg battery safety check
        pad_info = self._pad_map.get(order.pad_id)
        if pad_info is not None and self._local_pos is not None:
            cur_xy = (float(self._local_pos.x), float(self._local_pos.y))
            pad_xy = (float(pad_info["ned_x"]), float(pad_info["ned_y"]))
            verdict = self._safety.check_battery_for_leg(cur_xy, pad_xy, self._delivery.home_ned)
            if not verdict.safe and verdict.action == "RTL":
                aborted = self._delivery.abort_all_pending(verdict.reason)
                self._publish_delivery_status()
                self.get_logger().warn(
                    f"Battery safety triggered ({verdict.reason}) -> aborted {aborted} orders -> RETURN_HOME"
                )
                if wait_rearm_first and self._transition_mode == "disarm_rearm":
                    self._schedule_rearm(MissionState.RETURN_HOME)
                else:
                    self._state = MissionState.RETURN_HOME
                return

        self._publish_delivery_status()
        self._notify_vision_target()
        if wait_rearm_first and self._transition_mode == "disarm_rearm":
            self._schedule_rearm(MissionState.TRANSIT_TO_PAD)
        else:
            self._state = MissionState.TRANSIT_TO_PAD
            self.get_logger().info(f"State -> TRANSIT_TO_PAD ({order.order_id} -> Pad {order.pad_id})")

    def _schedule_rearm(self, next_state: MissionState) -> None:
        self._next_state_after_rearm = next_state
        self._wait_until_ns = self.get_clock().now().nanoseconds + int(self._rearm_wait * 1e9)
        self._state = MissionState.WAIT_REARM
        self.get_logger().info(f"State -> WAIT_REARM (next: {next_state.name})")

    def _step_state_machine(self) -> None:
        if self._state == MissionState.INIT:
            if self._manual_handoff:
                self._publish_pos_setpoint(self._local_pos.x, self._local_pos.y, self._local_pos.z)
                is_offboard = (
                    self._status is not None
                    and self._status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                    and self._status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                )
                if is_offboard:
                    if self._single_pad_mode:
                        self._start_next_delivery(wait_rearm_first=False)
                    else:
                        self._state = MissionState.GRID_SEARCH
                        self.get_logger().info("Pilot Offboard handoff -> GRID_SEARCH")
            else:
                self._publish_pos_setpoint(self._local_pos.x, self._local_pos.y, -self._search_alt)
                self._offboard_counter += 1
                if self._offboard_counter >= 30:
                    self._arm_and_offboard()
                    self._state = MissionState.ARM_AND_TAKEOFF
                    self.get_logger().info("State -> ARM_AND_TAKEOFF")

        elif self._state == MissionState.ARM_AND_TAKEOFF:
            self._publish_pos_setpoint(0.0, 0.0, -self._search_alt, smooth=True)
            if abs(self._local_pos.z + self._search_alt) < 0.35:
                self._clear_route()
                self._state = MissionState.GRID_SEARCH
                self.get_logger().info("State -> GRID_SEARCH (Obstacle-Safe Lawnmower)")

        elif self._state == MissionState.GRID_SEARCH:
            target_ids = self._delivery.all_pad_ids()
            all_locked = all(self._pad_map.get(pid, {}).get("locked", False) for pid in target_ids)
            if all_locked or self._wp_idx >= len(self._waypoints):
                self._clear_route()
                if self._enable_route_opt:
                    self._optimize_delivery_route()
                self._start_next_delivery(wait_rearm_first=False)
                return

            wx, wy = self._waypoints[self._wp_idx]
            if self._follow_safe_route_to(wx, wy, self._search_alt):
                self._wp_idx += 1

        elif self._state == MissionState.TRANSIT_TO_PAD:
            pad_id = self._current_pad()
            if pad_id == -1:
                self._start_next_delivery(wait_rearm_first=False)
                return

            if self._recovering_transit and -float(self._local_pos.z) >= min(self._transit_alt - 0.5, 1.8):
                self._recovering_transit = False

            if not self._recovering_transit and pad_id in self._visible_pads:
                det = self._visible_pads[pad_id]
                vis_err = math.hypot(float(det["x_body"]), float(det["y_body"]))
                speed_xy = math.hypot(float(self._local_pos.vx), float(self._local_pos.vy))
                if vis_err < 0.85 and speed_xy < 0.65:
                    self._reset_approach_state()
                    self._clear_route()
                    self._delivery.mark_dropping()
                    self._publish_delivery_status()
                    self._state = MissionState.VISUAL_APPROACH
                    self.get_logger().info(f"State -> VISUAL_APPROACH (Pad {pad_id})")
                    return

                yaw = float(self._local_pos.heading)
                dx_n, dy_e = self._body_to_ned_xy(float(det["x_body"]), float(det["y_body"]), float(det["z_body"]))
                tx = float(self._local_pos.x) + dx_n
                ty = float(self._local_pos.y) + dy_e
                self._publish_pos_setpoint(tx, ty, -self._transit_alt, yaw, smooth=True, apply_apf=True)
                return

            pad_info = self._pad_map.get(pad_id)
            if pad_info is None:
                if self._single_pad_mode:
                    hold_z = self._local_pos.z if self._manual_handoff else -self._transit_alt
                    self._publish_pos_setpoint(self._local_pos.x, self._local_pos.y, hold_z)
                    return
                self.get_logger().warn(f"Pad {pad_id} not mapped -> ABORTED")
                self._delivery.mark_aborted("pad_not_mapped")
                self._start_next_delivery(wait_rearm_first=False)
                return

            self._follow_safe_route_to(float(pad_info["ned_x"]), float(pad_info["ned_y"]), self._transit_alt)

        elif self._state == MissionState.VISUAL_APPROACH:
            self._handle_visual_approach()

        elif self._state == MissionState.WAIT_REARM:
            self._publish_pos_setpoint(self._local_pos.x, self._local_pos.y, -self._transit_alt)
            if self._wait_until_ns is not None and self.get_clock().now().nanoseconds >= self._wait_until_ns:
                self._arm_and_offboard()
                self._clear_route()
                self._state = self._next_state_after_rearm
                self._notify_vision_target()
                self.get_logger().info(f"Re-armed -> {self._state.name}")

        elif self._state == MissionState.RETURN_HOME:
            hx, hy = self._delivery.home_ned
            if self._follow_safe_route_to(hx, hy, self._transit_alt):
                self._trigger_landing()
                if self._delivery.delivery_mode == "hub_and_spoke" and self._delivery.pending_orders():
                    self.get_logger().info("Returned to Home Depot -> picking up next order")
                    self._start_next_delivery(wait_rearm_first=True)
                else:
                    self._state = MissionState.MISSION_COMPLETE
                    self._publish_delivery_status()
                    self.get_logger().info("State -> MISSION_COMPLETE (Returned Home safely)")

        elif self._state == MissionState.MISSION_COMPLETE:
            self._publish_pos_setpoint(self._local_pos.x, self._local_pos.y, self._local_pos.z)

    def _reset_approach_state(self) -> None:
        self._pid.reset()
        self._stable_since_ns = None
        self._lost_since_ns = None
        self._touchdown_hover_since_ns = None
        self._was_marker_lost = False
        self._last_vis_z = 99.0
        self._last_horiz_err = 99.0

    def _complete_current_delivery(self, err_xy: float) -> None:
        self._delivery.mark_delivered(err_xy)
        self._publish_delivery_status()
        if self._delivery.delivery_mode == "hub_and_spoke" and self._delivery.pending_orders():
            self._reset_approach_state()
            self._clear_route()
            if self._transition_mode == "disarm_rearm":
                self._schedule_rearm(MissionState.RETURN_HOME)
            else:
                self._state = MissionState.RETURN_HOME
        else:
            self._start_next_delivery(wait_rearm_first=True)

    def _log_benchmark(
        self, pad_id: int, err_x: float, err_y: float, err_xy: float, z_final: float, reason: str
    ) -> None:
        now_ns = self.get_clock().now().nanoseconds
        dur_s = (now_ns - self._pad_approach_start_ns) / 1e9 if self._pad_approach_start_ns else 0.0
        final_trigger = "timeout" if reason == "touchdown_timeout" else self._landing_mode
        status = "FAIL" if reason in ("touchdown_timeout", "unsafe_pad") else "SUCCESS"

        self._bench_logger.record_pad_summary(
            pad_id=pad_id,
            lock_time_sec=self._pad_lock_times.get(pad_id),
            approach_duration_sec=dur_s,
            err_x_final_m=err_x,
            err_y_final_m=err_y,
            err_xy_final_m=err_xy,
            z_final_m=z_final,
            marker_loss_count=self._marker_loss_count,
            final_trigger=final_trigger,
            reason=reason,
            status=status,
        )

        if not self._benchmark_csv:
            return
        try:
            os.makedirs(os.path.dirname(self._benchmark_csv), exist_ok=True)
            file_exists = os.path.isfile(self._benchmark_csv)
            with open(self._benchmark_csv, "a", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                if not file_exists:
                    writer.writerow(
                        ["timestamp", "pad_id", "err_x", "err_y", "err_xy", "z_final", "duration_s", "reason"]
                    )
                writer.writerow(
                    [
                        datetime.now().isoformat(timespec="seconds"),
                        pad_id,
                        f"{err_x:.4f}",
                        f"{err_y:.4f}",
                        f"{err_xy:.4f}",
                        f"{z_final:.3f}",
                        f"{dur_s:.2f}",
                        reason,
                    ]
                )
        except Exception as exc:
            self.get_logger().warn(f"Failed to write benchmark CSV: {exc}")

    def _handle_visual_approach(self) -> None:
        pad_id = self._current_pad()
        det = self._visible_pads.get(pad_id)
        now_ns = self.get_clock().now().nanoseconds
        if self._pad_approach_start_ns is None:
            self._pad_approach_start_ns = now_ns

        if det is None:
            self._handle_marker_loss(pad_id, now_ns)
            return

        self._lost_since_ns = None
        self._was_marker_lost = False

        xb, yb, z_vis = float(det["x_body"]), float(det["y_body"]), float(det["z_body"])
        yaw = float(self._local_pos.heading)
        err_n, err_e = self._body_to_ned_xy(xb, yb, z_vis)
        horiz_err = math.hypot(err_n, err_e)

        self._last_vis_z = z_vis
        self._last_horiz_err = horiz_err
        self._last_err_xy = (err_n, err_e)
        self._last_pad_ned = (float(self._local_pos.x) + err_n, float(self._local_pos.y) + err_e)

        vx, vy, vz = self._pid.compute_velocity(err_n, err_e, z_vis, self._dt, self._vision_stamp_ns)
        self._publish_vel_setpoint(vx, vy, vz, yaw)

        if z_vis <= self._pid_cfg.touchdown_altitude_m:
            if self._touchdown_hover_since_ns is None:
                self._touchdown_hover_since_ns = now_ns

            # Pre-touchdown landing zone safety verification (clearance, tilt, lateral drift)
            att_q = tuple(float(v) for v in self._attitude.q) if self._attitude is not None else None
            vel_xy = (float(self._local_pos.vx), float(self._local_pos.vy))
            zone_check = self._safety.check_landing_zone(
                pad_ned_xy=self._last_pad_ned,
                obstacle_planner=self._avoidance,
                attitude_q=att_q,
                vel_xy=vel_xy,
            )
            if zone_check.action == "ABORT_PAD":
                self.get_logger().warn(f"Unsafe landing zone Pad {pad_id} ({zone_check.reason}) -> ABORTED")
                self._log_benchmark(pad_id, err_n, err_e, horiz_err, z_vis, "unsafe_pad")
                self._delivery.mark_aborted(zone_check.reason)
                self._start_next_delivery(wait_rearm_first=False)
                return

            if horiz_err <= self._pid_cfg.align_tolerance_final_m and zone_check.safe:
                if self._stable_since_ns is None:
                    self._stable_since_ns = now_ns
                elif (now_ns - self._stable_since_ns) >= int(self._stable_hold * 1e9):
                    self.get_logger().info(f"Delivered & Touchdown Pad {pad_id} (z={z_vis:.2f}m, err={horiz_err:.3f}m)")
                    self._log_benchmark(pad_id, err_n, err_e, horiz_err, z_vis, "touchdown_gated")
                    self._trigger_landing()
                    self._complete_current_delivery(horiz_err)
            else:
                self._stable_since_ns = None
                if (now_ns - self._touchdown_hover_since_ns) >= int(self._touchdown_timeout * 1e9):
                    self.get_logger().warn(f"Touchdown timeout Pad {pad_id} (err={horiz_err:.3f}m) -> land")
                    self._log_benchmark(pad_id, err_n, err_e, horiz_err, z_vis, "touchdown_timeout")
                    self._trigger_landing()
                    self._complete_current_delivery(horiz_err)
        else:
            self._touchdown_hover_since_ns = None
            self._stable_since_ns = None

    def _handle_marker_loss(self, pad_id: int, now_ns: int) -> None:
        if self._lost_since_ns is None:
            self._lost_since_ns = now_ns
        lost_dur_s = (now_ns - self._lost_since_ns) / 1e9
        if lost_dur_s >= self._marker_loss_grace and not self._was_marker_lost:
            self._marker_loss_count += 1
            self._was_marker_lost = True

        loss_timeout_s = (
            self._marker_loss_low_alt_timeout
            if self._last_vis_z <= 0.60
            else self._marker_loss_timeout
        )
        if lost_dur_s >= loss_timeout_s:
            self._lost_since_ns = None
            self._was_marker_lost = False
            self._stable_since_ns = None
            if self._last_vis_z <= 0.90 and self._last_horiz_err <= max(
                self._pid_cfg.align_tolerance_final_m * 1.25, 0.05
            ):
                self.get_logger().info(
                    f"Final handoff Pad {pad_id} (last z={self._last_vis_z:.2f}m, err={self._last_horiz_err:.3f}m)"
                )
                self._log_benchmark(
                    pad_id,
                    self._last_err_xy[0],
                    self._last_err_xy[1],
                    self._last_horiz_err,
                    self._last_vis_z,
                    "final_handoff",
                )
                self._trigger_landing()
                self._complete_current_delivery(self._last_horiz_err)
                return
            retries = self._pad_retry_counts.get(pad_id, 0) + 1
            self._pad_retry_counts[pad_id] = retries
            if retries >= 3:
                self.get_logger().warn(f"Pad {pad_id} occluded/lost {retries} times -> ABORTED")
                self._delivery.mark_aborted("marker_occluded")
                self._start_next_delivery(wait_rearm_first=False)
                return
            self._recovering_transit = True
            self._clear_route()
            self._state = MissionState.TRANSIT_TO_PAD
            self.get_logger().warn(f"Lost Pad {pad_id} >{loss_timeout_s:.1f}s ({retries}/3) -> TRANSIT_TO_PAD")
            return

        if self._blind_descent_on_loss and self._last_pad_ned is not None and self._last_vis_z <= 1.8:
            err_n = self._last_pad_ned[0] - float(self._local_pos.x)
            err_e = self._last_pad_ned[1] - float(self._local_pos.y)
            horiz_err = math.hypot(err_n, err_e)
            z_est = max(0.0, -float(self._local_pos.z))
            if z_est <= self._pid_cfg.touchdown_altitude_m:
                self._log_benchmark(pad_id, err_n, err_e, horiz_err, z_est, "blind_touchdown")
                self._trigger_landing()
                self._complete_current_delivery(horiz_err)
                return
            mv = self._pid_cfg.max_horiz_vel_mps
            vx = max(-mv, min(mv, self._pid_cfg.kp_xy * err_n))
            vy = max(-mv, min(mv, self._pid_cfg.kp_xy * err_e))
            self._publish_vel_setpoint(vx, vy, self._pid_cfg.descent_speed_near_mps, self._local_pos.heading)
            return

        # Smooth wind-resistant coast toward last known pad center during brief dropouts
        if self._last_pad_ned is not None:
            err_n = self._last_pad_ned[0] - float(self._local_pos.x)
            err_e = self._last_pad_ned[1] - float(self._local_pos.y)
            coast_kp = 0.7 * self._pid_cfg.kp_xy
            mv = self._pid_cfg.max_horiz_vel_mps
            vx = max(-mv, min(mv, coast_kp * err_n))
            vy = max(-mv, min(mv, coast_kp * err_e))
            self._publish_vel_setpoint(vx, vy, 0.0, self._local_pos.heading)
            return

        self._publish_vel_setpoint(0.0, 0.0, 0.0, self._local_pos.heading)


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = MissionStateMachine()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_logger()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
