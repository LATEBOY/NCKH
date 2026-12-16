"""Mission state machine: Takeoff -> Lawnmower Search -> Multi-Pad Precision Landing."""

from enum import Enum, auto
import json
import math
import os
from typing import Dict, List, Optional, Sequence, Tuple
import yaml

from drone_precision_landing.benchmark_logger import BenchmarkLogger

from px4_msgs.msg import (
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
from std_msgs.msg import String

Obstacle = Tuple[float, float, float, float]  # (north_m, east_m, radius_m, height_m)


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
    MISSION_COMPLETE = auto()


def parse_static_obstacles(raw_json: str) -> List[Obstacle]:
    """Parse JSON list of NED obstacles: [north, east, radius_m, height_m] or dict."""
    if not raw_json or not raw_json.strip():
        return []
    data = json.loads(raw_json)
    if not isinstance(data, list):
        raise ValueError("static_obstacles_json must be a JSON list")
    obstacles: List[Obstacle] = []
    for item in data:
        if isinstance(item, (list, tuple)) and len(item) == 4:
            n, e, r, h = (float(v) for v in item)
        elif isinstance(item, dict):
            n = float(item["north"])
            e = float(item["east"])
            r = float(item.get("radius_m", item["radius"]))
            h = float(item.get("height_m", item["height"]))
        else:
            raise ValueError(f"Invalid obstacle entry: {item!r}")
        if not all(math.isfinite(v) for v in (n, e, r, h)) or r <= 0.0 or h <= 0.0:
            raise ValueError(f"Invalid obstacle dimensions: {(n, e, r, h)!r}")
        obstacles.append((n, e, r, h))
    return obstacles


def segment_circle_hit(
    a: Tuple[float, float], b: Tuple[float, float], center: Tuple[float, float], radius: float
) -> Tuple[bool, float, float]:
    """Return (intersects, t_closest_in_0_1, min_dist) for 2D segment a->b vs circle."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    len2 = dx * dx + dy * dy
    if len2 < 1e-12:
        dist = math.hypot(a[0] - center[0], a[1] - center[1])
        return (dist < radius - 1e-6, 0.0, dist)
    t = ((center[0] - a[0]) * dx + (center[1] - a[1]) * dy) / len2
    t = max(0.0, min(1.0, t))
    px, py = a[0] + t * dx, a[1] + t * dy
    dist = math.hypot(px - center[0], py - center[1])
    return (dist < radius - 1e-6, t, dist)


def _route_has_hit(
    pts: Sequence[Tuple[float, float]], obstacles: Sequence[Obstacle], xy_margin: float
) -> bool:
    for i in range(len(pts) - 1):
        for cn, ce, r, _ in obstacles:
            hit, _, _ = segment_circle_hit(pts[i], pts[i + 1], (cn, ce), r + xy_margin)
            if hit:
                return True
    return False


def _build_detour_branch(
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
    active: Sequence[Obstacle],
    xy_margin: float,
    max_detours: int,
    first_side: Optional[float] = None,
) -> Optional[List[Tuple[float, float]]]:
    route: List[Tuple[float, float]] = [start_xy]
    cur = start_xy
    for step in range(max_detours):
        first_hit: Optional[Tuple[float, Obstacle]] = None
        for obs in active:
            hit, t, _ = segment_circle_hit(cur, goal_xy, (obs[0], obs[1]), obs[2] + xy_margin)
            if hit and (first_hit is None or t < first_hit[0]):
                first_hit = (t, obs)
        if first_hit is None:
            route.append(goal_xy)
            return route[1:] if not _route_has_hit(route, active, xy_margin) else None

        cn, ce, r, _ = first_hit[1]
        dx, dy = goal_xy[0] - cur[0], goal_xy[1] - cur[1]
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-6:
            return None
        ux, uy = dx / seg_len, dy / seg_len
        r_clear = r + xy_margin + 0.15
        a_u = (cur[0] - cn) * ux + (cur[1] - ce) * uy
        b_u = (goal_xy[0] - cn) * ux + (goal_xy[1] - ce) * uy
        u1 = max(a_u, -r_clear)
        u2 = min(b_u, r_clear)

        sides = (first_side,) if (step == 0 and first_side is not None) else (1.0, -1.0)
        best_pts: Optional[List[Tuple[float, float]]] = None
        best_score = float("inf")
        for side in sides:
            nx, ny = -uy * side, ux * side
            p1 = (cn + u1 * ux + r_clear * nx, ce + u1 * uy + r_clear * ny)
            p2 = (cn + u2 * ux + r_clear * nx, ce + u2 * uy + r_clear * ny)
            cand = (
                [(0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1]))]
                if math.hypot(p2[0] - p1[0], p2[1] - p1[1]) < 0.25
                else [p1, p2]
            )
            chain = [cur] + cand + [goal_xy]
            score = sum(
                math.hypot(chain[i + 1][0] - chain[i][0], chain[i + 1][1] - chain[i][1])
                for i in range(len(chain) - 1)
            )
            for pt in cand:
                for o_n, o_e, o_r, _ in active:
                    if math.hypot(pt[0] - o_n, pt[1] - o_e) < o_r + xy_margin - 1e-6:
                        score += 1e6
            for i in range(len(chain) - 1):
                for o_n, o_e, o_r, _ in active:
                    hit, _, _ = segment_circle_hit(chain[i], chain[i + 1], (o_n, o_e), o_r + xy_margin)
                    if hit:
                        score += 100.0
            if score < best_score:
                best_score = score
                best_pts = cand

        if best_pts is None or best_score >= 1e6:
            return None
        route.extend(best_pts)
        cur = best_pts[-1]
    return None


def plan_safe_route(
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
    alt_m: float,
    obstacles: Sequence[Obstacle],
    xy_margin: float = 0.75,
    z_margin: float = 0.60,
    max_detours: int = 6,
) -> Tuple[List[Tuple[float, float]], float]:
    """Compute collision-free 2D detour waypoints (or safe climb altitude fallback)."""
    active = [o for o in obstacles if alt_m < o[3] + z_margin]
    if not active:
        return [goal_xy], alt_m

    climb_alt = max(alt_m, max(o[3] for o in active) + z_margin)

    # If goal lies inside an inflated active obstacle, climb over instead of detouring
    for cn, ce, r, _ in active:
        if math.hypot(goal_xy[0] - cn, goal_xy[1] - ce) < r + xy_margin - 1e-6:
            return [goal_xy], climb_alt

    prefix: List[Tuple[float, float]] = []
    cur = start_xy
    # If start is inside an inflated obstacle (e.g. pushed by wind), step radially clear first
    for cn, ce, r, _ in active:
        d = math.hypot(cur[0] - cn, cur[1] - ce)
        r_clear = r + xy_margin + 0.15
        if d < r + xy_margin - 1e-6:
            ux, uy = ((cur[0] - cn) / d, (cur[1] - ce) / d) if d > 1e-6 else (1.0, 0.0)
            cur = (cn + ux * r_clear, ce + uy * r_clear)
            prefix.append(cur)

    # Try both initial detour sides and choose the shortest collision-free 2D path
    best_wps: Optional[List[Tuple[float, float]]] = None
    best_len = float("inf")
    for side in (1.0, -1.0):
        branch = _build_detour_branch(cur, goal_xy, active, xy_margin, max_detours, first_side=side)
        if branch is None:
            continue
        full = prefix + branch
        pts = [cur] + branch
        path_len = sum(
            math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            for i in range(len(pts) - 1)
        )
        if path_len < best_len:
            best_len = path_len
            best_wps = full

    if best_wps is not None:
        return best_wps, alt_m
    return [goal_xy], climb_alt


def apply_obstacle_velocity_guard(
    pos_xy: Tuple[float, float],
    alt_m: float,
    vx: float,
    vy: float,
    obstacles: Sequence[Obstacle],
    xy_margin: float,
    z_margin: float,
    max_vel: float,
) -> Tuple[float, float]:
    """Prevent horizontal velocity from pushing the drone into any nearby static obstacle."""
    if not obstacles:
        return vx, vy
    gx, gy = vx, vy
    for cn, ce, r, h in obstacles:
        if alt_m >= h + z_margin:
            continue
        dx, dy = pos_xy[0] - cn, pos_xy[1] - ce
        dist = math.hypot(dx, dy)
        r_eff = r + xy_margin
        if dist < r_eff:
            nx, ny = (dx / dist, dy / dist) if dist > 1e-6 else (1.0, 0.0)
            v_rad = gx * nx + gy * ny
            if v_rad < 0.0:
                gx -= v_rad * nx
                gy -= v_rad * ny
            rep = min(max_vel, 0.8 * (r_eff - dist))
            gx += rep * nx
            gy += rep * ny
    speed = math.hypot(gx, gy)
    if speed > max_vel and speed > 1e-6:
        scale = max_vel / speed
        gx *= scale
        gy *= scale
    return gx, gy


def _generate_lawnmower(
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    spacing: float,
    obstacles: Sequence[Obstacle] = (),
    alt_m: float = 4.0,
    xy_margin: float = 0.75,
    z_margin: float = 0.60,
) -> List[Tuple[float, float]]:
    waypoints: List[Tuple[float, float]] = []
    y = y_min
    forward = True
    while y <= y_max + 1e-6:
        pts = [(x_min, y), (x_max, y)] if forward else [(x_max, y), (x_min, y)]
        for wx, wy in pts:
            for cn, ce, r, h in obstacles:
                if alt_m >= h + z_margin:
                    continue
                d = math.hypot(wx - cn, wy - ce)
                r_clear = r + xy_margin + 0.15
                if d < r + xy_margin:
                    ux, uy = ((wx - cn) / d, (wy - ce) / d) if d > 1e-6 else (1.0, 0.0)
                    wx, wy = cn + ux * r_clear, ce + uy * r_clear
            waypoints.append((wx, wy))
        forward = not forward
        y += spacing
    return waypoints


class MissionStateMachine(Node):
    """Controls PX4 Offboard flight through search, mapping, and landing on pads 1-4."""

    def __init__(self) -> None:
        super().__init__("mission_state_machine")

        self.declare_parameter("search_altitude_m", 4.0)
        self.declare_parameter("transit_altitude_m", 2.5)
        self.declare_parameter("cruise_speed_mps", 0.9)
        self.declare_parameter("climb_speed_mps", 0.7)
        self.declare_parameter("lawnmower_x_min", 0.0)
        self.declare_parameter("lawnmower_x_max", 10.0)
        self.declare_parameter("lawnmower_y_min", 0.0)
        self.declare_parameter("lawnmower_y_max", 10.0)
        self.declare_parameter("lawnmower_lane_spacing_m", 2.5)
        self.declare_parameter("waypoint_tolerance_m", 0.35)

        self.declare_parameter("kp_xy", 0.70)
        self.declare_parameter("ki_xy", 0.12)
        self.declare_parameter("kd_xy", 0.20)
        self.declare_parameter("max_horiz_vel_mps", 0.8)
        self.declare_parameter("descent_speed_far_mps", 0.45)
        self.declare_parameter("descent_speed_near_mps", 0.22)
        self.declare_parameter("align_tolerance_far_m", 0.35)
        self.declare_parameter("align_tolerance_final_m", 0.05)
        self.declare_parameter("touchdown_altitude_m", 0.50)
        self.declare_parameter("touchdown_timeout_sec", 6.0)
        self.declare_parameter("blind_descent_on_loss", False)
        self.declare_parameter("stable_hold_sec", 0.5)
        self.declare_parameter("marker_loss_grace_sec", 0.30)
        self.declare_parameter("marker_loss_timeout_sec", 2.0)
        self.declare_parameter("marker_loss_low_alt_timeout_sec", 0.60)
        self.declare_parameter("static_obstacles_json", "[]")
        self.declare_parameter("obstacle_safety_margin_m", 0.75)
        self.declare_parameter("obstacle_vertical_margin_m", 0.60)
        self.declare_parameter("benchmark_csv_path", "logs/landing_benchmark.csv")
        self.declare_parameter("enable_benchmark_log", True)
        self.declare_parameter("benchmark_log_dir", "benchmark_logs")
        self.declare_parameter("config_tag", "baseline")
        self.declare_parameter("params_file_path", "")

        self.declare_parameter("landing_mode", "force_disarm")
        self.declare_parameter("pad_transition_mode", "disarm_rearm")
        self.declare_parameter("rearm_wait_sec", 3.0)
        self.declare_parameter("target_pad_sequence", [1, 2, 3, 4])
        self.declare_parameter("single_pad_mode", False)
        self.declare_parameter("manual_takeoff_handoff", False)

        self._search_alt = float(self.get_parameter("search_altitude_m").value)
        self._transit_alt = float(self.get_parameter("transit_altitude_m").value)
        self._cruise_speed = max(0.2, float(self.get_parameter("cruise_speed_mps").value))
        self._climb_speed = max(0.2, float(self.get_parameter("climb_speed_mps").value))
        self._wp_tol = float(self.get_parameter("waypoint_tolerance_m").value)
        self._kp_xy = float(self.get_parameter("kp_xy").value)
        self._ki_xy = float(self.get_parameter("ki_xy").value)
        self._kd_xy = float(self.get_parameter("kd_xy").value)
        self._max_vel = float(self.get_parameter("max_horiz_vel_mps").value)
        self._vz_far = float(self.get_parameter("descent_speed_far_mps").value)
        self._vz_near = float(self.get_parameter("descent_speed_near_mps").value)
        self._tol_far = float(self.get_parameter("align_tolerance_far_m").value)
        self._tol_final = float(self.get_parameter("align_tolerance_final_m").value)
        self._touchdown_alt = float(self.get_parameter("touchdown_altitude_m").value)
        self._touchdown_timeout = float(self.get_parameter("touchdown_timeout_sec").value)
        self._blind_descent_on_loss = bool(self.get_parameter("blind_descent_on_loss").value)
        self._last_pad_ned: Optional[tuple] = None
        self._stable_hold = float(self.get_parameter("stable_hold_sec").value)
        self._marker_loss_grace = max(0.0, float(self.get_parameter("marker_loss_grace_sec").value))
        self._marker_loss_timeout = max(0.3, float(self.get_parameter("marker_loss_timeout_sec").value))
        self._marker_loss_low_alt_timeout = max(
            0.2, float(self.get_parameter("marker_loss_low_alt_timeout_sec").value)
        )
        self._obs_xy_margin = max(0.0, float(self.get_parameter("obstacle_safety_margin_m").value))
        self._obs_z_margin = max(0.0, float(self.get_parameter("obstacle_vertical_margin_m").value))
        raw_obs = str(self.get_parameter("static_obstacles_json").value)
        try:
            self._static_obstacles: List[Obstacle] = parse_static_obstacles(raw_obs)
        except Exception as exc:
            self.get_logger().error(f"Invalid static_obstacles_json ({exc}); obstacle avoidance disabled.")
            self._static_obstacles = []
        self._benchmark_csv = str(self.get_parameter("benchmark_csv_path").value)
        self._landing_mode = str(self.get_parameter("landing_mode").value)
        self._transition_mode = str(self.get_parameter("pad_transition_mode").value)
        self._rearm_wait = float(self.get_parameter("rearm_wait_sec").value)
        self._pad_queue: List[int] = [int(p) for p in self.get_parameter("target_pad_sequence").value]
        self._single_pad_mode = bool(self.get_parameter("single_pad_mode").value)
        self._manual_handoff = bool(self.get_parameter("manual_takeoff_handoff").value)
        if self._single_pad_mode and len(self._pad_queue) > 1:
            self._pad_queue = [self._pad_queue[0]]

        self._waypoints = _generate_lawnmower(
            float(self.get_parameter("lawnmower_x_min").value),
            float(self.get_parameter("lawnmower_x_max").value),
            float(self.get_parameter("lawnmower_y_min").value),
            float(self.get_parameter("lawnmower_y_max").value),
            float(self.get_parameter("lawnmower_lane_spacing_m").value),
            obstacles=self._static_obstacles,
            alt_m=self._search_alt,
            xy_margin=self._obs_xy_margin,
            z_margin=self._obs_z_margin,
        )
        self._wp_idx = 0
        self._pad_idx = 0
        self._detour_wps: List[Tuple[float, float]] = []
        self._detour_alt: float = self._transit_alt
        self._detour_goal: Optional[Tuple[float, float, float]] = None

        self._state = MissionState.INIT
        self._local_pos: Optional[VehicleLocalPosition] = None
        self._attitude: Optional[VehicleAttitude] = None
        self._status: Optional[VehicleStatus] = None
        self._pad_map: Dict[int, dict] = {}
        self._visible_pads: Dict[int, dict] = {}

        self._offboard_counter = 0
        self._prev_err_xy: Optional[Tuple[float, float]] = None
        self._int_err_xy: Tuple[float, float] = (0.0, 0.0)
        self._prev_d_xy: Tuple[float, float] = (0.0, 0.0)
        self._vision_stamp_ns: int = 0
        self._touchdown_hover_since_ns: Optional[int] = None
        self._pad_approach_start_ns: Optional[int] = None
        self._last_err_xy: Tuple[float, float] = (0.0, 0.0)
        self._last_det_stamp_ns: Optional[int] = None
        self._stable_since_ns: Optional[int] = None
        self._lost_since_ns: Optional[int] = None
        self._wait_until_ns: Optional[int] = None
        self._last_vis_z: float = 99.0
        self._last_horiz_err: float = 99.0
        self._recovering_transit: bool = False
        self._pos_carrot: Optional[List[float]] = None

        self._mission_start_ns: Optional[int] = None
        self._pad_lock_times: Dict[int, float] = {}
        self._vision_fps: float = 0.0
        self._prev_vision_stamp_ns: Optional[int] = None
        self._marker_loss_count: int = 0
        self._was_marker_lost: bool = False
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
        self.create_subscription(String, "/landmark_map/pads", self._map_cb, 10)
        self.create_subscription(String, "/vision/detections", self._vision_cb, 10)

        self._offboard_pub = self.create_publisher(
            OffboardControlMode, _px4_topic("/fmu/in/offboard_control_mode", OffboardControlMode), px4_qos
        )
        self._setpoint_pub = self.create_publisher(
            TrajectorySetpoint, _px4_topic("/fmu/in/trajectory_setpoint", TrajectorySetpoint), px4_qos
        )
        self._cmd_pub = self.create_publisher(
            VehicleCommand, _px4_topic("/fmu/in/vehicle_command", VehicleCommand), px4_qos
        )

        self._dt = 0.05  # 20 Hz control loop
        self.create_timer(self._dt, self._control_loop)
        self.get_logger().info("mission_state_machine initialized.")

    def _build_config_snapshot(self) -> dict:
        snapshot: dict = {
            "environment": "real" if self._manual_handoff or self._single_pad_mode else "sitl",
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
            "kp_xy": self._kp_xy,
            "ki_xy": self._ki_xy,
            "kd_xy": self._kd_xy,
            "max_horiz_vel_mps": self._max_vel,
            "descent_speed_far_mps": self._vz_far,
            "descent_speed_near_mps": self._vz_near,
            "align_tolerance_far_m": self._tol_far,
            "align_tolerance_final_m": self._tol_final,
            "touchdown_altitude_m": self._touchdown_alt,
            "touchdown_timeout_sec": self._touchdown_timeout,
            "stable_hold_sec": self._stable_hold,
            "marker_loss_grace_sec": self._marker_loss_grace,
            "marker_loss_timeout_sec": self._marker_loss_timeout,
            "marker_loss_low_alt_timeout_sec": self._marker_loss_low_alt_timeout,
            "static_obstacles_count": len(self._static_obstacles),
            "obstacle_safety_margin_m": self._obs_xy_margin,
            "obstacle_vertical_margin_m": self._obs_z_margin,
            "search_altitude_m": self._search_alt,
            "transit_altitude_m": self._transit_alt,
            "cruise_speed_mps": self._cruise_speed,
            "climb_speed_mps": self._climb_speed,
            "landing_mode": self._landing_mode,
            "pad_transition_mode": self._transition_mode,
            "single_pad_mode": self._single_pad_mode,
            "manual_takeoff_handoff": self._manual_handoff,
            "target_pad_sequence": self._pad_queue,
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
        self, x: float, y: float, z_ned: float, yaw: float = 0.0, smooth: bool = False
    ) -> None:
        px, py, pz = float(x), float(y), float(z_ned)
        if smooth and self._local_pos is not None:
            lx = float(self._local_pos.x)
            ly = float(self._local_pos.y)
            lz = float(self._local_pos.z)
            if self._pos_carrot is None:
                self._pos_carrot = [lx, ly, lz]
            cx, cy, cz = self._pos_carrot

            # Step vertical carrot at <= climb_speed_mps
            dz = pz - cz
            max_dz = self._climb_speed * self._dt
            if abs(dz) <= max_dz:
                cz = pz
            else:
                cz += math.copysign(max_dz, dz)

            # Climb cleanly off ground before moving horizontally
            if -lz < 0.8 and pz < -1.0:
                cx, cy = lx, ly
            else:
                dx, dy = px - cx, py - cy
                dist_xy = math.hypot(dx, dy)
                max_dxy = self._cruise_speed * self._dt
                if dist_xy <= max_dxy:
                    cx, cy = px, py
                elif dist_xy > 1e-6:
                    scale = max_dxy / dist_xy
                    cx += dx * scale
                    cy += dy * scale

            # Leash carrot to actual drone position so it never runs ahead while arming/lagging
            leash_xy = max(0.8, 1.25 * self._cruise_speed)
            lag_x, lag_y = cx - lx, cy - ly
            lag_xy = math.hypot(lag_x, lag_y)
            if lag_xy > leash_xy:
                cx = lx + lag_x * (leash_xy / lag_xy)
                cy = ly + lag_y * (leash_xy / lag_xy)
            leash_z = max(0.6, 1.25 * self._climb_speed)
            if abs(cz - lz) > leash_z:
                cz = lz + math.copysign(leash_z, cz - lz)

            self._pos_carrot = [cx, cy, cz]
            px, py, pz = cx, cy, cz
        else:
            self._pos_carrot = None

        msg = TrajectorySetpoint()
        msg.timestamp = self._now_us()
        msg.position = [px, py, pz]
        msg.velocity = [math.nan, math.nan, math.nan]
        msg.yaw = float(yaw)
        self._setpoint_pub.publish(msg)

    def _clear_detour(self) -> None:
        self._detour_wps = []
        self._detour_goal = None

    def _publish_safe_pos_setpoint(
        self, tx: float, ty: float, target_alt_m: float, yaw: float = 0.0
    ) -> None:
        if not self._static_obstacles or self._local_pos is None:
            self._publish_pos_setpoint(tx, ty, -target_alt_m, yaw, smooth=True)
            return

        lx, ly, lz = float(self._local_pos.x), float(self._local_pos.y), float(self._local_pos.z)
        need_replan = not self._detour_wps or self._detour_goal is None
        if not need_replan and self._detour_goal is not None:
            gx, gy, ga = self._detour_goal
            if math.hypot(tx - gx, ty - gy) > 0.15 or abs(target_alt_m - ga) > 0.15:
                need_replan = True

        if need_replan:
            self._detour_wps, self._detour_alt = plan_safe_route(
                (lx, ly),
                (tx, ty),
                target_alt_m,
                self._static_obstacles,
                self._obs_xy_margin,
                self._obs_z_margin,
            )
            self._detour_goal = (tx, ty, target_alt_m)

        detour_tol = max(self._wp_tol, 0.45)
        while len(self._detour_wps) > 1:
            wx, wy = self._detour_wps[0]
            if math.hypot(lx - wx, ly - wy) < detour_tol:
                self._detour_wps.pop(0)
            else:
                break

        cur_wx, cur_wy = self._detour_wps[0]
        if self._detour_alt > target_alt_m + 0.05 and (-lz) < self._detour_alt - 0.35:
            self._publish_pos_setpoint(lx, ly, -self._detour_alt, yaw, smooth=True)
            return
        self._publish_pos_setpoint(cur_wx, cur_wy, -self._detour_alt, yaw, smooth=True)

    def _publish_vel_setpoint(self, vx: float, vy: float, vz: float, yaw: float = 0.0) -> None:
        self._last_cmd_vel = (float(vx), float(vy), float(vz))
        msg = TrajectorySetpoint()
        msg.timestamp = self._now_us()
        msg.position = [math.nan, math.nan, math.nan]
        msg.velocity = [float(vx), float(vy), float(vz)]
        msg.yaw = float(yaw)
        self._setpoint_pub.publish(msg)

    def _arm_and_offboard(self) -> None:
        self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)

    def _trigger_landing(self) -> None:
        if self._landing_mode == "auto_land":
            self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND, 0.0, 0.0)
        else:
            # Force disarm (param2=21196) at 15-20 cm visual height
            self._send_vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, 21196.0)

    def _control_loop(self) -> None:
        if self._local_pos is None or not (self._local_pos.xy_valid and self._local_pos.z_valid):
            return

        if self._mission_start_ns is None:
            self._mission_start_ns = self.get_clock().now().nanoseconds

        use_vel = self._state == MissionState.VISUAL_APPROACH
        self._publish_offboard_mode(velocity_mode=use_vel)
        if use_vel:
            self._pos_carrot = None
        else:
            self._last_cmd_vel = (0.0, 0.0, 0.0)

        self._step_state_machine()
        self._record_telemetry_tick()

    def _record_telemetry_tick(self) -> None:
        if not self._bench_logger.enabled or self._mission_start_ns is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        t_sec = (now_ns - self._mission_start_ns) / 1e9
        target_pad_id = self._current_pad() if self._pad_idx < len(self._pad_queue) else -1
        det = self._visible_pads.get(target_pad_id) if target_pad_id != -1 else None

        if det is not None:
            err_x, err_y = self._body_to_ned_xy(
                float(det["x_body"]), float(det["y_body"]), float(det["z_body"])
            )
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

    def _step_state_machine(self) -> None:

        if self._state == MissionState.INIT:
            if self._manual_handoff:
                # Stream current-position hold setpoints so pilot can switch to Offboard in-flight
                self._publish_pos_setpoint(self._local_pos.x, self._local_pos.y, self._local_pos.z)
                is_offboard = (
                    self._status is not None
                    and self._status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                    and self._status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                )
                if is_offboard:
                    if self._single_pad_mode:
                        self._state = MissionState.TRANSIT_TO_PAD
                        self.get_logger().info(
                            f"Pilot Offboard handoff -> TRANSIT_TO_PAD (Pad {self._current_pad()})"
                        )
                    else:
                        self._state = MissionState.GRID_SEARCH
                        self.get_logger().info("Pilot Offboard handoff -> GRID_SEARCH (Lawnmower)")
            else:
                self._publish_pos_setpoint(self._local_pos.x, self._local_pos.y, -self._search_alt)
                self._offboard_counter += 1
                if self._offboard_counter >= 30:  # 1.5s warm-up
                    self._arm_and_offboard()
                    self._state = MissionState.ARM_AND_TAKEOFF
                    self.get_logger().info("State -> ARM_AND_TAKEOFF")

        elif self._state == MissionState.ARM_AND_TAKEOFF:
            self._publish_pos_setpoint(0.0, 0.0, -self._search_alt, smooth=True)
            if abs(self._local_pos.z + self._search_alt) < 0.35:
                self._state = MissionState.GRID_SEARCH
                self.get_logger().info("State -> GRID_SEARCH (Lawnmower)")

        elif self._state == MissionState.GRID_SEARCH:
            all_locked = all(
                self._pad_map.get(pid, {}).get("locked", False) for pid in self._pad_queue
            )
            if all_locked or self._wp_idx >= len(self._waypoints):
                self._clear_detour()
                self._state = MissionState.TRANSIT_TO_PAD
                self.get_logger().info(f"State -> TRANSIT_TO_PAD (Pad {self._current_pad()})")
                return

            wx, wy = self._waypoints[self._wp_idx]
            self._publish_safe_pos_setpoint(wx, wy, self._search_alt)
            if math.hypot(self._local_pos.x - wx, self._local_pos.y - wy) < self._wp_tol:
                self._wp_idx += 1
                self._clear_detour()

        elif self._state == MissionState.TRANSIT_TO_PAD:
            pad_id = self._current_pad()
            if self._recovering_transit:
                if -float(self._local_pos.z) >= min(self._transit_alt - 0.5, 1.8):
                    self._recovering_transit = False
            if not self._recovering_transit and pad_id in self._visible_pads:
                det = self._visible_pads[pad_id]
                vis_err = math.hypot(float(det["x_body"]), float(det["y_body"]))
                speed_xy = math.hypot(float(self._local_pos.vx), float(self._local_pos.vy))
                if vis_err < 0.85 and speed_xy < 0.65:
                    self._clear_detour()
                    self._stable_since_ns = None
                    self._lost_since_ns = None
                    self._was_marker_lost = False
                    self._prev_err_xy = None
                    self._int_err_xy = (0.0, 0.0)
                    self._prev_d_xy = (0.0, 0.0)
                    self._last_det_stamp_ns = None
                    self._last_vis_z = 99.0
                    self._last_horiz_err = 99.0
                    self._state = MissionState.VISUAL_APPROACH
                    self.get_logger().info(f"State -> VISUAL_APPROACH (Pad {pad_id})")
                    return

                # Center smoothly over the visible pad using position setpoint before handoff
                yaw = float(self._local_pos.heading)
                dx_n, dy_e = self._body_to_ned_xy(
                    float(det["x_body"]), float(det["y_body"]), float(det["z_body"])
                )
                tx = float(self._local_pos.x) + dx_n
                ty = float(self._local_pos.y) + dy_e
                self._publish_safe_pos_setpoint(tx, ty, self._transit_alt, yaw)
                return

            pad_info = self._pad_map.get(pad_id)
            if pad_info is None:
                if self._single_pad_mode:
                    # Wait in hover for single pad to enter camera FOV
                    hold_z = self._local_pos.z if self._manual_handoff else -self._transit_alt
                    self._publish_pos_setpoint(self._local_pos.x, self._local_pos.y, hold_z)
                    return
                self.get_logger().warn(f"Pad {pad_id} not mapped; skipping.")
                self._advance_pad()
                return

            tx, ty = float(pad_info["ned_x"]), float(pad_info["ned_y"])
            self._publish_safe_pos_setpoint(tx, ty, self._transit_alt)

        elif self._state == MissionState.VISUAL_APPROACH:
            self._handle_visual_approach()

        elif self._state == MissionState.WAIT_REARM:
            self._publish_pos_setpoint(self._local_pos.x, self._local_pos.y, -self._transit_alt)
            if self._wait_until_ns is not None and self.get_clock().now().nanoseconds >= self._wait_until_ns:
                self._arm_and_offboard()
                self._state = MissionState.TRANSIT_TO_PAD
                self.get_logger().info(f"Re-armed -> TRANSIT_TO_PAD (Pad {self._current_pad()})")

        elif self._state == MissionState.MISSION_COMPLETE:
            self._publish_pos_setpoint(self._local_pos.x, self._local_pos.y, self._local_pos.z)

    def _current_pad(self) -> int:
        return self._pad_queue[self._pad_idx]

    def _advance_pad(self) -> None:
        self._pad_idx += 1
        self._prev_err_xy = None
        self._int_err_xy = (0.0, 0.0)
        self._prev_d_xy = (0.0, 0.0)
        self._last_det_stamp_ns = None
        self._stable_since_ns = None
        self._lost_since_ns = None
        self._touchdown_hover_since_ns = None
        self._pad_approach_start_ns = None
        self._last_err_xy = (0.0, 0.0)
        self._marker_loss_count = 0
        self._was_marker_lost = False
        self._recovering_transit = False
        self._clear_detour()
        if self._pad_idx >= len(self._pad_queue):
            self._state = MissionState.MISSION_COMPLETE
            self.get_logger().info("State -> MISSION_COMPLETE (All pads visited)")
        elif self._transition_mode == "disarm_rearm":
            self._wait_until_ns = self.get_clock().now().nanoseconds + int(self._rearm_wait * 1e9)
            self._state = MissionState.WAIT_REARM
            self.get_logger().info("State -> WAIT_REARM")
        else:
            self._state = MissionState.TRANSIT_TO_PAD
            self.get_logger().info(f"State -> TRANSIT_TO_PAD (Pad {self._current_pad()})")

    def _log_benchmark(
        self, pad_id: int, err_x: float, err_y: float, err_xy: float, z_final: float, reason: str
    ) -> None:
        now_ns = self.get_clock().now().nanoseconds
        dur_s = (
            (now_ns - self._pad_approach_start_ns) / 1e9
            if self._pad_approach_start_ns is not None
            else 0.0
        )
        if reason == "touchdown_timeout":
            final_trigger = "timeout"
            status = "FAIL"
        else:
            final_trigger = self._landing_mode
            status = "SUCCESS"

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
            import csv
            import os
            from datetime import datetime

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
                if self._last_vis_z <= 0.90 and self._last_horiz_err <= max(self._tol_final * 1.25, 0.05):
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
                    self._advance_pad()
                    return
                if not hasattr(self, "_pad_retry_counts"):
                    self._pad_retry_counts = {}
                retries = self._pad_retry_counts.get(pad_id, 0) + 1
                self._pad_retry_counts[pad_id] = retries
                if retries >= 3:
                    self.get_logger().warn(
                        f"Pad {pad_id} occluded/lost {retries} times -> SKIPPED, advancing to next pad"
                    )
                    self._advance_pad()
                    return
                self._recovering_transit = True
                self._clear_detour()
                self._state = MissionState.TRANSIT_TO_PAD
                self.get_logger().warn(
                    f"Lost Pad {pad_id} >{loss_timeout_s:.1f}s ({retries}/3) -> TRANSIT_TO_PAD"
                )
                return

            # Brief occlusion fallback: blind descent (if enabled) or wind-resistant coast to last pad center
            alt_m = max(0.0, -float(self._local_pos.z))
            if self._blind_descent_on_loss and self._last_pad_ned is not None and self._last_vis_z <= 1.8:
                err_n = self._last_pad_ned[0] - float(self._local_pos.x)
                err_e = self._last_pad_ned[1] - float(self._local_pos.y)
                horiz_err = math.hypot(err_n, err_e)
                if alt_m <= self._touchdown_alt:
                    self.get_logger().info(
                        f"Blind touchdown Pad {pad_id} (z_est={alt_m:.2f}m, err={horiz_err:.3f}m)"
                    )
                    self._log_benchmark(pad_id, err_n, err_e, horiz_err, alt_m, "blind_touchdown")
                    self._trigger_landing()
                    self._advance_pad()
                    return
                vx = max(-self._max_vel, min(self._max_vel, self._kp_xy * err_n))
                vy = max(-self._max_vel, min(self._max_vel, self._kp_xy * err_e))
                vx, vy = apply_obstacle_velocity_guard(
                    (float(self._local_pos.x), float(self._local_pos.y)),
                    alt_m,
                    vx,
                    vy,
                    self._static_obstacles,
                    self._obs_xy_margin,
                    self._obs_z_margin,
                    self._max_vel,
                )
                self._publish_vel_setpoint(vx, vy, self._vz_near, self._local_pos.heading)
                return
            if self._last_pad_ned is not None:
                err_n = self._last_pad_ned[0] - float(self._local_pos.x)
                err_e = self._last_pad_ned[1] - float(self._local_pos.y)
                coast_kp = 0.7 * self._kp_xy
                vx = max(-self._max_vel, min(self._max_vel, coast_kp * err_n + self._ki_xy * self._int_err_xy[0]))
                vy = max(-self._max_vel, min(self._max_vel, coast_kp * err_e + self._ki_xy * self._int_err_xy[1]))
                vx, vy = apply_obstacle_velocity_guard(
                    (float(self._local_pos.x), float(self._local_pos.y)),
                    alt_m,
                    vx,
                    vy,
                    self._static_obstacles,
                    self._obs_xy_margin,
                    self._obs_z_margin,
                    self._max_vel,
                )
                self._publish_vel_setpoint(vx, vy, 0.0, self._local_pos.heading)
                return
            self._publish_vel_setpoint(0.0, 0.0, 0.0, self._local_pos.heading)
            return

        self._lost_since_ns = None
        self._was_marker_lost = False

        xb = float(det["x_body"])
        yb = float(det["y_body"])
        z_vis = float(det["z_body"])

        yaw = float(self._local_pos.heading)
        err_n, err_e = self._body_to_ned_xy(xb, yb, z_vis)
        horiz_err = math.hypot(err_n, err_e)
        self._last_vis_z = z_vis
        self._last_horiz_err = horiz_err
        self._last_err_xy = (err_n, err_e)
        self._last_pad_ned = (float(self._local_pos.x) + err_n, float(self._local_pos.y) + err_e)

        # Update derivative only on fresh vision frames to avoid zero/spike artifacts
        if self._vision_stamp_ns != self._last_det_stamp_ns:
            if self._prev_err_xy is None or self._last_det_stamp_ns is None:
                d_n, d_e = 0.0, 0.0
            else:
                dt_vis = max(0.02, min(0.25, (self._vision_stamp_ns - self._last_det_stamp_ns) / 1e9))
                raw_dn = max(-1.5, min(1.5, (err_n - self._prev_err_xy[0]) / dt_vis))
                raw_de = max(-1.5, min(1.5, (err_e - self._prev_err_xy[1]) / dt_vis))
                d_n = 0.5 * raw_dn + 0.5 * self._prev_d_xy[0]
                d_e = 0.5 * raw_de + 0.5 * self._prev_d_xy[1]
            self._prev_err_xy = (err_n, err_e)
            self._prev_d_xy = (d_n, d_e)
            self._last_det_stamp_ns = self._vision_stamp_ns
        else:
            d_n = 0.8 * self._prev_d_xy[0]
            d_e = 0.8 * self._prev_d_xy[1]
            self._prev_d_xy = (d_n, d_e)

        # Integral term with anti-windup active during alignment (supports steady crosswind rejection)
        if z_vis <= 2.2 and horiz_err <= 0.75 and self._ki_xy > 0.0:
            max_i = min(0.25, 0.65 * self._max_vel) / self._ki_xy
            int_n = max(-max_i, min(max_i, self._int_err_xy[0] + err_n * self._dt))
            int_e = max(-max_i, min(max_i, self._int_err_xy[1] + err_e * self._dt))
            self._int_err_xy = (int_n, int_e)
        else:
            self._int_err_xy = (0.0, 0.0)

        vx = max(
            -self._max_vel,
            min(self._max_vel, self._kp_xy * err_n + self._ki_xy * self._int_err_xy[0] + self._kd_xy * d_n),
        )
        vy = max(
            -self._max_vel,
            min(self._max_vel, self._kp_xy * err_e + self._ki_xy * self._int_err_xy[1] + self._kd_xy * d_e),
        )
        vx, vy = apply_obstacle_velocity_guard(
            (float(self._local_pos.x), float(self._local_pos.y)),
            max(0.0, -float(self._local_pos.z)),
            vx,
            vy,
            self._static_obstacles,
            self._obs_xy_margin,
            self._obs_z_margin,
            self._max_vel,
        )

        # Smooth continuous descent scaling (eliminates stop-and-go braking during landing):
        # - Base descent rate ramps smoothly from vz_near (touchdown_alt) to vz_far (2.0 m)
        # - Alignment error tapers vz softly instead of hard-clamping to 0 on small jitter
        if z_vis <= self._touchdown_alt:
            vz = 0.0
            if self._touchdown_hover_since_ns is None:
                self._touchdown_hover_since_ns = now_ns
        else:
            self._touchdown_hover_since_ns = None
            z_span = max(0.3, 2.0 - self._touchdown_alt)
            alt_ratio = max(0.0, min(1.0, (z_vis - self._touchdown_alt) / z_span))
            vz_base = self._vz_near + alt_ratio * (self._vz_far - self._vz_near)

            align_tol = max(self._tol_final * 3.0, min(self._tol_far, 0.22 * z_vis))
            if horiz_err <= 0.6 * align_tol:
                align_scale = 1.0
            elif horiz_err >= 1.6 * align_tol:
                align_scale = 0.0
            else:
                align_scale = (1.6 * align_tol - horiz_err) / align_tol
            vz = vz_base * align_scale

        self._publish_vel_setpoint(vx, vy, vz, yaw)

        now_ns = self.get_clock().now().nanoseconds
        if z_vis <= self._touchdown_alt:
            if horiz_err <= self._tol_final:
                if self._stable_since_ns is None:
                    self._stable_since_ns = now_ns
                elif (now_ns - self._stable_since_ns) >= int(self._stable_hold * 1e9):
                    self.get_logger().info(
                        f"Touchdown Pad {pad_id} (z={z_vis:.2f}m, err={horiz_err:.3f}m)"
                    )
                    self._log_benchmark(pad_id, err_n, err_e, horiz_err, z_vis, "touchdown_gated")
                    self._trigger_landing()
                    self._advance_pad()
            else:
                self._stable_since_ns = None
                if (
                    self._touchdown_hover_since_ns is not None
                    and (now_ns - self._touchdown_hover_since_ns) >= int(self._touchdown_timeout * 1e9)
                ):
                    self.get_logger().warn(
                        f"Touchdown timeout Pad {pad_id} (z={z_vis:.2f}m, err={horiz_err:.3f}m) -> auto_land"
                    )
                    self._log_benchmark(pad_id, err_n, err_e, horiz_err, z_vis, "touchdown_timeout")
                    self._trigger_landing()
                    self._advance_pad()
        else:
            self._stable_since_ns = None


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
