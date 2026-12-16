"""Landmark map node: fuses vision detections with PX4 Local NED + GPS reference."""

from collections import deque
import json
import math
from typing import Deque, Dict, Optional, Tuple

from px4_msgs.msg import VehicleAttitude, VehicleGlobalPosition, VehicleLocalPosition
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String


def _px4_topic(base: str, msg_type) -> str:
    """Append PX4 uXRCE-DDS message version suffix (e.g. _v1) when MESSAGE_VERSION > 0."""
    ver = int(getattr(msg_type, "MESSAGE_VERSION", 0) or 0)
    return f"{base}_v{ver}" if ver > 0 else base


class LandmarkMapNode(Node):
    """Stores smoothed Local NED (X_i, Y_i) coordinates and GPS reference for all target pads."""

    def __init__(self) -> None:
        super().__init__("landmark_map_node")

        self.declare_parameter("moving_average_window", 10)
        self.declare_parameter("min_observations_to_lock", 3)
        self.declare_parameter("target_pad_ids", [1, 2, 3, 4, 5, 6, 7, 8])

        self._window = int(self.get_parameter("moving_average_window").value)
        self._min_obs = int(self.get_parameter("min_observations_to_lock").value)
        self._target_ids = [int(x) for x in self.get_parameter("target_pad_ids").value]

        self._local_pos: Optional[VehicleLocalPosition] = None
        self._global_pos: Optional[VehicleGlobalPosition] = None
        self._attitude: Optional[VehicleAttitude] = None
        self._samples: Dict[int, Deque[Tuple[float, float]]] = {
            pid: deque(maxlen=self._window) for pid in self._target_ids
        }
        self._gps_ref: Dict[int, Tuple[float, float]] = {}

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
            ("/fmu/out/vehicle_global_position", _px4_topic("/fmu/out/vehicle_global_position", VehicleGlobalPosition))
        ):
            self.create_subscription(VehicleGlobalPosition, topic, self._global_pos_cb, px4_qos)
        for topic in dict.fromkeys(
            ("/fmu/out/vehicle_attitude", _px4_topic("/fmu/out/vehicle_attitude", VehicleAttitude))
        ):
            self.create_subscription(VehicleAttitude, topic, self._attitude_cb, px4_qos)
        self.create_subscription(String, "/vision/detections", self._detections_cb, 10)

        self._map_pub = self.create_publisher(String, "/landmark_map/pads", 10)
        self.create_timer(0.1, self._publish_map)
        self.get_logger().info("landmark_map_node initialized.")

    def _local_pos_cb(self, msg: VehicleLocalPosition) -> None:
        self._local_pos = msg

    def _global_pos_cb(self, msg: VehicleGlobalPosition) -> None:
        self._global_pos = msg

    def _attitude_cb(self, msg: VehicleAttitude) -> None:
        self._attitude = msg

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

    def _detections_cb(self, msg: String) -> None:
        if self._local_pos is None or not self._local_pos.xy_valid:
            return

        data = json.loads(msg.data)

        for det in data.get("detections", []):
            pad_id = int(det["pad_id"])
            if pad_id not in self._samples:
                continue

            xb = float(det["x_body"])
            yb = float(det["y_body"])
            zb = float(det["z_body"])
            # Body FRD -> Local NED offset (3D attitude-compensated)
            dx_n, dy_e = self._body_to_ned_xy(xb, yb, zb)
            pad_x = float(self._local_pos.x) + dx_n
            pad_y = float(self._local_pos.y) + dy_e

            was_locked = len(self._samples[pad_id]) >= self._min_obs
            self._samples[pad_id].append((pad_x, pad_y))

            if (
                self._global_pos is not None
                and math.isfinite(self._global_pos.lat)
                and math.isfinite(self._global_pos.lon)
            ):
                self._gps_ref[pad_id] = (
                    float(self._global_pos.lat),
                    float(self._global_pos.lon),
                )

            if not was_locked and len(self._samples[pad_id]) >= self._min_obs:
                avg_x, avg_y = self._mean_xy(pad_id)
                self.get_logger().info(
                    f"Locked Pad {pad_id} at Local NED ({avg_x:.2f}, {avg_y:.2f})"
                )

    def _mean_xy(self, pad_id: int) -> Tuple[float, float]:
        pts = self._samples[pad_id]
        return (
            sum(p[0] for p in pts) / len(pts),
            sum(p[1] for p in pts) / len(pts),
        )

    def _publish_map(self) -> None:
        pads_out = {}
        for pid, pts in self._samples.items():
            if not pts:
                continue
            avg_x, avg_y = self._mean_xy(pid)
            lat, lon = self._gps_ref.get(pid, (0.0, 0.0))
            pads_out[str(pid)] = {
                "ned_x": avg_x,
                "ned_y": avg_y,
                "lat": lat,
                "lon": lon,
                "observations": len(pts),
                "locked": len(pts) >= self._min_obs,
            }

        msg = String()
        msg.data = json.dumps({"pads": pads_out})
        self._map_pub.publish(msg)


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = LandmarkMapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
