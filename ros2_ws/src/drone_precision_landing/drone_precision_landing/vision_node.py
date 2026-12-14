"""Vision node: detects multi-scale RArUco pads and estimates 6-DoF + altitude Z."""

import json
import os
from typing import Optional

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from drone_precision_landing.aruco_detector import BaseMarkerDetector, OpenCVRArUcoDetector


class VisionNode(Node):
    """ROS 2 node that processes downward camera frames into pad-center body-frame poses."""

    def __init__(self) -> None:
        super().__init__("vision_node")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("aruco_dictionary", "DICT_4X4_50")
        self.declare_parameter("detector_backend", "opencv_raruco")
        self.declare_parameter("enable_clahe", True)
        self.declare_parameter("enable_pyramid", True)
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("show_debug_window", False)

        self.declare_parameter("large_marker_ids", [1, 2, 3, 4])
        self.declare_parameter("small_marker_ids", [11, 12, 13, 14])
        self.declare_parameter("large_marker_size_m", 0.546875)
        self.declare_parameter("small_marker_size_m", 0.15625)
        self.declare_parameter("large_marker_offset_x_m", -0.1582)
        self.declare_parameter("large_marker_offset_y_m", 0.0)
        self.declare_parameter("small_marker_offset_x_m", 0.3105)
        self.declare_parameter("small_marker_offset_y_m", 0.0)

        self.declare_parameter("fallback_fx", 320.0)
        self.declare_parameter("fallback_fy", 320.0)
        self.declare_parameter("fallback_cx", 320.0)
        self.declare_parameter("fallback_cy", 240.0)
        self.declare_parameter("camera_offset_x_m", 0.0)
        self.declare_parameter("camera_offset_y_m", 0.0)
        self.declare_parameter("camera_offset_z_m", 0.0)
        self.declare_parameter("ema_altitude_threshold_m", 0.6)
        self.declare_parameter("ema_alpha_low_alt", 0.45)
        self.declare_parameter("use_kalman_z", False)

        self._cam_offset_x = float(self.get_parameter("camera_offset_x_m").value)
        self._cam_offset_y = float(self.get_parameter("camera_offset_y_m").value)
        self._cam_offset_z = float(self.get_parameter("camera_offset_z_m").value)
        self._ema_alt_thresh = float(self.get_parameter("ema_altitude_threshold_m").value)
        self._ema_alpha = float(self.get_parameter("ema_alpha_low_alt").value)
        self._use_kalman_z = bool(self.get_parameter("use_kalman_z").value)
        self._z_kalman: dict[int, dict] = {}

        self._bridge = CvBridge()
        self._camera_matrix = np.array(
            [
                [self.get_parameter("fallback_fx").value, 0.0, self.get_parameter("fallback_cx").value],
                [0.0, self.get_parameter("fallback_fy").value, self.get_parameter("fallback_cy").value],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        self._dist_coeffs = np.zeros((5, 1), dtype=np.float64)
        self._has_camera_info = False

        self._detector: BaseMarkerDetector = OpenCVRArUcoDetector(
            dict_name=str(self.get_parameter("aruco_dictionary").value),
            large_ids=list(self.get_parameter("large_marker_ids").value),
            small_ids=list(self.get_parameter("small_marker_ids").value),
            large_size_m=float(self.get_parameter("large_marker_size_m").value),
            small_size_m=float(self.get_parameter("small_marker_size_m").value),
            large_offset_xy=(
                float(self.get_parameter("large_marker_offset_x_m").value),
                float(self.get_parameter("large_marker_offset_y_m").value),
            ),
            small_offset_xy=(
                float(self.get_parameter("small_marker_offset_x_m").value),
                float(self.get_parameter("small_marker_offset_y_m").value),
            ),
            enable_clahe=bool(self.get_parameter("enable_clahe").value),
            enable_pyramid=bool(self.get_parameter("enable_pyramid").value),
        )

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            CameraInfo,
            str(self.get_parameter("camera_info_topic").value),
            self._camera_info_cb,
            sensor_qos,
        )
        self.create_subscription(
            Image,
            str(self.get_parameter("image_topic").value),
            self._image_cb,
            sensor_qos,
        )

        self._det_pub = self.create_publisher(String, "/vision/detections", 10)
        self._publish_debug = bool(self.get_parameter("publish_debug_image").value)
        self._show_window = bool(self.get_parameter("show_debug_window").value) and bool(
            os.environ.get("DISPLAY")
        )
        self._debug_pub = (
            self.create_publisher(Image, "/vision/debug_image", 1)
            if (self._publish_debug or self._show_window)
            else None
        )
        self._filtered_pose: dict = {}
        self._last_scale: dict = {}
        self.get_logger().info("vision_node initialized.")

    def _camera_info_cb(self, msg: CameraInfo) -> None:
        if not self._has_camera_info and len(msg.k) == 9:
            self._camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            if len(msg.d) >= 4:
                self._dist_coeffs = np.array(msg.d, dtype=np.float64).reshape(-1, 1)
            self._has_camera_info = True
            self.get_logger().info("Received CameraInfo intrinsics.")

    def _image_cb(self, msg: Image) -> None:
        bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        detections = self._detector.detect(bgr, self._camera_matrix, self._dist_coeffs)

        payload = []
        for det in detections:
            x_cam, y_cam, z_cam = det.tvec_cam
            # Downward-facing camera optical frame -> Drone Body FRD:
            # +X_cam (image right) -> +Y_body (Right)
            # +Y_cam (image down)  -> -X_body (Backward) => Forward = -Y_cam
            # +Z_cam (downward)    -> +Z_body (Down)
            xb = -y_cam + self._cam_offset_x
            yb = x_cam + self._cam_offset_y
            zb = z_cam + self._cam_offset_z

            # Low-altitude EMA + slew-rate limiter + smooth large/small marker handoff
            if det.pad_id in self._filtered_pose and zb < self._ema_alt_thresh:
                px, py, pz = self._filtered_pose[det.pad_id]
                scale_changed = self._last_scale.get(det.pad_id) != det.scale_type
                alpha = min(self._ema_alpha, 0.35) if scale_changed else self._ema_alpha
                max_dxy = 0.04 if scale_changed else 0.08
                max_dz = 0.05 if scale_changed else 0.08

                dx = max(-max_dxy, min(max_dxy, xb - px))
                dy = max(-max_dxy, min(max_dxy, yb - py))
                dz = max(-max_dz, min(max_dz, zb - pz))

                xb = px + alpha * dx
                yb = py + alpha * dy
                if not self._use_kalman_z:
                    zb = pz + alpha * dz

            if self._use_kalman_z:
                now_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if now_s <= 0.0:
                    now_s = self.get_clock().now().nanoseconds * 1e-9
                zb = self._update_kalman_z(det.pad_id, zb, now_s)

            self._filtered_pose[det.pad_id] = (xb, yb, zb)
            self._last_scale[det.pad_id] = det.scale_type

            payload.append(
                {
                    "pad_id": det.pad_id,
                    "marker_id": det.marker_id,
                    "scale": det.scale_type,
                    "x_body": xb,
                    "y_body": yb,
                    "z_body": zb,
                    "yaw_cam": det.yaw_cam,
                }
            )
            if self._debug_pub is not None:
                pts = det.corners.astype(int).reshape((-1, 1, 2))
                cv2.polylines(bgr, [pts], True, (0, 255, 0), 2)
                label = f"P{det.pad_id}({det.scale_type}) z={z_cam:.2f}m"
                cv2.putText(
                    bgr, label, tuple(pts[0][0]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2
                )

        out = String()
        out.data = json.dumps(
            {
                "stamp_ns": msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
                "detections": payload,
            }
        )
        self._det_pub.publish(out)

        if self._debug_pub is not None:
            dbg_msg = self._bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
            dbg_msg.header = msg.header
            self._debug_pub.publish(dbg_msg)
        if self._show_window:
            cv2.imshow("Drone Downward Camera (ArUco)", bgr)
            cv2.waitKey(1)

    def _update_kalman_z(self, pad_id: int, z_meas: float, now_s: float) -> float:
        """2-state (z, vz) Kalman filter for solvePnP altitude without EMA phase lag."""
        st = self._z_kalman.get(pad_id)
        if st is None or (now_s - st["t"]) > 1.0:
            self._z_kalman[pad_id] = {
                "z": z_meas,
                "vz": 0.0,
                "p00": 0.05,
                "p01": 0.0,
                "p10": 0.0,
                "p11": 0.25,
                "t": now_s,
            }
            return z_meas

        dt = max(0.005, min(0.25, now_s - st["t"]))
        st["t"] = now_s

        # Predict: x = F * x, P = F * P * F^T + Q
        z_pred = st["z"] + st["vz"] * dt
        vz_pred = st["vz"]

        p00, p01, p10, p11 = st["p00"], st["p01"], st["p10"], st["p11"]
        q_z = 0.002 * dt
        q_vz = 0.25 * dt
        p00_p = p00 + dt * (p10 + p01) + dt * dt * p11 + q_z
        p01_p = p01 + dt * p11
        p10_p = p10 + dt * p11
        p11_p = p11 + q_vz

        # Update: H = [1, 0], R scales slightly with altitude
        r_meas = 0.0025 if z_meas < 1.0 else 0.008
        s_inv = 1.0 / (p00_p + r_meas)
        k0 = p00_p * s_inv
        k1 = p10_p * s_inv
        innov = z_meas - z_pred

        st["z"] = max(0.05, z_pred + k0 * innov)
        st["vz"] = vz_pred + k1 * innov
        st["p00"] = (1.0 - k0) * p00_p
        st["p01"] = (1.0 - k0) * p01_p
        st["p10"] = p10_p - k1 * p00_p
        st["p11"] = p11_p - k1 * p01_p
        return st["z"]


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
