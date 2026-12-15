"""Synthetic downward-camera ROS 2 publisher for offline multi-ArUco & dropout testing."""

from typing import List, Optional, Set, Tuple

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


def generate_aruco_patch(aruco_dict, marker_id: int, side_px: int) -> np.ndarray:
    """OpenCV 4.6 (drawMarker) + 4.7+/5.x (generateImageMarker) compatible marker generator."""
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(aruco_dict, int(marker_id), int(side_px))
    return cv2.aruco.drawMarker(aruco_dict, int(marker_id), int(side_px))


def render_multi_marker_frame(
    marker_ids: List[int],
    dict_name: str = "DICT_4X4_50",
    width: int = 640,
    height: int = 480,
    marker_px: int = 110,
    hidden_ids: Optional[Set[int]] = None,
) -> np.ndarray:
    """Render up to 4 ArUco markers onto a light gray synthetic downward-camera frame."""
    hidden = hidden_ids or set()
    dict_id = getattr(cv2.aruco, dict_name, cv2.aruco.DICT_4X4_50)
    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)

    frame = np.full((height, width, 3), 235, dtype=np.uint8)
    slots: List[Tuple[int, int]] = [
        (width // 4, height // 4),
        ((3 * width) // 4, height // 4),
        (width // 4, (3 * height) // 4),
        ((3 * width) // 4, (3 * height) // 4),
    ]
    half = marker_px // 2
    border = 14

    for idx, mid in enumerate(marker_ids[: len(slots)]):
        if int(mid) in hidden:
            continue
        cx, cy = slots[idx]
        x0 = max(border, min(width - marker_px - border, cx - half))
        y0 = max(border, min(height - marker_px - border, cy - half))

        # White quiet zone around each marker (mirrors physical printed pad)
        cv2.rectangle(
            frame,
            (x0 - border, y0 - border),
            (x0 + marker_px + border, y0 + marker_px + border),
            (255, 255, 255),
            -1,
        )
        patch = generate_aruco_patch(aruco_dict, int(mid), marker_px)
        frame[y0 : y0 + marker_px, x0 : x0 + marker_px] = cv2.cvtColor(
            patch, cv2.COLOR_GRAY2BGR
        )
    return frame


class SyntheticCameraNode(Node):
    """Publishes /camera/image_raw and /camera/camera_info with multi-marker & dropout cycles."""

    def __init__(self) -> None:
        super().__init__("synthetic_camera_node")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("aruco_dictionary", "DICT_6X6_50")
        self.declare_parameter("marker_ids", [1, 2, 3, 4])
        self.declare_parameter("fps", 15.0)
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("marker_px", 110)
        self.declare_parameter("fx", 320.0)
        self.declare_parameter("fy", 320.0)
        self.declare_parameter("dropout_marker_id", 1)
        self.declare_parameter("dropout_period_sec", 6.0)
        self.declare_parameter("dropout_duration_sec", 1.2)

        self._dict_name = str(self.get_parameter("aruco_dictionary").value)
        self._marker_ids = [int(m) for m in self.get_parameter("marker_ids").value]
        self._width = int(self.get_parameter("width").value)
        self._height = int(self.get_parameter("height").value)
        self._marker_px = int(self.get_parameter("marker_px").value)
        self._fx = float(self.get_parameter("fx").value)
        self._fy = float(self.get_parameter("fy").value)
        self._dropout_id = int(self.get_parameter("dropout_marker_id").value)
        self._dropout_period = float(self.get_parameter("dropout_period_sec").value)
        self._dropout_duration = float(self.get_parameter("dropout_duration_sec").value)

        self._bridge = CvBridge()
        self._start_ns = self.get_clock().now().nanoseconds

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._img_pub = self.create_publisher(
            Image, str(self.get_parameter("image_topic").value), sensor_qos
        )
        self._info_pub = self.create_publisher(
            CameraInfo, str(self.get_parameter("camera_info_topic").value), sensor_qos
        )

        fps = max(1.0, float(self.get_parameter("fps").value))
        self.create_timer(1.0 / fps, self._publish_frame)
        self.get_logger().info(
            f"synthetic_camera_node publishing markers {self._marker_ids} at {fps:.1f} FPS"
        )

    def _build_camera_info(self, stamp) -> CameraInfo:
        cx = self._width / 2.0
        cy = self._height / 2.0
        msg = CameraInfo()
        msg.header.stamp = stamp
        msg.header.frame_id = "camera_optical_frame"
        msg.width = self._width
        msg.height = self._height
        msg.distortion_model = "plumb_bob"
        msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        msg.k = [self._fx, 0.0, cx, 0.0, self._fy, cy, 0.0, 0.0, 1.0]
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [self._fx, 0.0, cx, 0.0, 0.0, self._fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return msg

    def _publish_frame(self) -> None:
        now_msg = self.get_clock().now().to_msg()
        elapsed_s = (self.get_clock().now().nanoseconds - self._start_ns) * 1e-9

        hidden: Set[int] = set()
        if (
            self._dropout_id > 0
            and self._dropout_period > 0.0
            and self._dropout_duration > 0.0
        ):
            phase = elapsed_s % self._dropout_period
            if (self._dropout_period - self._dropout_duration) <= phase:
                hidden.add(self._dropout_id)

        frame = render_multi_marker_frame(
            marker_ids=self._marker_ids,
            dict_name=self._dict_name,
            width=self._width,
            height=self._height,
            marker_px=self._marker_px,
            hidden_ids=hidden,
        )
        img_msg = self._bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        img_msg.header.stamp = now_msg
        img_msg.header.frame_id = "camera_optical_frame"

        self._info_pub.publish(self._build_camera_info(now_msg))
        self._img_pub.publish(img_msg)


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = SyntheticCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
