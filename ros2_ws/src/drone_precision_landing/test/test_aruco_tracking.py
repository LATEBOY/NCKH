"""Offline unit and ROS 2 Jazzy integration tests for multi-ID ArUco tracking."""

import json
import time

from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Int32, String

from drone_precision_landing.aruco_detector import (
    OpenCVRArUcoDetector,
    TargetPadTracker,
)
from drone_precision_landing.synthetic_camera_node import (
    SyntheticCameraNode,
    render_multi_marker_frame,
)
from drone_precision_landing.vision_node import VisionNode


def _camera_intrinsics(fx: float = 320.0, fy: float = 320.0, cx: float = 320.0, cy: float = 240.0):
    k = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    d = np.zeros((5, 1), dtype=np.float64)
    return k, d


def test_multi_marker_detection_and_pose_estimation():
    detector = OpenCVRArUcoDetector(
        dict_name="DICT_4X4_50",
        large_ids=[1, 2, 3, 4],
        small_ids=[11, 12, 13, 14],
        large_size_m=0.50,
        small_size_m=0.15,
        large_offset_xy=(0.0, 0.0),
        small_offset_xy=(0.0, 0.0),
    )
    frame = render_multi_marker_frame([1, 2, 3, 4], marker_px=110)
    k, d = _camera_intrinsics()
    dets = detector.detect(frame, k, d)

    detected_pads = sorted(det.pad_id for det in dets)
    assert detected_pads == [1, 2, 3, 4]
    # Expected pinhole depth z ~= fx * size_m / marker_px = 320 * 0.50 / 110 ~= 1.45 m
    for det in dets:
        assert 1.25 < det.tvec_cam[2] < 1.65


def test_per_id_marker_size_override_scales_depth():
    frame = render_multi_marker_frame([1, 2], marker_px=110)
    k, d = _camera_intrinsics()
    detector = OpenCVRArUcoDetector(
        dict_name="DICT_4X4_50",
        large_ids=[1, 2],
        small_ids=[],
        large_size_m=0.20,
        small_size_m=0.10,
        large_offset_xy=(0.0, 0.0),
        small_offset_xy=(0.0, 0.0),
        marker_size_overrides={2: 0.40},
    )
    dets = {det.pad_id: det for det in detector.detect(frame, k, d)}
    assert set(dets.keys()) == {1, 2}
    ratio = dets[2].tvec_cam[2] / dets[1].tvec_cam[2]
    assert 1.85 < ratio < 2.15


def test_concentric_nested_pad_smooth_scale_transition():
    from pathlib import Path
    import cv2

    pad_path = (
        Path(__file__).resolve().parents[4]
        / "gazebo"
        / "models"
        / "raruco_pad_1"
        / "materials"
        / "textures"
        / "raruco_pad_1.png"
    )
    pad_img = cv2.imread(str(pad_path))
    assert pad_img is not None, f"Missing generated pad texture: {pad_path}"

    detector = OpenCVRArUcoDetector(
        dict_name="DICT_6X6_50",
        large_ids=[1, 2, 3, 4],
        small_ids=[11, 12, 13, 14],
        large_size_m=0.75,
        small_size_m=0.125,
        large_offset_xy=(0.0, 0.0),
        small_offset_xy=(0.0, 0.0),
    )
    k, d = _camera_intrinsics()

    def _render_at_z(z_m: float) -> np.ndarray:
        pad_px = int(round(320.0 / z_m))
        frame = np.full((480, 640, 3), 180, dtype=np.uint8)
        scaled = cv2.resize(
            pad_img,
            (pad_px, pad_px),
            interpolation=cv2.INTER_AREA if pad_px < pad_img.shape[0] else cv2.INTER_LINEAR,
        )
        x0, y0 = 320 - pad_px // 2, 240 - pad_px // 2
        sx0, sy0 = max(0, -x0), max(0, -y0)
        dx0, dy0 = max(0, x0), max(0, y0)
        wc, hc = min(pad_px - sx0, 640 - dx0), min(pad_px - sy0, 480 - dy0)
        frame[dy0 : dy0 + hc, dx0 : dx0 + wc] = scaled[sy0 : sy0 + hc, sx0 : sx0 + wc]
        return frame

    # High altitude -> large, mid overlap -> smooth blend, close range -> small
    for z_m, expected_scale in [(3.0, "large"), (1.15, "blend"), (0.4, "small")]:
        dets = detector.detect(_render_at_z(z_m), k, d)
        assert len(dets) == 1
        det = dets[0]
        assert det.pad_id == 1
        assert det.scale_type == expected_scale
        assert abs(det.tvec_cam[0]) < 0.03
        assert abs(det.tvec_cam[1]) < 0.03
        assert abs(det.tvec_cam[2] - z_m) < 0.15


def _load_concentric_pad_and_detector():
    from pathlib import Path
    import cv2

    pad_path = (
        Path(__file__).resolve().parents[4]
        / "gazebo"
        / "models"
        / "raruco_pad_1"
        / "materials"
        / "textures"
        / "raruco_pad_1.png"
    )
    pad_img = cv2.imread(str(pad_path))
    assert pad_img is not None, f"Missing generated pad texture: {pad_path}"
    detector = OpenCVRArUcoDetector(
        dict_name="DICT_6X6_50",
        large_ids=[1, 2, 3, 4],
        small_ids=[11, 12, 13, 14],
        large_size_m=0.75,
        small_size_m=0.125,
        large_offset_xy=(0.0, 0.0),
        small_offset_xy=(0.0, 0.0),
    )
    return pad_img, detector


def _render_projected_pad(
    pad_img: np.ndarray,
    k: np.ndarray,
    d: np.ndarray,
    z_m: float,
    pitch_deg: float = 0.0,
    roll_deg: float = 0.0,
    tx_m: float = 0.0,
    ty_m: float = 0.0,
) -> np.ndarray:
    import math
    import cv2

    h_pad, w_pad = pad_img.shape[:2]
    src = np.array(
        [[0, 0], [w_pad - 1, 0], [w_pad - 1, h_pad - 1], [0, h_pad - 1]],
        dtype=np.float32,
    )
    obj = np.array(
        [[-0.5, -0.5, 0.0], [0.5, -0.5, 0.0], [0.5, 0.5, 0.0], [-0.5, 0.5, 0.0]],
        dtype=np.float64,
    )
    rx, ry = math.radians(pitch_deg), math.radians(roll_deg)
    rot_x = np.array(
        [[1.0, 0.0, 0.0], [0.0, math.cos(rx), -math.sin(rx)], [0.0, math.sin(rx), math.cos(rx)]]
    )
    rot_y = np.array(
        [[math.cos(ry), 0.0, math.sin(ry)], [0.0, 1.0, 0.0], [-math.sin(ry), 0.0, math.cos(ry)]]
    )
    rvec, _ = cv2.Rodrigues(rot_y @ rot_x)
    tvec = np.array([[tx_m], [ty_m], [z_m]], dtype=np.float64)
    pts, _ = cv2.projectPoints(obj, rvec, tvec, k, d)
    homography = cv2.getPerspectiveTransform(src, pts.reshape(4, 2).astype(np.float32))
    bg = np.full((480, 640, 3), 140, dtype=np.uint8)
    interp = cv2.INTER_AREA if z_m > 1.5 else cv2.INTER_LINEAR
    return cv2.warpPerspective(
        pad_img, homography, (640, 480), dst=bg, borderMode=cv2.BORDER_TRANSPARENT, flags=interp
    )


def test_detection_under_camera_noise_and_blur():
    import math
    import cv2

    pad_img, detector = _load_concentric_pad_and_detector()
    k, d = _camera_intrinsics()
    rng = np.random.default_rng(42)

    for z_m in (2.5, 1.15, 0.45):
        base = _render_projected_pad(pad_img, k, d, z_m=z_m)
        noisy = np.clip(base.astype(np.float32) + rng.normal(0.0, 25.0, base.shape), 0, 255).astype(
            np.uint8
        )
        mblur = cv2.filter2D(base, -1, np.eye(9, dtype=np.float32) / 9.0)
        gblur = cv2.GaussianBlur(base, (5, 5), 0)

        for label, frame in (("noisy", noisy), ("motion_blur", mblur), ("gaussian_blur", gblur)):
            dets = detector.detect(frame, k, d)
            assert len(dets) == 1, f"Dropped frame under {label} at z={z_m}"
            err_xy = math.hypot(dets[0].tvec_cam[0], dets[0].tvec_cam[1])
            assert err_xy < 0.05, f"XY error {err_xy:.3f}m >= 5cm under {label} at z={z_m}"


def test_detection_under_wind_tilt_and_cast_shadow():
    import math

    pad_img, detector = _load_concentric_pad_and_detector()
    k, d = _camera_intrinsics()
    yy, xx = np.mgrid[0:480, 0:640]
    shadow_mask = (xx + yy) > 560

    for z_m, pitch, roll, tx, ty in (
        (2.0, 20.0, -15.0, 0.20, -0.15),
        (1.2, 25.0, 15.0, -0.15, 0.10),
        (0.50, 18.0, -12.0, 0.08, -0.06),
    ):
        tilted = _render_projected_pad(
            pad_img, k, d, z_m=z_m, pitch_deg=pitch, roll_deg=roll, tx_m=tx, ty_m=ty
        )
        shaded = tilted.astype(np.float32)
        shaded[shadow_mask] *= 0.35
        shaded_u8 = np.clip(shaded, 0, 255).astype(np.uint8)

        for label, frame in (("tilted", tilted), ("tilted_shadow", shaded_u8)):
            dets = detector.detect(frame, k, d)
            assert len(dets) == 1, f"Dropped frame under {label} at z={z_m}"
            err_xy = math.hypot(dets[0].tvec_cam[0] - tx, dets[0].tvec_cam[1] - ty)
            assert err_xy < 0.05, f"XY error {err_xy:.3f}m >= 5cm under {label} at z={z_m}"


def test_low_altitude_transition_with_clipped_large_marker():
    import math

    pad_img, detector = _load_concentric_pad_and_detector()
    k, d = _camera_intrinsics()

    # Descend from 2.0 m to 0.25 m slightly off-center so large marker clips at low altitude
    for z_m in (2.0, 1.4, 1.0, 0.75, 0.50, 0.35, 0.25):
        tx, ty = 0.12 * z_m, -0.08 * z_m
        frame = _render_projected_pad(pad_img, k, d, z_m=z_m, pitch_deg=12.0, roll_deg=-8.0, tx_m=tx, ty_m=ty)
        dets = detector.detect(frame, k, d)
        assert len(dets) == 1, f"Dropped frame during descent at z={z_m}"
        assert dets[0].pad_id == 1
        err_xy = math.hypot(dets[0].tvec_cam[0] - tx, dets[0].tvec_cam[1] - ty)
        assert err_xy < 0.05, f"XY error {err_xy:.3f}m >= 5cm at z={z_m}"
        if z_m <= 0.50:
            assert dets[0].scale_type == "small"


def test_all_8_nested_pads_detection_and_mapping():
    from pathlib import Path
    import cv2

    models_dir = Path(__file__).resolve().parents[4] / "gazebo" / "models"
    detector = OpenCVRArUcoDetector(
        dict_name="DICT_6X6_50",
        large_ids=[1, 2, 3, 4, 5, 6, 7, 8],
        small_ids=[11, 12, 13, 14, 15, 16, 17, 18],
        large_size_m=0.75,
        small_size_m=0.125,
        large_offset_xy=(0.0, 0.0),
        small_offset_xy=(0.0, 0.0),
    )
    k, d = _camera_intrinsics()

    for pad_id in range(1, 9):
        tex = models_dir / f"raruco_pad_{pad_id}" / "materials" / "textures" / f"raruco_pad_{pad_id}.png"
        pad_img = cv2.imread(str(tex))
        assert pad_img is not None, f"Missing texture {tex}"
        for z_m, expected_scale in ((2.5, "large"), (0.45, "small")):
            frame = _render_projected_pad(pad_img, k, d, z_m=z_m)
            dets = detector.detect(frame, k, d)
            assert len(dets) == 1, f"Failed to detect pad {pad_id} at z={z_m}"
            assert dets[0].pad_id == pad_id
            assert dets[0].scale_type == expected_scale


def test_target_pad_tracker_handles_temp_loss_recovery_and_switch():
    tracker = TargetPadTracker(target_pad_id=2, temp_lost_timeout_sec=1.5)
    pad1 = {"pad_id": 1, "marker_id": 1, "x_body": 0.1, "y_body": -0.2, "z_body": 1.5, "yaw_cam": 0.0}
    pad2 = {"pad_id": 2, "marker_id": 2, "x_body": 0.3, "y_body": 0.4, "z_body": 1.2, "yaw_cam": 0.1}

    # Before seeing target 2
    st0 = tracker.update([pad1], now_sec=10.0)
    assert st0.state == "IDLE"
    assert st0.visible_pad_ids == [1]

    # Target 2 visible -> TRACKING
    st1 = tracker.update([pad1, pad2], now_sec=10.2)
    assert st1.state == "TRACKING"
    assert st1.last_known_pose["x_body"] == 0.3

    # Target 2 briefly occluded (0.6s <= 1.5s) -> TEMP_LOST with cached last pose
    st2 = tracker.update([pad1], now_sec=10.8)
    assert st2.state == "TEMP_LOST"
    assert abs(st2.time_since_seen - 0.6) < 1e-6
    assert st2.last_known_pose["z_body"] == 1.2

    # Target 2 reappears -> TRACKING again
    st3 = tracker.update([pad2], now_sec=11.0)
    assert st3.state == "TRACKING"
    assert st3.time_since_seen == 0.0

    # Target 2 lost beyond timeout (2.0s > 1.5s) -> LOST
    st4 = tracker.update([], now_sec=13.0)
    assert st4.state == "LOST"
    assert abs(st4.time_since_seen - 2.0) < 1e-6

    # Switch target to pad 1 -> resets cleanly and tracks pad 1
    tracker.set_target_pad_id(1)
    st5 = tracker.update([pad1], now_sec=13.2)
    assert st5.target_pad_id == 1
    assert st5.state == "TRACKING"


def test_ros2_vision_and_synthetic_camera_end_to_end():
    rclpy.init()
    try:
        cam_node = SyntheticCameraNode()
        cam_node._dropout_period = 0.0  # Disable periodic dropout for deterministic first phase
        vision_node = VisionNode()
        vision_node._show_window = False
        vision_node._publish_debug = False

        probe = Node("test_vision_probe")
        received_dets = []
        received_status = []
        received_poses = []

        probe.create_subscription(
            String, "/vision/detections", lambda m: received_dets.append(json.loads(m.data)), 10
        )
        probe.create_subscription(
            String, "/vision/target_status", lambda m: received_status.append(json.loads(m.data)), 10
        )
        probe.create_subscription(
            PoseStamped, "/vision/target_pose", lambda m: received_poses.append(m), 10
        )
        target_pub = probe.create_publisher(Int32, "/vision/target_pad_id", 10)

        executor = SingleThreadedExecutor()
        executor.add_node(cam_node)
        executor.add_node(vision_node)
        executor.add_node(probe)

        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and len(received_poses) < 2:
            executor.spin_once(timeout_sec=0.05)

        assert received_dets, "No /vision/detections published"
        assert sorted(d["pad_id"] for d in received_dets[-1]["detections"]) == [1, 2, 3, 4]
        assert received_status[-1]["target_pad_id"] == 1
        assert received_status[-1]["state"] == "TRACKING"
        assert received_poses[-1].pose.position.z > 0.5

        # Switch target dynamically to Pad 3 and simulate temporary dropout of Pad 3
        switch_msg = Int32()
        switch_msg.data = 3
        target_pub.publish(switch_msg)

        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if received_status and received_status[-1]["target_pad_id"] == 3 and received_status[-1]["state"] == "TRACKING":
                break
        assert received_status[-1]["target_pad_id"] == 3
        assert received_status[-1]["state"] == "TRACKING"

        # Hide Pad 3 in synthetic camera -> expect TEMP_LOST
        cam_node._marker_ids = [1, 2, 4]
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if received_status and received_status[-1]["state"] == "TEMP_LOST":
                break
        assert received_status[-1]["state"] == "TEMP_LOST"
        assert received_status[-1]["last_known_pose"] is not None
    finally:
        executor.shutdown()
        probe.destroy_node()
        vision_node.destroy_node()
        cam_node.destroy_node()
        rclpy.shutdown()


def test_empty_frame_heavy_fallback_throttling():
    pad_img, _ = _load_concentric_pad_and_detector()
    detector = OpenCVRArUcoDetector(
        dict_name="DICT_6X6_50",
        large_ids=[1],
        small_ids=[11],
        large_size_m=0.75,
        small_size_m=0.125,
        large_offset_xy=(0.0, 0.0),
        small_offset_xy=(0.0, 0.0),
        heavy_fallback_stride=4,
        recent_track_frames=2,
    )
    k, d = _camera_intrinsics()
    blank = np.full((480, 640, 3), 210, dtype=np.uint8)

    call_counts = []
    orig_detect_mapped = detector._detect_mapped

    def counted_detect_mapped(gray, scale_divisor=1.0):
        call_counts[-1] += 1
        return orig_detect_mapped(gray, scale_divisor=scale_divisor)

    detector._detect_mapped = counted_detect_mapped

    # Consecutive empty frames (stale state): stride=4 runs heavy passes only on index 0, 4, ...
    for _ in range(5):
        call_counts.append(0)
        assert detector.detect(blank, k, d) == []
    assert call_counts[0] > 1
    assert call_counts[1:4] == [1, 1, 1]
    assert call_counts[4] > 1

    # Hit resets recent-track window so immediate dropouts run full heavy passes
    hit_frame = _render_projected_pad(pad_img, k, d, z_m=2.0)
    call_counts.append(0)
    assert len(detector.detect(hit_frame, k, d)) == 1
    assert call_counts[-1] == 1

    for _ in range(3):
        call_counts.append(0)
        assert detector.detect(blank, k, d) == []
    # First 3 empty frames after hit: frames_since_hit=0,1,2 <= recent_track_frames(2) -> full passes
    assert all(c > 1 for c in call_counts[-3:])
    # 4th empty frame exceeds recent_track_frames and has empty_frame_count=3 (not % 4) -> Pass 1 only
    call_counts.append(0)
    assert detector.detect(blank, k, d) == []
    assert call_counts[-1] == 1
