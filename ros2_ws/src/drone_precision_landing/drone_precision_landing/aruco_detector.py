"""Marker detector abstraction for RArUco (OpenCV) and future ArUco Nano (pybind11)."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
import math

import cv2
import numpy as np


@dataclass
class MarkerDetection:
    """Represents a single pad pose estimate in the camera optical frame."""

    pad_id: int
    marker_id: int
    scale_type: str  # "large" or "small"
    tvec_cam: Tuple[float, float, float]  # Pad center (x, y, z) in camera frame [m]
    rvec_cam: Tuple[float, float, float]
    yaw_cam: float
    corners: np.ndarray


class BaseMarkerDetector(ABC):
    """Abstract detector interface so Stage B can swap in C++ ArUco Nano."""

    @abstractmethod
    def detect(
        self,
        bgr_image: np.ndarray,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
    ) -> List[MarkerDetection]:
        """Detect landing pads and return pad-center 6-DoF poses in camera frame."""


def _square_object_points(size_m: float) -> np.ndarray:
    half = size_m / 2.0
    return np.array(
        [
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float32,
    )


class OpenCVRArUcoDetector(BaseMarkerDetector):
    """Multi-scale OpenCV ArUco detector supporting large + small pad markers."""

    def __init__(
        self,
        dict_name: str,
        large_ids: List[int],
        small_ids: List[int],
        large_size_m: float,
        small_size_m: float,
        large_offset_xy: Tuple[float, float],
        small_offset_xy: Tuple[float, float],
        enable_clahe: bool = True,
        enable_pyramid: bool = True,
        marker_size_overrides: Optional[Dict[int, float]] = None,
        heavy_fallback_stride: int = 4,
        recent_track_frames: int = 30,
    ) -> None:
        dict_id = getattr(cv2.aruco, dict_name, cv2.aruco.DICT_4X4_50)
        self._aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
        self._params = self._build_detector_params()
        self._detector = (
            cv2.aruco.ArucoDetector(self._aruco_dict, self._params)
            if hasattr(cv2.aruco, "ArucoDetector")
            else None
        )

        size_overrides = {int(k): float(v) for k, v in (marker_size_overrides or {}).items()}

        # Map marker_id -> (pad_id, scale_type, size_m, offset_xy)
        self._marker_map: Dict[int, Tuple[int, str, float, Tuple[float, float]]] = {}
        for idx, mid in enumerate(large_ids):
            mid_int = int(mid)
            pad_id = idx + 1
            size_m = size_overrides.get(mid_int, large_size_m)
            self._marker_map[mid_int] = (pad_id, "large", size_m, large_offset_xy)
        for idx, mid in enumerate(small_ids):
            mid_int = int(mid)
            pad_id = idx + 1
            size_m = size_overrides.get(mid_int, small_size_m)
            self._marker_map[mid_int] = (pad_id, "small", size_m, small_offset_xy)
        for mid_int, size_m in size_overrides.items():
            if mid_int not in self._marker_map:
                self._marker_map[mid_int] = (mid_int, "custom", size_m, (0.0, 0.0))

        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if enable_clahe else None
        self._enable_pyramid = enable_pyramid
        self._heavy_fallback_stride = max(1, int(heavy_fallback_stride))
        self._recent_track_frames = max(0, int(recent_track_frames))
        self._empty_frame_count = 0
        self._frames_since_hit = self._recent_track_frames + 1

    @staticmethod
    def _build_detector_params():
        params = (
            cv2.aruco.DetectorParameters_create()
            if hasattr(cv2.aruco, "DetectorParameters_create")
            else cv2.aruco.DetectorParameters()
        )
        # Span small high-altitude markers through thick low-altitude borders without
        # triggering noisy 3x3 contour explosions on sensor noise.
        params.adaptiveThreshWinSizeMin = 7
        params.adaptiveThreshWinSizeMax = 47
        params.adaptiveThreshWinSizeStep = 10
        params.minMarkerPerimeterRate = 0.02
        # Tolerate mild corner rounding / bit smearing under wind tilt, blur, and noise.
        params.polygonalApproxAccuracyRate = 0.05
        params.minCornerDistanceRate = 0.03
        params.perspectiveRemovePixelPerCell = 8
        params.perspectiveRemoveIgnoredMarginPerCell = 0.18
        params.maxErroneousBitsInBorderRate = 0.45
        params.errorCorrectionRate = 0.7
        if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            params.cornerRefinementMinAccuracy = 0.05
        return params

    def _detect_raw(self, gray: np.ndarray) -> Tuple[List[np.ndarray], Optional[np.ndarray]]:
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self._aruco_dict, parameters=self._params
            )
        return list(corners), ids

    def _detect_mapped(
        self,
        gray: np.ndarray,
        scale_divisor: float = 1.0,
    ) -> Dict[int, Tuple[np.ndarray, int]]:
        raw_corners, raw_ids = self._detect_raw(gray)
        mapped: Dict[int, Tuple[np.ndarray, int]] = {}
        if raw_ids is not None:
            for c, mid in zip(raw_corners, raw_ids.flatten()):
                mid_int = int(mid)
                if mid_int in self._marker_map and mid_int not in mapped:
                    pts = c / scale_divisor if scale_divisor != 1.0 else c
                    mapped[mid_int] = (pts, mid_int)
        return mapped

    @staticmethod
    def _solve_marker_pnp(
        obj_pts: np.ndarray,
        img_pts: np.ndarray,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
    ) -> Tuple[bool, Optional[np.ndarray], Optional[np.ndarray]]:
        flags_to_try = [cv2.SOLVEPNP_ITERATIVE]
        if hasattr(cv2, "SOLVEPNP_IPPE_SQUARE"):
            flags_to_try.insert(0, cv2.SOLVEPNP_IPPE_SQUARE)
        for flag in flags_to_try:
            ok, rvec, tvec = cv2.solvePnP(
                obj_pts, img_pts, camera_matrix, dist_coeffs, flags=flag
            )
            if (
                ok
                and np.all(np.isfinite(rvec))
                and np.all(np.isfinite(tvec))
                and 0.05 < float(tvec[2, 0]) < 25.0
            ):
                return True, rvec, tvec
        return False, None, None

    def detect(
        self,
        bgr_image: np.ndarray,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
    ) -> List[MarkerDetection]:
        raw_gray = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2GRAY)
        # Light 3x3 Gaussian denoise suppresses sensor noise before thresholding
        # without distorting marker geometry (< 0.2 ms on 640x480).
        smooth = cv2.GaussianBlur(raw_gray, (3, 3), 0)

        # Pass 1: fast denoised gray (handles clean + noisy frames directly)
        candidates = self._detect_mapped(smooth)

        # Throttle heavy fallback passes (2-5) on sustained empty frames during cruise/transit
        # while keeping them active immediately after a recent detection or every Nth empty frame.
        run_heavy = (
            self._frames_since_hit <= self._recent_track_frames
            or (self._empty_frame_count % self._heavy_fallback_stride == 0)
        )

        # Pass 2: local illumination normalization (cancels cast shadows / uneven lighting
        # that otherwise break OpenCV's per-marker global Otsu bit thresholding)
        if not candidates and run_heavy:
            bg = cv2.GaussianBlur(smooth, (0, 0), 15)
            norm = cv2.divide(smooth, np.maximum(bg, 1), scale=200)
            candidates = self._detect_mapped(norm)

        # Pass 3: CLAHE + mild unsharp mask on denoised gray (low contrast / motion blur)
        if not candidates and run_heavy and self._clahe is not None:
            eq = self._clahe.apply(smooth)
            sharp = cv2.addWeighted(eq, 1.5, cv2.GaussianBlur(eq, (0, 0), 2.0), -0.5, 0)
            candidates = self._detect_mapped(sharp)

        # Pass 4: optional 2x upscaled pyramid for high-altitude small-pixel markers
        if not candidates and run_heavy and self._enable_pyramid:
            h, w = smooth.shape[:2]
            up = cv2.resize(smooth, (w * 2, h * 2), interpolation=cv2.INTER_LINEAR)
            candidates = self._detect_mapped(up, scale_divisor=2.0)

        # Pass 5: occlusion recovery for compact colored foreign objects (leaf/paper).
        # Blur BGR first and cap mask coverage so sensor noise never triggers inpaint.
        if not candidates and run_heavy:
            blurred_bgr = cv2.GaussianBlur(bgr_image, (5, 5), 0)
            hsv = cv2.cvtColor(blurred_bgr, cv2.COLOR_BGR2HSV)
            occ_mask = (hsv[:, :, 1] > 45).astype(np.uint8) * 255
            occ_px = cv2.countNonZero(occ_mask)
            if 20 < occ_px < int(0.35 * occ_mask.size):
                occ_mask = cv2.dilate(occ_mask, np.ones((5, 5), np.uint8), iterations=1)
                reconstructed = cv2.inpaint(smooth, occ_mask, 5, cv2.INPAINT_TELEA)
                candidates = self._detect_mapped(reconstructed)

        if candidates:
            self._frames_since_hit = 0
            self._empty_frame_count = 0
        else:
            self._frames_since_hit += 1
            self._empty_frame_count += 1

        by_pad: Dict[int, List[MarkerDetection]] = {}
        for mid, (corners, _) in candidates.items():
            pad_id, scale_type, size_m, offset_xy = self._marker_map[mid]
            obj_pts = _square_object_points(size_m)
            img_pts = corners.reshape(4, 2).astype(np.float32)

            ok, rvec, tvec = self._solve_marker_pnp(obj_pts, img_pts, camera_matrix, dist_coeffs)
            if not ok or rvec is None or tvec is None:
                continue

            # Shift from marker center to pad center in marker frame
            rot_mat, _ = cv2.Rodrigues(rvec)
            marker_to_pad = np.array([[-offset_xy[0]], [-offset_xy[1]], [0.0]], dtype=np.float64)
            pad_tvec = tvec.reshape(3, 1) + rot_mat @ marker_to_pad
            if not (np.all(np.isfinite(pad_tvec)) and 0.05 < float(pad_tvec[2, 0]) < 25.0):
                continue
            yaw_cam = math.atan2(rot_mat[1, 0], rot_mat[0, 0])

            det = MarkerDetection(
                pad_id=pad_id,
                marker_id=mid,
                scale_type=scale_type,
                tvec_cam=(float(pad_tvec[0, 0]), float(pad_tvec[1, 0]), float(pad_tvec[2, 0])),
                rvec_cam=(float(rvec[0, 0]), float(rvec[1, 0]), float(rvec[2, 0])),
                yaw_cam=yaw_cam,
                corners=img_pts,
            )
            by_pad.setdefault(pad_id, []).append(det)

        # Smooth altitude-based pose blending for concentric large + small markers:
        # - z >= 1.50 m: pure large marker (wider baseline at altitude)
        # - z <= 0.85 m: pure small marker (stays centered inside FOV down to 0.20 m)
        # - 0.85 m < z < 1.50 m: continuous linear blend (zero step-jump handoff)
        # If only one scale is visible, always use it immediately (never drop valid frames).
        selected: List[MarkerDetection] = []
        for dets in by_pad.values():
            small = next((d for d in dets if d.scale_type == "small"), None)
            large = next((d for d in dets if d.scale_type == "large"), None)

            if large is not None and small is not None:
                selected.append(self._blend_concentric(large, small))
            elif small is not None:
                selected.append(small)
            elif large is not None:
                selected.append(large)
            else:
                selected.append(dets[0])
        return selected

    @staticmethod
    def _blend_concentric(
        large: MarkerDetection,
        small: MarkerDetection,
        z_high: float = 1.50,
        z_low: float = 0.85,
    ) -> MarkerDetection:
        z_ref = 0.5 * (large.tvec_cam[2] + small.tvec_cam[2])
        if z_ref >= z_high:
            return large
        if z_ref <= z_low:
            return small

        w_small = (z_high - z_ref) / (z_high - z_low)
        w_large = 1.0 - w_small
        tvec = (
            w_large * large.tvec_cam[0] + w_small * small.tvec_cam[0],
            w_large * large.tvec_cam[1] + w_small * small.tvec_cam[1],
            w_large * large.tvec_cam[2] + w_small * small.tvec_cam[2],
        )
        yaw_cam = math.atan2(
            w_large * math.sin(large.yaw_cam) + w_small * math.sin(small.yaw_cam),
            w_large * math.cos(large.yaw_cam) + w_small * math.cos(small.yaw_cam),
        )
        primary = small if w_small >= 0.5 else large
        return MarkerDetection(
            pad_id=large.pad_id,
            marker_id=primary.marker_id,
            scale_type="blend",
            tvec_cam=tvec,
            rvec_cam=primary.rvec_cam,
            yaw_cam=yaw_cam,
            corners=primary.corners,
        )


@dataclass
class TargetTrackingStatus:
    """Tracking snapshot for the selected landing pad ID, including temporary-loss handling."""

    target_pad_id: int
    state: str  # "IDLE", "TRACKING", "TEMP_LOST", or "LOST"
    time_since_seen: Optional[float]
    last_known_pose: Optional[Dict[str, float]]
    visible_pad_ids: List[int]

    def to_dict(self, stamp_ns: int) -> Dict[str, object]:
        return {
            "stamp_ns": stamp_ns,
            "target_pad_id": self.target_pad_id,
            "state": self.state,
            "time_since_seen": self.time_since_seen,
            "last_known_pose": self.last_known_pose,
            "visible_pad_ids": self.visible_pad_ids,
        }


class TargetPadTracker:
    """Tracks a requested pad ID across frames and classifies temporary vs. full loss."""

    def __init__(
        self,
        target_pad_id: int = 1,
        temp_lost_timeout_sec: float = 1.5,
    ) -> None:
        self._target_pad_id = int(target_pad_id)
        self._temp_lost_timeout_sec = max(0.05, float(temp_lost_timeout_sec))
        self._last_seen_time: Optional[float] = None
        self._last_known_pose: Optional[Dict[str, float]] = None

    @property
    def target_pad_id(self) -> int:
        return self._target_pad_id

    def set_target_pad_id(self, pad_id: int) -> None:
        pad_id = int(pad_id)
        if pad_id != self._target_pad_id:
            self._target_pad_id = pad_id
            self._last_seen_time = None
            self._last_known_pose = None

    def update(
        self,
        detections_payload: List[Dict[str, object]],
        now_sec: float,
    ) -> TargetTrackingStatus:
        visible_ids = sorted({int(d["pad_id"]) for d in detections_payload})
        match = next(
            (d for d in detections_payload if int(d["pad_id"]) == self._target_pad_id),
            None,
        )

        if match is not None:
            self._last_seen_time = now_sec
            self._last_known_pose = {
                "x_body": float(match["x_body"]),
                "y_body": float(match["y_body"]),
                "z_body": float(match["z_body"]),
                "yaw_cam": float(match["yaw_cam"]),
                "marker_id": int(match["marker_id"]),
            }
            return TargetTrackingStatus(
                target_pad_id=self._target_pad_id,
                state="TRACKING",
                time_since_seen=0.0,
                last_known_pose=dict(self._last_known_pose),
                visible_pad_ids=visible_ids,
            )

        if self._last_seen_time is None:
            return TargetTrackingStatus(
                target_pad_id=self._target_pad_id,
                state="IDLE",
                time_since_seen=None,
                last_known_pose=None,
                visible_pad_ids=visible_ids,
            )

        elapsed = max(0.0, now_sec - self._last_seen_time)
        state = "TEMP_LOST" if elapsed <= self._temp_lost_timeout_sec else "LOST"
        return TargetTrackingStatus(
            target_pad_id=self._target_pad_id,
            state=state,
            time_since_seen=elapsed,
            last_known_pose=dict(self._last_known_pose) if self._last_known_pose else None,
            visible_pad_ids=visible_ids,
        )
