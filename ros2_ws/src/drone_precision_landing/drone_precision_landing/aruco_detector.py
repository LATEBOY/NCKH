"""Marker detector abstraction for RArUco (OpenCV) and future ArUco Nano (pybind11)."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
import math
import time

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
    ) -> None:
        dict_id = getattr(cv2.aruco, dict_name, cv2.aruco.DICT_4X4_50)
        self._aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
        self._params = self._build_detector_params()
        self._detector = (
            cv2.aruco.ArucoDetector(self._aruco_dict, self._params)
            if hasattr(cv2.aruco, "ArucoDetector")
            else None
        )

        # Map marker_id -> (pad_id, scale_type, size_m, offset_xy)
        self._marker_map: Dict[int, Tuple[int, str, float, Tuple[float, float]]] = {}
        for idx, mid in enumerate(large_ids):
            pad_id = idx + 1
            self._marker_map[int(mid)] = (pad_id, "large", large_size_m, large_offset_xy)
        for idx, mid in enumerate(small_ids):
            pad_id = idx + 1
            self._marker_map[int(mid)] = (pad_id, "small", small_size_m, small_offset_xy)

        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if enable_clahe else None
        self._enable_pyramid = enable_pyramid

        # One-way hysteresis state per pad to prevent large/small marker ping-pong
        self._small_streak: Dict[int, int] = {}
        self._small_locked: Dict[int, bool] = {}
        self._small_last_seen: Dict[int, float] = {}

    @staticmethod
    def _build_detector_params():
        params = (
            cv2.aruco.DetectorParameters_create()
            if hasattr(cv2.aruco, "DetectorParameters_create")
            else cv2.aruco.DetectorParameters()
        )
        params.adaptiveThreshWinSizeMin = 3
        params.adaptiveThreshWinSizeMax = 23
        params.adaptiveThreshWinSizeStep = 10
        params.minMarkerPerimeterRate = 0.02
        if hasattr(cv2.aruco, "CORNER_REFINE_SUBPIX"):
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        return params

    def _detect_raw(self, gray: np.ndarray) -> Tuple[List[np.ndarray], Optional[np.ndarray]]:
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self._aruco_dict, parameters=self._params
            )
        return list(corners), ids

    def detect(
        self,
        bgr_image: np.ndarray,
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
    ) -> List[MarkerDetection]:
        gray = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2GRAY)
        if self._clahe is not None:
            gray = self._clahe.apply(gray)

        raw_corners, raw_ids = self._detect_raw(gray)
        candidates: Dict[int, Tuple[np.ndarray, int]] = {}
        if raw_ids is not None:
            for c, mid in zip(raw_corners, raw_ids.flatten()):
                candidates[int(mid)] = (c, int(mid))

        # Optional upscaled center crop for high-altitude small-pixel markers
        if self._enable_pyramid and not candidates:
            h, w = gray.shape[:2]
            up = cv2.resize(gray, (w * 2, h * 2), interpolation=cv2.INTER_LINEAR)
            up_corners, up_ids = self._detect_raw(up)
            if up_ids is not None:
                for c, mid in zip(up_corners, up_ids.flatten()):
                    if int(mid) not in candidates:
                        candidates[int(mid)] = (c / 2.0, int(mid))

        # Occlusion recovery: mask out colored foreign objects (leaf/paper) and reconnect lines
        if not candidates:
            hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)
            occ_mask = (hsv[:, :, 1] > 45).astype(np.uint8) * 255
            if cv2.countNonZero(occ_mask) > 20:
                occ_mask = cv2.dilate(occ_mask, np.ones((5, 5), np.uint8), iterations=1)
                reconstructed = cv2.inpaint(gray, occ_mask, 5, cv2.INPAINT_TELEA)
                rec_corners, rec_ids = self._detect_raw(reconstructed)
                if rec_ids is not None:
                    for c, mid in zip(rec_corners, rec_ids.flatten()):
                        candidates[int(mid)] = (c, int(mid))

        by_pad: Dict[int, List[MarkerDetection]] = {}
        for mid, (corners, _) in candidates.items():
            if mid not in self._marker_map:
                continue
            pad_id, scale_type, size_m, offset_xy = self._marker_map[mid]
            obj_pts = _square_object_points(size_m)
            img_pts = corners.reshape(4, 2).astype(np.float32)

            pnp_flag = (
                cv2.SOLVEPNP_IPPE_SQUARE
                if hasattr(cv2, "SOLVEPNP_IPPE_SQUARE")
                else cv2.SOLVEPNP_ITERATIVE
            )
            ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, camera_matrix, dist_coeffs, flags=pnp_flag)
            if not ok:
                continue

            # Shift from marker center to pad center in marker frame
            rot_mat, _ = cv2.Rodrigues(rvec)
            marker_to_pad = np.array([[-offset_xy[0]], [-offset_xy[1]], [0.0]], dtype=np.float64)
            pad_tvec = tvec.reshape(3, 1) + rot_mat @ marker_to_pad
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

        # One-way hysteresis per pad: lock onto small marker after 3 consecutive frames
        # below 1.0 m; never jump back to large unless small is lost > 0.6 s or z > 1.5 m.
        now = time.monotonic()
        selected: List[MarkerDetection] = []
        for pad_id, dets in by_pad.items():
            small = next((d for d in dets if d.scale_type == "small"), None)
            large = next((d for d in dets if d.scale_type == "large"), None)

            if small is not None and small.tvec_cam[2] < 1.0:
                self._small_streak[pad_id] = self._small_streak.get(pad_id, 0) + 1
                self._small_last_seen[pad_id] = now
                if self._small_streak[pad_id] >= 3:
                    self._small_locked[pad_id] = True
            else:
                self._small_streak[pad_id] = 0
                if self._small_locked.get(pad_id, False):
                    lost_sec = now - self._small_last_seen.get(pad_id, 0.0)
                    if lost_sec > 0.6 or (large is not None and large.tvec_cam[2] > 1.5):
                        self._small_locked[pad_id] = False

            if self._small_locked.get(pad_id, False):
                if small is not None:
                    selected.append(small)
                # While locked to small, suppress large during brief <0.6s occlusion
                continue

            if large is not None:
                selected.append(large)
            elif small is not None:
                selected.append(small)
            else:
                selected.append(dets[0])
        return selected
