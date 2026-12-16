"""Lightweight 3D Constant-Velocity EKF for ArUco target pose smoothing."""

from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np


@dataclass
class EKFConfig:
    """Noise parameters for 6-state (x, y, z, vx, vy, vz) target EKF."""

    process_noise_pos: float = 0.015
    process_noise_vel: float = 0.35
    meas_noise_xy_low_alt: float = 0.0025
    meas_noise_xy_high_alt: float = 0.012
    meas_noise_z_low_alt: float = 0.0025
    meas_noise_z_high_alt: float = 0.010
    reset_timeout_sec: float = 1.0
    max_innovation_m: float = 0.85


class TargetPoseEKF:
    """6-state [x, y, z, vx, vy, vz] Kalman filter per landing pad in Body FRD frame."""

    def __init__(self, config: Optional[EKFConfig] = None) -> None:
        self.cfg = config or EKFConfig()
        self._states: Dict[int, dict] = {}

    def reset(self, pad_id: Optional[int] = None) -> None:
        if pad_id is None:
            self._states.clear()
        else:
            self._states.pop(pad_id, None)

    def update(
        self,
        pad_id: int,
        x_meas: float,
        y_meas: float,
        z_meas: float,
        now_s: float,
        hard_scale_jump: bool = False,
    ) -> Tuple[float, float, float]:
        """Predict and update EKF state with a new solvePnP measurement (x, y, z)."""
        z_vec = np.array([x_meas, y_meas, z_meas], dtype=np.float64)
        st = self._states.get(pad_id)

        if st is None or (now_s - st["t"]) > self.cfg.reset_timeout_sec:
            x0 = np.array([x_meas, y_meas, z_meas, 0.0, 0.0, 0.0], dtype=np.float64)
            p0 = np.diag([0.05, 0.05, 0.05, 0.25, 0.25, 0.25]).astype(np.float64)
            self._states[pad_id] = {"x": x0, "P": p0, "t": now_s}
            return x_meas, y_meas, max(0.05, z_meas)

        dt = max(0.005, min(0.25, now_s - st["t"]))
        st["t"] = now_s

        # State transition matrix F (constant velocity model)
        F = np.eye(6, dtype=np.float64)
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt

        q_p = self.cfg.process_noise_pos * dt
        q_v = self.cfg.process_noise_vel * dt
        Q = np.diag([q_p, q_p, q_p, q_v, q_v, q_v]).astype(np.float64)

        # Predict
        x_pred = F @ st["x"]
        P_pred = F @ st["P"] @ F.T + Q

        # Measurement model H = [I_3, 0_3]
        H = np.zeros((3, 6), dtype=np.float64)
        H[0, 0] = H[1, 1] = H[2, 2] = 1.0

        r_xy = (
            self.cfg.meas_noise_xy_low_alt
            if z_meas < 1.0
            else self.cfg.meas_noise_xy_high_alt
        )
        r_z = (
            self.cfg.meas_noise_z_low_alt
            if z_meas < 1.0
            else self.cfg.meas_noise_z_high_alt
        )
        if hard_scale_jump:
            r_xy *= 2.5
            r_z *= 2.0
        R = np.diag([r_xy, r_xy, r_z]).astype(np.float64)

        # Innovation gating to reject single-frame solvePnP flips/outliers
        innov = z_vec - (H @ x_pred)
        innov_norm = float(np.linalg.norm(innov))
        if innov_norm > self.cfg.max_innovation_m:
            innov *= self.cfg.max_innovation_m / innov_norm

        S = H @ P_pred @ H.T + R
        K = P_pred @ H.T @ np.linalg.inv(S)

        x_upd = x_pred + K @ innov
        I6 = np.eye(6, dtype=np.float64)
        P_upd = (I6 - K @ H) @ P_pred

        x_upd[2] = max(0.05, float(x_upd[2]))
        st["x"] = x_upd
        st["P"] = P_upd
        return float(x_upd[0]), float(x_upd[1]), float(x_upd[2])

    def predict_only(self, pad_id: int, now_s: float) -> Optional[Tuple[float, float, float]]:
        """Predict target pose during brief marker occlusion without measurement update."""
        st = self._states.get(pad_id)
        if st is None or (now_s - st["t"]) > self.cfg.reset_timeout_sec:
            return None
        dt = max(0.0, min(0.25, now_s - st["t"]))
        x = st["x"]
        px = float(x[0] + x[3] * dt)
        py = float(x[1] + x[4] * dt)
        pz = max(0.05, float(x[2] + x[5] * dt))
        return px, py, pz
