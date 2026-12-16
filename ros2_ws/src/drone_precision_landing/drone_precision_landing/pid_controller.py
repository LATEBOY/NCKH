"""Modular PID & smooth trajectory controllers for precision drone landing."""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple


@dataclass
class PIDConfig:
    """Parameters for 2D horizontal precision-landing PID + smooth descent."""

    kp_xy: float = 0.55
    ki_xy: float = 0.10
    kd_xy: float = 0.24
    max_horiz_vel_mps: float = 0.32
    descent_speed_far_mps: float = 0.28
    descent_speed_near_mps: float = 0.10
    align_tolerance_far_m: float = 0.35
    align_tolerance_final_m: float = 0.04
    touchdown_altitude_m: float = 0.38
    integral_max_vel_mps: float = 0.15
    integral_active_alt_m: float = 1.8
    integral_active_err_m: float = 0.5
    deriv_limit_mps: float = 1.5
    deriv_alpha: float = 0.5
    deriv_decay_no_frame: float = 0.8


class PrecisionLandingPID:
    """2D XY PID velocity controller with filtered derivative, anti-windup, and smooth Z ramp."""

    def __init__(self, config: PIDConfig) -> None:
        self.cfg = config
        self._prev_err: Optional[Tuple[float, float]] = None
        self._int_err: Tuple[float, float] = (0.0, 0.0)
        self._prev_d: Tuple[float, float] = (0.0, 0.0)
        self._last_stamp_ns: Optional[int] = None

    def reset(self) -> None:
        self._prev_err = None
        self._int_err = (0.0, 0.0)
        self._prev_d = (0.0, 0.0)
        self._last_stamp_ns = None

    def compute_velocity(
        self,
        err_n: float,
        err_e: float,
        z_vis: float,
        dt_ctrl: float,
        vision_stamp_ns: int,
    ) -> Tuple[float, float, float]:
        """Compute NED velocity command (vx, vy, vz) in m/s."""
        horiz_err = math.hypot(err_n, err_e)

        # Update derivative only on fresh vision frames to avoid zero/spike artifacts
        if vision_stamp_ns != self._last_stamp_ns:
            if self._prev_err is None or self._last_stamp_ns is None:
                d_n, d_e = 0.0, 0.0
            else:
                dt_vis = max(0.02, min(0.25, (vision_stamp_ns - self._last_stamp_ns) / 1e9))
                lim = self.cfg.deriv_limit_mps
                raw_dn = max(-lim, min(lim, (err_n - self._prev_err[0]) / dt_vis))
                raw_de = max(-lim, min(lim, (err_e - self._prev_err[1]) / dt_vis))
                a = self.cfg.deriv_alpha
                d_n = a * raw_dn + (1.0 - a) * self._prev_d[0]
                d_e = a * raw_de + (1.0 - a) * self._prev_d[1]
            self._prev_err = (err_n, err_e)
            self._prev_d = (d_n, d_e)
            self._last_stamp_ns = vision_stamp_ns
        else:
            decay = self.cfg.deriv_decay_no_frame
            d_n = decay * self._prev_d[0]
            d_e = decay * self._prev_d[1]
            self._prev_d = (d_n, d_e)

        # Integral term with anti-windup active during low-altitude alignment
        if (
            z_vis <= self.cfg.integral_active_alt_m
            and horiz_err <= self.cfg.integral_active_err_m
            and self.cfg.ki_xy > 0.0
        ):
            max_i = self.cfg.integral_max_vel_mps / self.cfg.ki_xy
            int_n = max(-max_i, min(max_i, self._int_err[0] + err_n * dt_ctrl))
            int_e = max(-max_i, min(max_i, self._int_err[1] + err_e * dt_ctrl))
            self._int_err = (int_n, int_e)
        else:
            self._int_err = (0.0, 0.0)

        mv = self.cfg.max_horiz_vel_mps
        vx = max(
            -mv,
            min(mv, self.cfg.kp_xy * err_n + self.cfg.ki_xy * self._int_err[0] + self.cfg.kd_xy * d_n),
        )
        vy = max(
            -mv,
            min(mv, self.cfg.kp_xy * err_e + self.cfg.ki_xy * self._int_err[1] + self.cfg.kd_xy * d_e),
        )

        # Smooth continuous descent scaling (no stop-and-go braking)
        if z_vis <= self.cfg.touchdown_altitude_m:
            vz = 0.0
        else:
            z_span = max(0.3, 2.0 - self.cfg.touchdown_altitude_m)
            alt_ratio = max(0.0, min(1.0, (z_vis - self.cfg.touchdown_altitude_m) / z_span))
            vz_base = self.cfg.descent_speed_near_mps + alt_ratio * (
                self.cfg.descent_speed_far_mps - self.cfg.descent_speed_near_mps
            )
            align_tol = max(
                self.cfg.align_tolerance_final_m * 3.0,
                min(self.cfg.align_tolerance_far_m, 0.22 * z_vis),
            )
            if horiz_err <= 0.6 * align_tol:
                align_scale = 1.0
            elif horiz_err >= 1.6 * align_tol:
                align_scale = 0.0
            else:
                align_scale = (1.6 * align_tol - horiz_err) / align_tol
            vz = vz_base * align_scale

        return vx, vy, vz


class SmoothCarrotPlanner:
    """Rate-limited position setpoint generator (carrot) with anti-lag leash."""

    def __init__(self, cruise_speed_mps: float = 0.9, climb_speed_mps: float = 0.7) -> None:
        self.cruise_speed = max(0.2, float(cruise_speed_mps))
        self.climb_speed = max(0.2, float(climb_speed_mps))
        self._carrot: Optional[List[float]] = None

    def reset(self) -> None:
        self._carrot = None

    def step(
        self,
        current_ned: Tuple[float, float, float],
        target_ned: Tuple[float, float, float],
        dt: float,
    ) -> Tuple[float, float, float]:
        """Advance smooth carrot one step toward target_ned."""
        lx, ly, lz = current_ned
        px, py, pz = target_ned
        if self._carrot is None:
            self._carrot = [lx, ly, lz]
        cx, cy, cz = self._carrot

        # Step vertical carrot at <= climb_speed
        dz = pz - cz
        max_dz = self.climb_speed * dt
        cz = pz if abs(dz) <= max_dz else cz + math.copysign(max_dz, dz)

        # Climb cleanly off ground before moving horizontally
        if -lz < 0.8 and pz < -1.0:
            cx, cy = lx, ly
        else:
            dx, dy = px - cx, py - cy
            dist_xy = math.hypot(dx, dy)
            max_dxy = self.cruise_speed * dt
            if dist_xy <= max_dxy:
                cx, cy = px, py
            elif dist_xy > 1e-6:
                scale = max_dxy / dist_xy
                cx += dx * scale
                cy += dy * scale

        # Leash carrot to actual drone position so it never runs ahead while lagging
        leash_xy = max(0.8, 1.25 * self.cruise_speed)
        lag_x, lag_y = cx - lx, cy - ly
        lag_xy = math.hypot(lag_x, lag_y)
        if lag_xy > leash_xy:
            cx = lx + lag_x * (leash_xy / lag_xy)
            cy = ly + lag_y * (leash_xy / lag_xy)
        leash_z = max(0.6, 1.25 * self.climb_speed)
        if abs(cz - lz) > leash_z:
            cz = lz + math.copysign(leash_z, cz - lz)

        self._carrot = [cx, cy, cz]
        return cx, cy, cz
