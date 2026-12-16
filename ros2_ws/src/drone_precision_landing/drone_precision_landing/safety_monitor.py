"""Pre-flight and in-flight safety monitor: battery RTL budgeting & landing zone verification."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from drone_precision_landing.obstacle_avoidance import ObstacleAvoidancePlanner


@dataclass
class SafetyConfig:
    """Safety thresholds for autonomous delivery missions."""

    enable_battery_check: bool = True
    battery_min_remaining_pct: float = 20.0
    battery_reserve_per_meter_pct: float = 0.25
    battery_min_voltage_v: float = 13.6  # 4S LiPo safe floor (~3.4 V/cell)
    max_landing_tilt_deg: float = 12.0
    max_touchdown_speed_mps: float = 0.55
    min_pad_obstacle_clearance_m: float = 0.85


@dataclass
class SafetyDecision:
    """Structured safety verdict."""

    safe: bool
    action: str  # "PROCEED", "HOLD", "ABORT_PAD", "RTL"
    reason: str


def _tilt_deg_from_quaternion(q: Tuple[float, float, float, float]) -> float:
    """Compute total tilt angle (deg) from vertical using PX4 attitude quaternion (w, x, y, z)."""
    w, x, y, z = (float(v) for v in q)
    # Body Z axis projected onto NED Z axis: r22 = 1 - 2*(x^2 + y^2)
    cos_tilt = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
    return math.degrees(math.acos(cos_tilt))


class SafetyMonitor:
    """Monitors PX4 battery state and landing zone safety before transit and touchdown."""

    def __init__(self, config: Optional[SafetyConfig] = None) -> None:
        self.cfg = config or SafetyConfig()
        self._remaining_pct: Optional[float] = None
        self._voltage_v: Optional[float] = None
        self._last_battery_s: Optional[float] = None

    @property
    def remaining_pct(self) -> Optional[float]:
        return self._remaining_pct

    @property
    def voltage_v(self) -> Optional[float]:
        return self._voltage_v

    def update_battery(
        self, remaining_fraction: float, voltage_v: float, now_s: float, connected: bool = True
    ) -> None:
        """Ingest PX4 BatteryStatus (remaining in 0..1, -1 if unknown)."""
        if not connected:
            return
        if math.isfinite(remaining_fraction) and 0.0 <= remaining_fraction <= 1.0:
            self._remaining_pct = float(remaining_fraction) * 100.0
        if math.isfinite(voltage_v) and voltage_v > 0.0:
            self._voltage_v = float(voltage_v)
        self._last_battery_s = now_s

    def check_battery_for_leg(
        self,
        cur_xy: Tuple[float, float],
        target_xy: Tuple[float, float],
        home_xy: Tuple[float, float],
    ) -> SafetyDecision:
        """Verify battery is sufficient to fly cur -> target -> home with safety reserve."""
        if not self.cfg.enable_battery_check or self._remaining_pct is None:
            return SafetyDecision(True, "PROCEED", "battery_telemetry_unavailable")

        if self._remaining_pct <= self.cfg.battery_min_remaining_pct:
            return SafetyDecision(
                False,
                "RTL",
                f"low_battery ({self._remaining_pct:.1f}% <= {self.cfg.battery_min_remaining_pct:.1f}%)",
            )

        if self._voltage_v is not None and self._voltage_v <= self.cfg.battery_min_voltage_v:
            return SafetyDecision(
                False,
                "RTL",
                f"low_voltage ({self._voltage_v:.2f}V <= {self.cfg.battery_min_voltage_v:.2f}V)",
            )

        leg_dist = math.hypot(target_xy[0] - cur_xy[0], target_xy[1] - cur_xy[1])
        rtl_dist = math.hypot(home_xy[0] - target_xy[0], home_xy[1] - target_xy[1])
        required_pct = self.cfg.battery_min_remaining_pct + (
            (leg_dist + rtl_dist) * self.cfg.battery_reserve_per_meter_pct
        )
        if self._remaining_pct < required_pct:
            return SafetyDecision(
                False,
                "RTL",
                f"insufficient_battery_for_leg ({self._remaining_pct:.1f}% < required {required_pct:.1f}%)",
            )

        return SafetyDecision(True, "PROCEED", f"battery_ok ({self._remaining_pct:.1f}%)")

    def check_landing_zone(
        self,
        pad_ned_xy: Tuple[float, float],
        obstacle_planner: Optional[ObstacleAvoidancePlanner] = None,
        attitude_q: Optional[Tuple[float, float, float, float]] = None,
        vel_xy: Optional[Tuple[float, float]] = None,
    ) -> SafetyDecision:
        """Verify pad obstacle clearance, drone tilt, and lateral velocity before touchdown/drop."""
        if obstacle_planner is not None and obstacle_planner.is_point_blocked(
            pad_ned_xy[0],
            pad_ned_xy[1],
            margin=self.cfg.min_pad_obstacle_clearance_m,
            altitude_m=0.5,
        ):
            return SafetyDecision(False, "ABORT_PAD", "obstacle_too_close_to_pad")

        if attitude_q is not None:
            tilt_deg = _tilt_deg_from_quaternion(attitude_q)
            if tilt_deg > self.cfg.max_landing_tilt_deg:
                return SafetyDecision(
                    False,
                    "HOLD",
                    f"excessive_tilt ({tilt_deg:.1f}deg > {self.cfg.max_landing_tilt_deg:.1f}deg)",
                )

        if vel_xy is not None:
            speed_xy = math.hypot(float(vel_xy[0]), float(vel_xy[1]))
            if speed_xy > self.cfg.max_touchdown_speed_mps:
                return SafetyDecision(
                    False,
                    "HOLD",
                    f"excessive_lateral_speed ({speed_xy:.2f}m/s > {self.cfg.max_touchdown_speed_mps:.2f}m/s)",
                )

        return SafetyDecision(True, "PROCEED", "landing_zone_safe")
