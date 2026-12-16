"""Delivery order manager with obstacle-aware A* route optimization (Nearest-Neighbor + 2-opt)."""

from dataclasses import asdict, dataclass
from enum import Enum
import math
from typing import Dict, List, Optional, Tuple

from drone_precision_landing.obstacle_avoidance import ObstacleAvoidancePlanner


class DeliveryStatus(str, Enum):
    PENDING = "PENDING"
    IN_TRANSIT = "IN_TRANSIT"
    DROPPING = "DROPPING"
    DELIVERED = "DELIVERED"
    ABORTED = "ABORTED"


@dataclass
class DeliveryOrder:
    order_id: str
    pad_id: int
    status: DeliveryStatus = DeliveryStatus.PENDING
    planned_distance_m: float = 0.0
    err_xy_m: Optional[float] = None
    abort_reason: str = ""

    def to_dict(self) -> dict:
        data = asdict(self)
        data["status"] = self.status.value
        return data


def _path_length(start: Tuple[float, float], waypoints: List[Tuple[float, float]]) -> float:
    total = 0.0
    prev = start
    for wp in waypoints:
        total += math.hypot(wp[0] - prev[0], wp[1] - prev[1])
        prev = wp
    return total


class DeliveryManager:
    """Manages delivery orders, optimizes multi-stop order via A* + 2-opt, and tracks status."""

    def __init__(
        self,
        initial_pad_ids: Optional[List[int]] = None,
        delivery_mode: str = "multi_stop",
        home_ned: Tuple[float, float] = (0.0, 0.0),
    ) -> None:
        self.delivery_mode = delivery_mode  # "multi_stop" or "hub_and_spoke"
        self.home_ned = (float(home_ned[0]), float(home_ned[1]))
        self._order_seq = 0
        self._orders: List[DeliveryOrder] = []
        self._active_idx: Optional[int] = None
        if initial_pad_ids:
            self.add_orders(initial_pad_ids)

    @property
    def orders(self) -> List[DeliveryOrder]:
        return list(self._orders)

    def add_orders(self, pad_ids: List[int]) -> List[DeliveryOrder]:
        """Append new delivery orders (skipping duplicates that are already pending/active)."""
        active_pads = {
            o.pad_id
            for o in self._orders
            if o.status in (DeliveryStatus.PENDING, DeliveryStatus.IN_TRANSIT, DeliveryStatus.DROPPING)
        }
        added: List[DeliveryOrder] = []
        for pid in pad_ids:
            pad_id = int(pid)
            if pad_id in active_pads:
                continue
            self._order_seq += 1
            order = DeliveryOrder(order_id=f"ORD-{self._order_seq:03d}", pad_id=pad_id)
            self._orders.append(order)
            active_pads.add(pad_id)
            added.append(order)
        return added

    def pending_orders(self) -> List[DeliveryOrder]:
        return [o for o in self._orders if o.status == DeliveryStatus.PENDING]

    def current_order(self) -> Optional[DeliveryOrder]:
        if self._active_idx is None or self._active_idx >= len(self._orders):
            return None
        return self._orders[self._active_idx]

    def all_pad_ids(self) -> List[int]:
        return [o.pad_id for o in self._orders]

    def _pair_distance(
        self,
        a: Tuple[float, float],
        b: Tuple[float, float],
        planner: Optional[ObstacleAvoidancePlanner],
        altitude_m: float,
    ) -> float:
        if planner is None or not planner.obstacles:
            return math.hypot(b[0] - a[0], b[1] - a[1])
        path = planner.plan_path(a, b, altitude_m=altitude_m)
        return _path_length(a, path)

    def optimize_route(
        self,
        start_xy: Tuple[float, float],
        pad_positions: Dict[int, Tuple[float, float]],
        planner: Optional[ObstacleAvoidancePlanner] = None,
        altitude_m: float = 3.0,
        return_to_home: bool = True,
    ) -> Tuple[List[int], float]:
        """Reorder PENDING orders to minimize total obstacle-free travel distance (NN + 2-opt)."""
        done_or_active = [o for o in self._orders if o.status != DeliveryStatus.PENDING]
        pending = [o for o in self._orders if o.status == DeliveryStatus.PENDING]

        mapped = [o for o in pending if o.pad_id in pad_positions]
        unmapped = [o for o in pending if o.pad_id not in pad_positions]
        if len(mapped) <= 1:
            total = 0.0
            if len(mapped) == 1:
                pos = pad_positions[mapped[0].pad_id]
                d = self._pair_distance(start_xy, pos, planner, altitude_m)
                mapped[0].planned_distance_m = round(d, 2)
                total = d + (self._pair_distance(pos, self.home_ned, planner, altitude_m) if return_to_home else 0.0)
            return [o.pad_id for o in mapped + unmapped], round(total, 2)

        # Build pairwise A* distance cache
        pts: Dict[str, Tuple[float, float]] = {"START": start_xy, "HOME": self.home_ned}
        for o in mapped:
            pts[str(o.pad_id)] = pad_positions[o.pad_id]

        dist_cache: Dict[Tuple[str, str], float] = {}

        def _dist(k1: str, k2: str) -> float:
            if k1 == k2:
                return 0.0
            key = (k1, k2)
            if key not in dist_cache:
                d = self._pair_distance(pts[k1], pts[k2], planner, altitude_m)
                dist_cache[key] = d
                dist_cache[(k2, k1)] = d
            return dist_cache[key]

        # 1) Nearest-Neighbor initial tour
        remaining = list(mapped)
        tour: List[DeliveryOrder] = []
        cur_key = "START"
        while remaining:
            best = min(remaining, key=lambda o: _dist(cur_key, str(o.pad_id)))
            tour.append(best)
            remaining.remove(best)
            cur_key = str(best.pad_id)

        def _tour_cost(seq: List[DeliveryOrder]) -> float:
            cost = _dist("START", str(seq[0].pad_id))
            for i in range(len(seq) - 1):
                cost += _dist(str(seq[i].pad_id), str(seq[i + 1].pad_id))
            if return_to_home:
                cost += _dist(str(seq[-1].pad_id), "HOME")
            return cost

        # 2) 2-opt local search improvement
        improved = True
        best_cost = _tour_cost(tour)
        while improved:
            improved = False
            for i in range(len(tour) - 1):
                for j in range(i + 1, len(tour)):
                    candidate = tour[:i] + list(reversed(tour[i : j + 1])) + tour[j + 1 :]
                    cand_cost = _tour_cost(candidate)
                    if cand_cost + 1e-4 < best_cost:
                        tour = candidate
                        best_cost = cand_cost
                        improved = True

        # Annotate per-leg distances
        prev_key = "START"
        for o in tour:
            o.planned_distance_m = round(_dist(prev_key, str(o.pad_id)), 2)
            prev_key = str(o.pad_id)

        self._orders = done_or_active + tour + unmapped
        return [o.pad_id for o in tour + unmapped], round(best_cost, 2)

    def start_next_order(self) -> Optional[DeliveryOrder]:
        """Mark the next PENDING order as IN_TRANSIT and return it."""
        for idx, order in enumerate(self._orders):
            if order.status == DeliveryStatus.PENDING:
                order.status = DeliveryStatus.IN_TRANSIT
                self._active_idx = idx
                return order
        self._active_idx = None
        return None

    def mark_dropping(self) -> None:
        order = self.current_order()
        if order is not None and order.status == DeliveryStatus.IN_TRANSIT:
            order.status = DeliveryStatus.DROPPING

    def mark_delivered(self, err_xy_m: float) -> Optional[DeliveryOrder]:
        order = self.current_order()
        if order is not None:
            order.status = DeliveryStatus.DELIVERED
            order.err_xy_m = round(float(err_xy_m), 4)
            self._active_idx = None
        return order

    def mark_aborted(self, reason: str) -> Optional[DeliveryOrder]:
        order = self.current_order()
        if order is not None:
            order.status = DeliveryStatus.ABORTED
            order.abort_reason = reason
            self._active_idx = None
        return order

    def abort_all_pending(self, reason: str) -> int:
        """Abort current and all remaining PENDING orders (e.g., on low-battery RTL)."""
        count = 0
        for order in self._orders:
            if order.status in (DeliveryStatus.PENDING, DeliveryStatus.IN_TRANSIT, DeliveryStatus.DROPPING):
                order.status = DeliveryStatus.ABORTED
                order.abort_reason = reason
                count += 1
        self._active_idx = None
        return count

    def summary_dict(self) -> dict:
        delivered = sum(1 for o in self._orders if o.status == DeliveryStatus.DELIVERED)
        aborted = sum(1 for o in self._orders if o.status == DeliveryStatus.ABORTED)
        pending = sum(1 for o in self._orders if o.status == DeliveryStatus.PENDING)
        active = self.current_order()
        return {
            "delivery_mode": self.delivery_mode,
            "active_order": active.to_dict() if active else None,
            "counts": {
                "total": len(self._orders),
                "delivered": delivered,
                "aborted": aborted,
                "pending": pending,
            },
            "orders": [o.to_dict() for o in self._orders],
        }
