"""Map-based obstacle avoidance: A* global path planner + APF local repulsion."""

from dataclasses import dataclass
import heapq
import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple


@dataclass
class Obstacle:
    """Cylindrical obstacle in PX4 Local NED frame (x=North, y=East)."""

    name: str
    ned_x: float
    ned_y: float
    radius_m: float
    height_m: float = 5.0


class ObstacleAvoidancePlanner:
    """Plans collision-free 2D NED paths with A* + line-of-sight smoothing + APF safety shield."""

    def __init__(
        self,
        obstacles: Optional[List[Obstacle]] = None,
        arena_bounds: Tuple[float, float, float, float] = (-1.0, 15.0, -1.0, 15.0),
        safety_margin_m: float = 0.95,
        grid_resolution_m: float = 0.25,
        apf_influence_m: float = 0.65,
        apf_gain: float = 0.45,
    ) -> None:
        self.obstacles: List[Obstacle] = list(obstacles or [])
        self.x_min, self.x_max, self.y_min, self.y_max = arena_bounds
        self.safety_margin = max(0.3, float(safety_margin_m))
        self.res = max(0.1, float(grid_resolution_m))
        self.apf_influence = max(0.2, float(apf_influence_m))
        self.apf_gain = max(0.0, float(apf_gain))

    @classmethod
    def from_layout_file(
        cls,
        layout_path: str,
        safety_margin_m: float = 0.95,
        grid_resolution_m: float = 0.25,
    ) -> "ObstacleAvoidancePlanner":
        """Load obstacles and arena bounds from arena_layout.json."""
        path = Path(layout_path)
        if not path.is_file():
            return cls(obstacles=[], safety_margin_m=safety_margin_m, grid_resolution_m=grid_resolution_m)

        data = json.loads(path.read_text(encoding="utf-8"))
        arena_size = float(data.get("arena_size_m", 14.0))
        bounds = (-1.0, arena_size + 1.0, -1.0, arena_size + 1.0)
        obstacles = [
            Obstacle(
                name=str(item.get("name", f"obs_{i}")),
                ned_x=float(item["ned_x"]),
                ned_y=float(item["ned_y"]),
                radius_m=float(item["radius_m"]),
                height_m=float(item.get("height_m", 5.0)),
            )
            for i, item in enumerate(data.get("obstacles", []), start=1)
        ]
        return cls(
            obstacles=obstacles,
            arena_bounds=bounds,
            safety_margin_m=safety_margin_m,
            grid_resolution_m=grid_resolution_m,
        )

    def _active_obstacles(self, altitude_m: Optional[float] = None) -> List[Obstacle]:
        if altitude_m is None:
            return self.obstacles
        return [o for o in self.obstacles if altitude_m < o.height_m + 0.5]

    def is_point_blocked(
        self, x: float, y: float, margin: Optional[float] = None, altitude_m: Optional[float] = None
    ) -> bool:
        m = self.safety_margin if margin is None else margin
        for obs in self._active_obstacles(altitude_m):
            if math.hypot(x - obs.ned_x, y - obs.ned_y) < (obs.radius_m + m):
                return True
        return False

    def is_segment_clear(
        self,
        p1: Tuple[float, float],
        p2: Tuple[float, float],
        margin: Optional[float] = None,
        altitude_m: Optional[float] = None,
    ) -> bool:
        """Exact point-to-segment distance check against all inflated circular obstacles."""
        m = self.safety_margin if margin is None else margin
        x1, y1 = p1
        x2, y2 = p2
        dx, dy = x2 - x1, y2 - y1
        seg_len_sq = dx * dx + dy * dy

        for obs in self._active_obstacles(altitude_m):
            inflate_r = obs.radius_m + m
            if seg_len_sq < 1e-9:
                dist = math.hypot(obs.ned_x - x1, obs.ned_y - y1)
            else:
                t = max(0.0, min(1.0, ((obs.ned_x - x1) * dx + (obs.ned_y - y1) * dy) / seg_len_sq))
                cx = x1 + t * dx
                cy = y1 + t * dy
                dist = math.hypot(obs.ned_x - cx, obs.ned_y - cy)
            if dist < inflate_r:
                return False
        return True

    def push_outside_obstacles(
        self, pt: Tuple[float, float], altitude_m: Optional[float] = None
    ) -> Tuple[float, float]:
        """If a waypoint falls inside an inflated obstacle, nudge it just outside."""
        x, y = pt
        for obs in self._active_obstacles(altitude_m):
            inflate_r = obs.radius_m + self.safety_margin + 0.15
            dx, dy = x - obs.ned_x, y - obs.ned_y
            dist = math.hypot(dx, dy)
            if dist < inflate_r:
                if dist < 1e-6:
                    dx, dy, dist = 1.0, 0.0, 1.0
                x = obs.ned_x + dx * (inflate_r / dist)
                y = obs.ned_y + dy * (inflate_r / dist)
        return (x, y)

    def _world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        gx = int(round((x - self.x_min) / self.res))
        gy = int(round((y - self.y_min) / self.res))
        return gx, gy

    def _grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        return (self.x_min + gx * self.res, self.y_min + gy * self.res)

    def plan_path(
        self,
        start: Tuple[float, float],
        goal: Tuple[float, float],
        altitude_m: Optional[float] = None,
    ) -> List[Tuple[float, float]]:
        """Plan a collision-free path from start to goal (returns list of NED waypoints)."""
        safe_goal = self.push_outside_obstacles(goal, altitude_m=altitude_m)
        if not self._active_obstacles(altitude_m) or self.is_segment_clear(
            start, safe_goal, altitude_m=altitude_m
        ):
            return [safe_goal]

        nx = int(math.ceil((self.x_max - self.x_min) / self.res)) + 1
        ny = int(math.ceil((self.y_max - self.y_min) / self.res)) + 1

        safe_start = self.push_outside_obstacles(start, altitude_m=altitude_m)
        s_cell = self._world_to_grid(*safe_start)
        g_cell = self._world_to_grid(*safe_goal)
        s_cell = (max(0, min(nx - 1, s_cell[0])), max(0, min(ny - 1, s_cell[1])))
        g_cell = (max(0, min(nx - 1, g_cell[0])), max(0, min(ny - 1, g_cell[1])))

        # 8-connected A*
        neighbors = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142),
        ]
        open_heap: List[Tuple[float, Tuple[int, int]]] = [(0.0, s_cell)]
        came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
        g_score: Dict[Tuple[int, int], float] = {s_cell: 0.0}
        blocked_cache: Dict[Tuple[int, int], bool] = {}

        def _blocked(cell: Tuple[int, int]) -> bool:
            if cell == s_cell or cell == g_cell:
                return False
            if cell not in blocked_cache:
                wx, wy = self._grid_to_world(*cell)
                blocked_cache[cell] = self.is_point_blocked(wx, wy, altitude_m=altitude_m)
            return blocked_cache[cell]

        found = False
        while open_heap:
            _, current = heapq.heappop(open_heap)
            if current == g_cell:
                found = True
                break
            cx, cy = current
            cur_g = g_score[current]
            for dx, dy, step_cost in neighbors:
                nc = (cx + dx, cy + dy)
                if not (0 <= nc[0] < nx and 0 <= nc[1] < ny):
                    continue
                if _blocked(nc):
                    continue
                tentative_g = cur_g + step_cost
                if tentative_g < g_score.get(nc, float("inf")):
                    came_from[nc] = current
                    g_score[nc] = tentative_g
                    h = math.hypot(g_cell[0] - nc[0], g_cell[1] - nc[1])
                    heapq.heappush(open_heap, (tentative_g + h, nc))

        if not found:
            return [safe_goal]

        # Reconstruct raw world path
        raw: List[Tuple[float, float]] = [safe_goal]
        cur = g_cell
        while cur in came_from:
            cur = came_from[cur]
            if cur != s_cell:
                raw.append(self._grid_to_world(*cur))
        raw.append(start)
        raw.reverse()

        # Line-of-sight string-pulling smoothing
        smoothed: List[Tuple[float, float]] = [raw[0]]
        idx = 0
        while idx < len(raw) - 1:
            farthest = idx + 1
            for j in range(len(raw) - 1, idx, -1):
                if self.is_segment_clear(raw[idx], raw[j], altitude_m=altitude_m):
                    farthest = j
                    break
            smoothed.append(raw[farthest])
            idx = farthest

        # Drop the starting point so caller receives only future waypoints
        return smoothed[1:] if len(smoothed) > 1 else [safe_goal]

    def apply_apf_shield(
        self,
        drone_xy: Tuple[float, float],
        carrot_xy: Tuple[float, float],
        altitude_m: Optional[float] = None,
    ) -> Tuple[float, float]:
        """Local Artificial Potential Field repulsion to keep carrot safely clear of obstacles."""
        cx, cy = carrot_xy
        rep_x, rep_y = 0.0, 0.0
        for obs in self._active_obstacles(altitude_m):
            dx = cx - obs.ned_x
            dy = cy - obs.ned_y
            dist = math.hypot(dx, dy)
            safe_r = obs.radius_m + self.safety_margin
            infl_r = safe_r + self.apf_influence
            if dist < infl_r:
                if dist < 1e-6:
                    dx = drone_xy[0] - obs.ned_x
                    dy = drone_xy[1] - obs.ned_y
                    dist = max(1e-6, math.hypot(dx, dy))
                ux, uy = dx / dist, dy / dist
                if dist < safe_r:
                    # Hard push to safe boundary
                    cx = obs.ned_x + ux * safe_r
                    cy = obs.ned_y + uy * safe_r
                else:
                    # Smooth quadratic APF repulsion in buffer zone
                    strength = self.apf_gain * ((infl_r - dist) / self.apf_influence) ** 2
                    rep_x += ux * strength
                    rep_y += uy * strength
        return (cx + rep_x, cy + rep_y)
