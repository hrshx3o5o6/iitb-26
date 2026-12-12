"""ROS-free frontier detection, clustering and goal scoring on an occupancy grid.

Grid convention follows nav_msgs/OccupancyGrid: row-major, row = y index,
-1 unknown, 0..100 occupancy probability. Origin yaw is assumed 0
(true for SLAM Toolbox maps); callers must reject rotated origins.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Tuple

import numpy as np

UNKNOWN = -1


@dataclass
class GridInfo:
    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int


@dataclass
class FrontierConfig:
    free_threshold: int = 25
    occupied_threshold: int = 65
    min_frontier_size: int = 5
    clearance_m: float = 0.35
    min_goal_distance_m: float = 0.5
    information_gain_weight: float = 1.0
    distance_weight: float = 0.5
    min_goal_separation_m: float = 0.8
    goal_blacklist_sec: float = 30.0


@dataclass
class Frontier:
    cells: List[Tuple[int, int]]  # (row, col)
    goal_rc: Tuple[int, int]
    goal_xy: Tuple[float, float]
    size: int
    utility: float = 0.0
    notes: List[str] = field(default_factory=list)


def cell_to_world(info: GridInfo, row: int, col: int) -> Tuple[float, float]:
    return (info.origin_x + (col + 0.5) * info.resolution,
            info.origin_y + (row + 0.5) * info.resolution)


def world_to_cell(info: GridInfo, x: float, y: float) -> Optional[Tuple[int, int]]:
    col = int(math.floor((x - info.origin_x) / info.resolution))
    row = int(math.floor((y - info.origin_y) / info.resolution))
    if 0 <= row < info.height and 0 <= col < info.width:
        return row, col
    return None


def frontier_mask(grid: np.ndarray, cfg: FrontierConfig) -> np.ndarray:
    free = (grid >= 0) & (grid <= cfg.free_threshold)
    unknown = grid == UNKNOWN
    padded = np.pad(unknown, 1, constant_values=False)
    near_unknown = (padded[:-2, 1:-1] | padded[2:, 1:-1] | padded[1:-1, :-2] | padded[1:-1, 2:])
    return free & near_unknown


def cluster_cells(mask: np.ndarray) -> List[List[Tuple[int, int]]]:
    """8-connected components of True cells."""
    seen = np.zeros_like(mask, dtype=bool)
    rows, cols = mask.shape
    clusters = []
    for r0, c0 in zip(*np.nonzero(mask)):
        if seen[r0, c0]:
            continue
        comp, queue = [], deque([(int(r0), int(c0))])
        seen[r0, c0] = True
        while queue:
            r, c = queue.popleft()
            comp.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < rows and 0 <= cc < cols and mask[rr, cc] and not seen[rr, cc]:
                        seen[rr, cc] = True
                        queue.append((rr, cc))
        clusters.append(comp)
    return clusters


def has_clearance(grid: np.ndarray, row: int, col: int, radius_cells: int, occupied_threshold: int) -> bool:
    r0, r1 = max(0, row - radius_cells), min(grid.shape[0], row + radius_cells + 1)
    c0, c1 = max(0, col - radius_cells), min(grid.shape[1], col + radius_cells + 1)
    window = grid[r0:r1, c0:c1]
    rr, cc = np.ogrid[r0:r1, c0:c1]
    disk = (rr - row) ** 2 + (cc - col) ** 2 <= radius_cells ** 2
    return not np.any((window >= occupied_threshold) & disk)


class Blacklist:
    def __init__(self, separation_m: float, duration_sec: float) -> None:
        self.separation_m = separation_m
        self.duration_sec = duration_sec
        self._entries: List[Tuple[float, float, float]] = []

    def add(self, x: float, y: float, now: float) -> None:
        self._entries.append((x, y, now + self.duration_sec))

    def blocked(self, x: float, y: float, now: float) -> bool:
        self._entries = [e for e in self._entries if e[2] > now]
        return any(math.hypot(x - ex, y - ey) < self.separation_m for ex, ey, _ in self._entries)


def find_frontiers(grid: np.ndarray, info: GridInfo, robot_xy: Tuple[float, float], cfg: FrontierConfig,
                   blacklist: Optional[Blacklist] = None, now: float = 0.0,
                   direction_penalty: Optional[Callable[[float, float], Tuple[float, str]]] = None,
                   focus: Optional[Tuple[float, float, float]] = None) -> List[Frontier]:
    """Return candidate frontiers sorted by descending utility.

    ``direction_penalty(x, y)`` optionally returns (penalty, note) for a goal;
    used to fold in the ML traversability classifier as a soft preference.
    ``focus`` = (x, y, radius) clips every frontier to that circle before its goal is chosen,
    so a long frontier that only partly enters the region still yields a goal inside it.
    """
    radius_cells = max(1, int(math.ceil(cfg.clearance_m / info.resolution)))
    frontiers = []
    for comp in cluster_cells(frontier_mask(grid, cfg)):
        if focus is not None:
            comp = [rc for rc in comp
                    if math.hypot(*(a - b for a, b in zip(cell_to_world(info, *rc), focus[:2]))) <= focus[2]]
        if len(comp) < cfg.min_frontier_size:
            continue
        cr = sum(r for r, _ in comp) / len(comp)
        cc = sum(c for _, c in comp) / len(comp)
        ordered = sorted(comp, key=lambda rc: (rc[0] - cr) ** 2 + (rc[1] - cc) ** 2)
        goal = next((rc for rc in ordered if has_clearance(grid, rc[0], rc[1], radius_cells,
                                                           cfg.occupied_threshold)), None)
        if goal is None:
            continue
        gx, gy = cell_to_world(info, *goal)
        dist = math.hypot(gx - robot_xy[0], gy - robot_xy[1])
        if dist < cfg.min_goal_distance_m:
            continue
        if blacklist is not None and blacklist.blocked(gx, gy, now):
            continue
        size_m = len(comp) * info.resolution
        f = Frontier(comp, goal, (gx, gy), len(comp))
        f.utility = cfg.information_gain_weight * size_m - cfg.distance_weight * dist
        f.notes.append(f"size={size_m:.2f}m dist={dist:.2f}m")
        if direction_penalty is not None:
            penalty, note = direction_penalty(gx, gy)
            f.utility -= penalty
            if note:
                f.notes.append(note)
        frontiers.append(f)
    frontiers.sort(key=lambda f: -f.utility)
    return frontiers
