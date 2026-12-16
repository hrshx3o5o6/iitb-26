"""ROS-free frontier detection, clustering and goal scoring on an occupancy grid.

Grid convention follows nav_msgs/OccupancyGrid: row-major, row = y index,
-1 unknown, 0..100 occupancy probability. Origin yaw is assumed 0
(true for SLAM Toolbox maps); callers must reject rotated origins.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence, Tuple

import cv2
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
    # A frontier whose unknown area behind it is smaller than this is ignored: neither the robot nor a person can
    # be in it (0.5 m2 is also the smallest unseen patch the camera planner cares about).
    min_unknown_area_m2: float = 0.5


@dataclass
class Frontier:
    cells: List[Tuple[int, int]]  # (row, col)
    goal_rc: Tuple[int, int]
    goal_xy: Tuple[float, float]
    size: int
    utility: float = 0.0
    notes: List[str] = field(default_factory=list)
    blocked: bool = False
    dist: float = 0.0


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
    """Goals that failed. The nth failure within ``separation_m`` blocks for ``duration_sec * 2**(n-1)``."""

    def __init__(self, separation_m: float, duration_sec: float, max_duration_sec: float = 240.0) -> None:
        self.separation_m = separation_m
        self.duration_sec = duration_sec
        self.max_duration_sec = max_duration_sec
        self._entries: List[Tuple[float, float, float]] = []
        self._failures: List[Tuple[float, float]] = []
        self._arrivals: List[Tuple[float, float]] = []

    def _near(self, x: float, y: float, pts) -> int:
        return sum(1 for p in pts if math.hypot(x - p[0], y - p[1]) < self.separation_m)

    def add(self, x: float, y: float, now: float) -> None:
        n = self._near(x, y, self._failures) + 1
        self._failures.append((x, y))
        self._entries.append((x, y, now + min(self.max_duration_sec, self.duration_sec * 2 ** (n - 1))))

    def failures(self, x: float, y: float) -> int:
        """Failures recorded near this point; they never expire."""
        return self._near(x, y, self._failures)

    def reached(self, x: float, y: float, now: float) -> bool:
        """Record an arrival. A repeat arrival means the frontier did not clear, which counts as a failure."""
        repeat = self._near(x, y, self._arrivals) > 0
        self._arrivals.append((x, y))
        if repeat:
            self.add(x, y, now)
        return repeat

    def forgive(self, x: float, y: float) -> None:
        """Forget every failure, cooldown and arrival near this point (a second chance)."""
        keep = lambda p: math.hypot(x - p[0], y - p[1]) >= self.separation_m  # noqa: E731
        self._failures = [p for p in self._failures if keep(p)]
        self._entries = [e for e in self._entries if keep(e)]
        self._arrivals = [p for p in self._arrivals if keep(p)]

    def blocked(self, x: float, y: float, now: float) -> bool:
        self._entries = [e for e in self._entries if e[2] > now]
        return any(math.hypot(x - ex, y - ey) < self.separation_m for ex, ey, _ in self._entries)


def find_frontiers(grid: np.ndarray, info: GridInfo, robot_xy: Tuple[float, float], cfg: FrontierConfig,
                   blacklist: Optional[Blacklist] = None, now: float = 0.0,
                   direction_penalty: Optional[Callable[[float, float], Tuple[float, str]]] = None,
                   focus: Optional[Tuple[float, float, float]] = None,
                   blocked: Sequence[Tuple[float, float, float]] = (),
                   skipped: Optional[dict] = None, far_free: Optional[np.ndarray] = None,
                   avoid: Optional[Blacklist] = None) -> List[Frontier]:
    """Return candidate frontiers sorted by descending utility.

    ``direction_penalty(x, y)`` optionally returns (penalty, note) for a goal;
    used to fold in the ML traversability classifier as a soft preference.
    ``focus`` = (x, y, radius) clips every frontier to that circle before its goal is chosen,
    so a long frontier that only partly enters the region still yields a goal inside it.
    ``blocked`` = (x, y, radius) regions where navigation recently failed: a goal within ``radius + clearance_m`` is
    sorted after every unblocked one and noted, never removed. A utility penalty would not work: utilities range
    from about 1 to over 60.
    ``avoid`` (optional): where goals already failed. A frontier's goal is the clearance cell nearest its centroid, but
    one with no failure near it is preferred, so a goal that cannot be reached (for example inside an obstacle that
    is not on the map yet) is not retried while the rest of the frontier is still untried.
    ``far_free`` (optional mask of mapped free floor the robot cannot reach yet) rescues a thin unknown band: a gap of
    unknown cells whose area is below ``min_unknown_area_m2`` still counts if it touches a far-floor patch that is
    itself that large, because crossing the band reaches a mapped place (a doorway between two mapped rooms).
    """
    radius_cells = max(1, int(math.ceil(cfg.clearance_m / info.resolution)))
    unknown_area = None
    if cfg.min_unknown_area_m2 > 0:
        _, ulabels, ustats, _ = cv2.connectedComponentsWithStats((grid == UNKNOWN).astype(np.uint8), connectivity=4)
        unknown_area = ustats[:, cv2.CC_STAT_AREA] * info.resolution ** 2
        touches_far = np.zeros(len(unknown_area), dtype=bool)
        if far_free is not None and far_free.any():
            _, flabels, fstats, _ = cv2.connectedComponentsWithStats(far_free.astype(np.uint8), connectivity=4)
            big = (fstats[:, cv2.CC_STAT_AREA] * info.resolution ** 2 >= cfg.min_unknown_area_m2)
            big[0] = False
            far_big = big[flabels]
            ul = np.where(grid == UNKNOWN, ulabels, 0)
            for sl_u, sl_f in (((slice(1, None), slice(None)), (slice(None, -1), slice(None))),
                               ((slice(None, -1), slice(None)), (slice(1, None), slice(None))),
                               ((slice(None), slice(1, None)), (slice(None), slice(None, -1))),
                               ((slice(None), slice(None, -1)), (slice(None), slice(1, None)))):
                hit = far_big[sl_f] & (ul[sl_u] > 0)
                touches_far[ul[sl_u][hit]] = True
    frontiers = []
    for comp in cluster_cells(frontier_mask(grid, cfg)):
        if focus is not None:
            comp = [rc for rc in comp
                    if math.hypot(*(a - b for a, b in zip(cell_to_world(info, *rc), focus[:2]))) <= focus[2]]
        if len(comp) < cfg.min_frontier_size:
            continue
        if unknown_area is not None:
            adjacent = set()
            for r, c in comp:
                for rr, cc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
                    if 0 <= rr < grid.shape[0] and 0 <= cc < grid.shape[1] and grid[rr, cc] == UNKNOWN:
                        adjacent.add(int(ulabels[rr, cc]))
            if (sum(unknown_area[l] for l in adjacent) < cfg.min_unknown_area_m2
                    and not any(touches_far[l] for l in adjacent)):
                if skipped is not None:
                    skipped["tiny"] = skipped.get("tiny", 0) + 1
                continue
        cr = sum(r for r, _ in comp) / len(comp)
        cc = sum(c for _, c in comp) / len(comp)
        ordered = sorted(comp, key=lambda rc: (rc[0] - cr) ** 2 + (rc[1] - cc) ** 2)
        goal = None
        for rc in ordered:
            if not has_clearance(grid, rc[0], rc[1], radius_cells, cfg.occupied_threshold):
                continue
            if goal is None:
                goal = rc
            if avoid is None or not avoid.failures(*cell_to_world(info, *goal)):
                break   # the nearest clearance cell has not failed
            if not avoid.failures(*cell_to_world(info, *rc)):
                goal = rc
                break
        if goal is None:
            continue
        gx, gy = cell_to_world(info, *goal)
        dist = math.hypot(gx - robot_xy[0], gy - robot_xy[1])
        if dist < cfg.min_goal_distance_m:
            continue
        if blacklist is not None and blacklist.blocked(gx, gy, now):
            continue
        size_m = len(comp) * info.resolution
        f = Frontier(comp, goal, (gx, gy), len(comp), dist=dist)
        f.utility = cfg.information_gain_weight * size_m - cfg.distance_weight * dist
        f.notes.append(f"size={size_m:.2f}m dist={dist:.2f}m")
        if direction_penalty is not None:
            penalty, note = direction_penalty(gx, gy)
            f.utility -= penalty
            if note:
                f.notes.append(note)
        if any(math.hypot(gx - bx, gy - by) <= br + cfg.clearance_m for bx, by, br in blocked):
            f.blocked = True
            f.notes.append("recently blocked")
        frontiers.append(f)
    # Worthwhile frontiers by utility. The leftovers (negative utility: small and far) nearest first, so the robot
    # sweeps them instead of zigzagging across the building.
    frontiers.sort(key=lambda f: (f.blocked, f.utility < 0, f.dist if f.utility < 0 else -f.utility))
    return frontiers
