"""ROS-free room segmentation from a live occupancy grid.

A room is the free space around a seed (the landmark) that is separated from its neighbours by walls and
by doorways narrower than ``doorway_max_width_m``. Wider openings do not separate rooms: the result is then a
merged region or, if too large, a rejection (the caller falls back to a plain circle).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np


@dataclass
class RoomConfig:
    doorway_max_width_m: float = 1.35
    landmark_clear_m: float = 0.6
    wall_join_m: float = 0.35
    furniture_max_extent_m: float = 1.5
    grow_m: float = 1.0
    seed_snap_m: float = 0.75
    min_area_m2: float = 1.5
    max_area_m2: float = 60.0
    tolerance_m: float = 0.15
    free_threshold: int = 25
    occupied_threshold: int = 65


@dataclass
class RoomMask:
    resolution: float
    origin_x: float
    origin_y: float
    cells: np.ndarray  # bool [row, col]
    area_m2: float

    def contains(self, x: float, y: float) -> bool:
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        h, w = self.cells.shape
        return bool(0 <= row < h and 0 <= col < w and self.cells[row, col])


def _kernel(cells: int, shape=cv2.MORPH_RECT) -> np.ndarray:
    k = max(1, cells)
    return cv2.getStructuringElement(shape, (k, k))


def find_room(grid: np.ndarray, resolution: float, origin_x: float, origin_y: float, seed_xy: Tuple[float, float],
              cfg: Optional[RoomConfig] = None) -> Tuple[Optional[RoomMask], str]:
    cfg = cfg or RoomConfig()
    h, w = grid.shape
    res = resolution
    col = int(math.floor((seed_xy[0] - origin_x) / res))
    row = int(math.floor((seed_xy[1] - origin_y) / res))
    if not (0 <= row < h and 0 <= col < w):
        return None, "landmark is outside the map"

    # 1. walls: occupied cells, with gaps up to about wall_join_m closed (distant walls are dotted)
    occ = (grid >= cfg.occupied_threshold).astype(np.uint8)
    walls = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, _kernel(int(round(cfg.wall_join_m / res))))

    # 2. small components are furniture, not walls
    n, labels, stats, _ = cv2.connectedComponentsWithStats(walls, connectivity=8)
    limit = cfg.furniture_max_extent_m / res
    hull = np.zeros_like(walls)
    furniture = np.zeros(n, dtype=bool)
    for i in range(1, n):
        if max(stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]) < limit:
            furniture[i] = True
            pts = cv2.findNonZero((labels == i).astype(np.uint8))
            cv2.fillConvexPoly(hull, cv2.convexHull(pts), 1)
    walls = (walls.astype(bool) & ~furniture[labels])

    # 3. passable space: free (small unknown specks closed) plus furniture footprints, minus walls
    free = ((grid >= 0) & (grid <= cfg.free_threshold)).astype(np.uint8)
    free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, _kernel(5))
    passable = (free.astype(bool) | hull.astype(bool)) & ~walls
    if not passable.any():
        return None, "no mapped free space"

    # 4. walls within landmark_clear_m of the seed are ignored for distances only, so a landmark
    #    standing against a wall does not split its own room
    yy, xx = np.ogrid[:h, :w]
    near_seed = (yy - row) ** 2 + (xx - col) ** 2 <= (cfg.landmark_clear_m / res) ** 2
    dist_walls = walls & ~near_seed
    dist = cv2.distanceTransform((~dist_walls).astype(np.uint8), cv2.DIST_L2, 5) * res

    # 5. cores: passable cells farther than half a doorway from any wall; doorways cannot hold one
    core = passable & (dist > cfg.doorway_max_width_m / 2)
    n_core, core_lab = cv2.connectedComponents(core.astype(np.uint8), connectivity=8)
    if n_core <= 1:
        return None, "no room-sized open space near the landmark"

    # 6/7. the seed's core: reached from the seed through passable cells, not by straight line (which could
    #      cross a wall). The landmark's own body counts as passable for this walk.
    walk = passable | (walls & near_seed)
    walk[row, col] = True
    reached = np.zeros_like(walk)
    reached[row, col] = True
    step = np.ones((3, 3), np.uint8)
    label = 0
    for _ in range(int(math.ceil(cfg.seed_snap_m / res)) + 1):
        hit = core_lab[reached]
        hit = hit[hit > 0]
        if hit.size:
            label = int(np.bincount(hit).argmax())
            break
        reached = cv2.dilate(reached.astype(np.uint8), step).astype(bool) & walk
    if label == 0:
        return None, f"no room found within {cfg.seed_snap_m:.2f} m of the landmark"

    # grow every core together, one cell per step; the first to arrive keeps the cell. Two masks suffice.
    mine = core_lab == label
    others = (core_lab > 0) & ~mine
    for _ in range(int(round(cfg.grow_m / res))):
        grow_mine = cv2.dilate(mine.astype(np.uint8), step).astype(bool) & passable & ~mine & ~others
        grow_others = cv2.dilate(others.astype(np.uint8), step).astype(bool) & passable & ~mine & ~others
        mine = mine | (grow_mine & ~grow_others)
        others = others | grow_others
    area = float(mine.sum()) * res * res
    if not cfg.min_area_m2 <= area <= cfg.max_area_m2:
        return None, f"area {area:.1f} m2 outside {cfg.min_area_m2:.1f}-{cfg.max_area_m2:.1f} m2 (open or merged space)"

    # 9. allow for survivor position bias
    tol = int(round(cfg.tolerance_m / res))
    if tol > 0:
        mine = cv2.dilate(mine.astype(np.uint8), _kernel(2 * tol + 1, cv2.MORPH_ELLIPSE)).astype(bool)
    return RoomMask(res, origin_x, origin_y, mine, area), f"room of {area:.1f} m2"
