"""ROS-free region and camera-coverage lookups for the mission logic."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

SEEN = 100
UNSEEN_VALUES = (0, 1, 2)
OPEN_VALUES = (0, 2, 50)
FRONTIER = 50
UNMAPPED = 3


@dataclass
class RegionMask:
    resolution: float
    origin_x: float
    origin_y: float
    cells: np.ndarray  # bool [row, col]

    def _index(self, x, y):
        col = np.floor((np.asarray(x) - self.origin_x) / self.resolution).astype(np.int64)
        row = np.floor((np.asarray(y) - self.origin_y) / self.resolution).astype(np.int64)
        return row, col

    def contains(self, x: float, y: float) -> bool:
        row, col = self._index(x, y)
        h, w = self.cells.shape
        return bool(0 <= row < h and 0 <= col < w and self.cells[row, col])

    def lookup(self, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
        """Membership of the grid spanned by xs (columns) and ys (rows): bool [len(ys), len(xs)]."""
        rows, _ = self._index(np.zeros_like(ys), ys)
        _, cols = self._index(xs, np.zeros_like(xs))
        h, w = self.cells.shape
        ok_r, ok_c = (rows >= 0) & (rows < h), (cols >= 0) & (cols < w)
        got = self.cells[np.ix_(np.clip(rows, 0, h - 1), np.clip(cols, 0, w - 1))]
        return got & ok_r[:, None] & ok_c[None, :]


@dataclass
class CoverageStats:
    seen_m2: float
    unseen_m2: float
    open_m2: float
    frontier_m2: float = 0.0
    unmapped_m2: float = 0.0

    @property
    def seen_fraction(self) -> float:
        """Seen share of everything not known to be occupied or unreachable. Unmapped area counts against it."""
        total = self.seen_m2 + self.unseen_m2 + self.unmapped_m2
        return self.seen_m2 / total if total > 0 else 0.0


class CoverageView:
    """The explorer's coverage grid (values documented in docs/interfaces.md)."""

    def __init__(self, grid: np.ndarray, resolution: float, origin_x: float, origin_y: float) -> None:
        self.grid = grid
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y

    def stats(self, region: Optional[RegionMask] = None) -> CoverageStats:
        g = self.grid
        if region is not None:
            h, w = g.shape
            xs = self.origin_x + (np.arange(w) + 0.5) * self.resolution
            ys = self.origin_y + (np.arange(h) + 0.5) * self.resolution
            g = np.where(region.lookup(xs, ys), g, -1)
        a = self.resolution ** 2
        return CoverageStats(float((g == SEEN).sum()) * a, float(np.isin(g, UNSEEN_VALUES).sum()) * a,
                             float(np.isin(g, OPEN_VALUES).sum()) * a, float((g == FRONTIER).sum()) * a,
                             float((g == UNMAPPED).sum()) * a)
