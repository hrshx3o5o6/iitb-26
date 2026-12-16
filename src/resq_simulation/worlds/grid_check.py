"""Geometry and reachability on a grid, for the random world generator (numpy and cv2 only).

Everything here is simulation-side tooling: no runtime node imports it.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import Iterable, Optional, Sequence, Tuple, Union

import cv2
import numpy as np


@dataclass(frozen=True)
class Rect:
    x: float
    y: float
    sx: float   # full size along the rectangle's own x axis
    sy: float   # full size along its own y axis
    yaw: float = 0.0


@dataclass(frozen=True)
class Disc:
    x: float
    y: float
    r: float


Shape = Union[Rect, Disc]


class Grid:
    """Cell centres on a regular grid. Row 0 is ymin, column 0 is xmin."""

    def __init__(self, xmin: float, ymin: float, xmax: float, ymax: float, res: float = 0.05):
        self.xmin, self.ymin, self.res = float(xmin), float(ymin), float(res)
        self.cols = int(math.ceil((xmax - xmin) / res))
        self.rows = int(math.ceil((ymax - ymin) / res))
        self.shape = (self.rows, self.cols)
        xs = self.xmin + (np.arange(self.cols) + 0.5) * res
        ys = self.ymin + (np.arange(self.rows) + 0.5) * res
        self.X, self.Y = np.meshgrid(xs, ys)

    def cell(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        col = int(math.floor((x - self.xmin) / self.res))
        row = int(math.floor((y - self.ymin) / self.res))
        if 0 <= row < self.rows and 0 <= col < self.cols:
            return row, col
        return None


def distance_to(shape: Shape, X: np.ndarray, Y: np.ndarray) -> np.ndarray:
    """Exact distance from each point to the shape's edge; 0 inside."""
    if isinstance(shape, Disc):
        return np.maximum(np.hypot(X - shape.x, Y - shape.y) - shape.r, 0.0)
    c, s = math.cos(shape.yaw), math.sin(shape.yaw)
    dx, dy = X - shape.x, Y - shape.y
    lx = np.abs(c * dx + s * dy) - shape.sx / 2.0
    ly = np.abs(-s * dx + c * dy) - shape.sy / 2.0
    return np.hypot(np.maximum(lx, 0.0), np.maximum(ly, 0.0))


def free_mask(grid: Grid, shapes: Iterable[Shape], inflate: float) -> np.ndarray:
    """True where the distance to every shape is greater than ``inflate``."""
    mask = np.ones(grid.shape, dtype=bool)
    for shape in shapes:
        if isinstance(shape, Disc):
            reach = shape.r + inflate
            x0, x1, y0, y1 = shape.x - reach, shape.x + reach, shape.y - reach, shape.y + reach
        else:
            reach = 0.5 * math.hypot(shape.sx, shape.sy) + inflate
            x0, x1, y0, y1 = shape.x - reach, shape.x + reach, shape.y - reach, shape.y + reach
        c0 = max(int(math.floor((x0 - grid.xmin) / grid.res)) - 1, 0)
        c1 = min(int(math.ceil((x1 - grid.xmin) / grid.res)) + 1, grid.cols)
        r0 = max(int(math.floor((y0 - grid.ymin) / grid.res)) - 1, 0)
        r1 = min(int(math.ceil((y1 - grid.ymin) / grid.res)) + 1, grid.rows)
        if c0 >= c1 or r0 >= r1:
            continue
        d = distance_to(shape, grid.X[r0:r1, c0:c1], grid.Y[r0:r1, c0:c1])
        mask[r0:r1, c0:c1] &= d > inflate
    return mask


def component(grid: Grid, mask: np.ndarray, xy: Tuple[float, float]) -> np.ndarray:
    """Cells 4-connected to ``xy`` inside ``mask``; all False if ``xy`` is not free."""
    out = np.zeros(grid.shape, dtype=bool)
    cell = grid.cell(*xy)
    if cell is None or not mask[cell]:
        return out
    _, labels = cv2.connectedComponents(mask.astype(np.uint8), connectivity=4)
    return labels == labels[cell]


_NEIGHBOURS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def geodesic(grid: Grid, mask: np.ndarray, xy: Tuple[float, float]) -> Tuple[np.ndarray, np.ndarray]:
    """8-connected Dijkstra from ``xy``: distance in metres (inf where unreachable) and predecessor flat index (-1)."""
    rows, cols = grid.shape
    dist = np.full(rows * cols, np.inf)
    pred = np.full(rows * cols, -1, dtype=np.int64)
    cell = grid.cell(*xy)
    if cell is None or not mask[cell]:
        return dist.reshape(grid.shape), pred.reshape(grid.shape)
    flat_mask = mask.ravel()
    d = dist.tolist()
    p = pred.tolist()
    m = flat_mask.tolist()
    start = cell[0] * cols + cell[1]
    d[start] = 0.0
    heap = [(0.0, start)]
    steps = [(dr * cols + dc, dr, dc, grid.res * (math.sqrt(2.0) if dr and dc else 1.0)) for dr, dc in _NEIGHBOURS]
    while heap:
        dcur, idx = heapq.heappop(heap)
        if dcur > d[idx]:
            continue
        r, c = divmod(idx, cols)
        for off, dr, dc, w in steps:
            nr, nc = r + dr, c + dc
            if nr < 0 or nr >= rows or nc < 0 or nc >= cols:
                continue
            nidx = idx + off
            if not m[nidx]:
                continue
            if dr and dc and not (m[idx + dr * cols] and m[idx + dc]):
                continue  # no corner cutting
            nd = dcur + w
            if nd < d[nidx]:
                d[nidx] = nd
                p[nidx] = idx
                heapq.heappush(heap, (nd, nidx))
    return np.array(d).reshape(grid.shape), np.array(p, dtype=np.int64).reshape(grid.shape)


def line_clear(shapes: Sequence[Shape], a: Tuple[float, float], b: Tuple[float, float]) -> bool:
    """True if no sample (every 0.05 m) of the segment a-b lies inside any shape."""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(int(math.ceil(length / 0.05)), 1)
    t = np.linspace(0.0, 1.0, n + 1)
    X = a[0] + (b[0] - a[0]) * t
    Y = a[1] + (b[1] - a[1]) * t
    for shape in shapes:
        if np.any(distance_to(shape, X, Y) <= 0.0):
            return False
    return True


def ring_points(centre: Tuple[float, float], radius: float, n: int = 16):
    return [(centre[0] + radius * math.cos(2 * math.pi * k / n), centre[1] + radius * math.sin(2 * math.pi * k / n))
            for k in range(n)]


def ring_ok(grid: Grid, reach: np.ndarray, shapes: Sequence[Shape], centre: Tuple[float, float], radius: float,
            n: int = 16):
    """Per bearing: the ring point if it is in a reachable cell and has a clear line to ``centre``, else None."""
    out = []
    for pt in ring_points(centre, radius, n):
        cell = grid.cell(*pt)
        out.append(pt if cell is not None and reach[cell] and line_clear(shapes, pt, centre) else None)
    return out


def ring_hits(grid: Grid, reach: np.ndarray, shapes: Sequence[Shape], centre: Tuple[float, float], radius: float,
              n: int = 16) -> int:
    """Number of bearings on the ring that are reachable and have a clear line to ``centre``.

    ``shapes`` are the obstacles for the line test; leave out the object at ``centre`` itself.
    """
    return sum(pt is not None for pt in ring_ok(grid, reach, shapes, centre, radius, n))
