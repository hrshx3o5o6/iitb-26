"""ROS-free camera coverage: which reachable cells has the camera looked at, and where to look next.

The LiDAR map says where walls are; it does not say that the camera pointed at a room. Perception reports each
processed frame as a camera pose. This module turns those poses into a ``seen`` lattice, classifies the live
occupancy grid against it, and plans a bounded number of viewpoints that look at unseen patches.

``seen`` and ``attempts`` live in a fixed, world-aligned lattice around the start pose, so SLAM moving the map
origin does not move them. Grid convention follows ``frontier.py`` (row = y index, -1 unknown).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .frontier import Blacklist, GridInfo

XY = Tuple[float, float]
Scope = Tuple[float, float, float]

SEEN, UNSEEN, SLIVER, GIVEN_UP, FRONTIER, UNMAPPED, OTHER = 100, 0, 1, 2, 50, 3, -1


@dataclass
class CoverageConfig:
    resolution_m: float = 0.1
    half_extent_m: float = 40.0
    free_threshold: int = 25
    occupied_threshold: int = 65
    hfov_rad: float = 1.2
    edge_margin_rad: float = 0.05
    person_range_m: float = 5.0
    ray_step_m: float = 0.05
    max_unknown_run: int = 3
    recent_view_sec: float = 6.0
    min_unseen_area_m2: float = 0.5
    min_unseen_width_m: float = 0.3
    robot_clearance_m: float = 0.25
    reach_margin_m: float = 0.45
    view_clearance_m: float = 0.35
    view_spacing_m: float = 0.5
    max_patches: int = 3
    candidates_per_patch: int = 30
    min_view_gain_m2: float = 0.3
    max_view_attempts: int = 3


@dataclass
class ViewGoal:
    x: float
    y: float
    yaw: float
    gain_m2: float
    cells: Tuple[np.ndarray, np.ndarray]  # predicted lattice cells (row, col)


@dataclass
class _Result:
    out: np.ndarray
    info: GridInfo
    labels: np.ndarray
    comp: np.ndarray
    dist: np.ndarray


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class CameraCoverage:
    def __init__(self, cfg: Optional[CoverageConfig] = None, centre_xy: XY = (0.0, 0.0)) -> None:
        self.cfg = cfg or CoverageConfig()
        self.n = int(round(2 * self.cfg.half_extent_m / self.cfg.resolution_m))
        self._ox = centre_xy[0] - self.cfg.half_extent_m
        self._oy = centre_xy[1] - self.cfg.half_extent_m
        self.seen = np.zeros((self.n, self.n), dtype=bool)
        self.attempts = np.zeros((self.n, self.n), dtype=np.uint8)
        self.views = 0
        self.last_view_stamp = -math.inf
        self._recent: List[Tuple[float, float, float, float]] = []
        self._last: Optional[_Result] = None

    # ---------------- lattice ----------------
    def _lat(self, x, y):
        res = self.cfg.resolution_m
        col = np.floor((np.asarray(x) - self._ox) / res).astype(np.int64)
        row = np.floor((np.asarray(y) - self._oy) / res).astype(np.int64)
        ok = (row >= 0) & (row < self.n) & (col >= 0) & (col < self.n)
        return row, col, ok

    def seen_at(self, x: float, y: float) -> bool:
        r, c, ok = self._lat(np.array([x]), np.array([y]))
        return bool(ok[0] and self.seen[r[0], c[0]])

    def _project(self, info: GridInfo):
        """Lattice values looked up for every cell of a grid (axis-aligned, so rows and columns separate)."""
        ys = info.origin_y + (np.arange(info.height) + 0.5) * info.resolution
        xs = info.origin_x + (np.arange(info.width) + 0.5) * info.resolution
        r, _, okr = self._lat(np.zeros_like(ys) + self._ox, ys)
        _, c, okc = self._lat(xs, np.zeros_like(xs) + self._oy)
        rr, cc = np.clip(r, 0, self.n - 1), np.clip(c, 0, self.n - 1)
        ok = okr[:, None] & okc[None, :]
        seen = self.seen[np.ix_(rr, cc)] & ok
        att = np.where(ok, self.attempts[np.ix_(rr, cc)], 0)
        return seen, att

    # ---------------- ray casting ----------------
    def _march(self, grid: np.ndarray, info: GridInfo, x: float, y: float, angles: np.ndarray, rng: float,
               fine: bool = False):
        """Samples along rays. Returns sample coordinates, free-and-visible mask and the visible length per ray.

        ``fine`` samples at most half a map cell apart, so a one-cell wall that is not axis-aligned cannot be stepped over."""
        cfg = self.cfg
        step = min(cfg.ray_step_m, 0.5 * info.resolution) if fine else cfg.ray_step_m
        run_limit = int(math.ceil(cfg.max_unknown_run * cfg.ray_step_m / step - 1e-9))
        d = np.arange(1, int(round(rng / step)) + 1) * step
        px = x + np.cos(angles)[:, None] * d[None, :]
        py = y + np.sin(angles)[:, None] * d[None, :]
        col = np.floor((px - info.origin_x) / info.resolution).astype(np.int64)
        row = np.floor((py - info.origin_y) / info.resolution).astype(np.int64)
        inb = (row >= 0) & (row < info.height) & (col >= 0) & (col < info.width)
        vals = np.full(px.shape, -1, dtype=np.int16)
        vals[inb] = grid[row[inb], col[inb]]
        occ = vals >= cfg.occupied_threshold
        if fine:
            # A diagonal step between two diagonally touching wall cells passes through their shared corner.
            prow = np.concatenate([np.full((row.shape[0], 1), int(math.floor((y - info.origin_y) / info.resolution))),
                                   row[:, :-1]], axis=1)
            pcol = np.concatenate([np.full((col.shape[0], 1), int(math.floor((x - info.origin_x) / info.resolution))),
                                   col[:, :-1]], axis=1)

            def occupied_at(r, c):
                ok = (r >= 0) & (r < info.height) & (c >= 0) & (c < info.width)
                out = np.zeros(r.shape, dtype=bool)
                out[ok] = grid[r[ok], c[ok]] >= cfg.occupied_threshold
                return out
            diag = (prow != row) & (pcol != col)
            occ = occ | (diag & occupied_at(prow, col) & occupied_at(row, pcol))
        free = (vals >= 0) & (vals <= cfg.free_threshold)
        unk = ~free & ~occ
        idx = np.arange(d.size)[None, :]
        run = idx - np.maximum.accumulate(np.where(unk, -1, idx), axis=1)  # consecutive unknown samples
        stop = occ | (run >= run_limit)
        first = np.where(stop.any(axis=1), stop.argmax(axis=1), d.size)
        alive = idx < first[:, None]
        return px, py, free & alive, first * step

    def _half_fov(self) -> float:
        return (self.cfg.hfov_rad - 2 * self.cfg.edge_margin_rad) / 2

    def _mark(self, grid: np.ndarray, info: GridInfo, x: float, y: float, yaw: float) -> None:
        half = self._half_fov()
        n = int(math.ceil(2 * half / 0.02)) + 1
        px, py, vis, _ = self._march(grid, info, x, y, yaw + np.linspace(-half, half, n), self.cfg.person_range_m,
                                     fine=True)
        r, c, ok = self._lat(px[vis], py[vis])
        self.seen[r[ok], c[ok]] = True

    # ---------------- views ----------------
    def add_view(self, x: float, y: float, yaw: float, stamp: float, grid: Optional[np.ndarray] = None,
                 info: Optional[GridInfo] = None) -> None:
        self.views += 1
        self.last_view_stamp = max(self.last_view_stamp, stamp)
        self._recent = [v for v in self._recent if v[3] >= stamp - self.cfg.recent_view_sec]
        self._recent.append((x, y, yaw, stamp))
        if grid is not None and info is not None:
            self._mark(grid, info, x, y, yaw)

    def on_map(self, grid: np.ndarray, info: GridInfo, now: float) -> None:
        """The map lags the camera: cast recent views again on the newer map."""
        self._recent = [v for v in self._recent if now - v[3] <= self.cfg.recent_view_sec]
        for x, y, yaw, _ in self._recent:
            self._mark(grid, info, x, y, yaw)

    # ---------------- classification ----------------
    def _reachable(self, grid: np.ndarray, info: GridInfo, robot_xy: XY):
        cfg, res = self.cfg, info.resolution
        occ = grid >= cfg.occupied_threshold
        free = (grid >= 0) & (grid <= cfg.free_threshold)
        dist = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 3) * res
        nav = free & (dist >= cfg.robot_clearance_m)
        empty = np.zeros_like(free)
        col = int(math.floor((robot_xy[0] - info.origin_x) / res))
        row = int(math.floor((robot_xy[1] - info.origin_y) / res))
        if not (0 <= row < info.height and 0 <= col < info.width):
            return empty, empty, dist
        _, labels = cv2.connectedComponents(nav.astype(np.uint8), connectivity=8)
        lab = labels[row, col]
        if lab == 0:
            k = int(math.ceil(0.5 / res))
            r0, r1, c0, c1 = max(0, row - k), min(info.height, row + k + 1), max(0, col - k), min(info.width, col + k + 1)
            win = labels[r0:r1, c0:c1]
            rr, cc = np.nonzero(win)
            if rr.size == 0:
                return empty, empty, dist
            d2 = (rr + r0 - row) ** 2 + (cc + c0 - col) ** 2
            if d2.min() * res * res > 0.5 ** 2:
                return empty, empty, dist
            i = int(d2.argmin())
            lab = win[rr[i], cc[i]]
        comp = labels == lab
        near = cv2.distanceTransform((~comp).astype(np.uint8), cv2.DIST_L2, 3) * res
        return free & (near <= cfg.reach_margin_m), comp, dist

    def _classify(self, grid: np.ndarray, info: GridInfo, robot_xy: XY, frontiers: Sequence) -> _Result:
        cfg, res = self.cfg, info.resolution
        reach, comp, dist = self._reachable(grid, info, robot_xy)
        seen_g, att_g = self._project(info)
        unseen = reach & ~seen_g
        given = unseen & (att_g >= cfg.max_view_attempts)
        cand = unseen & ~given
        k = max(1, int(round(cfg.min_unseen_width_m / res)))
        opened = cv2.morphologyEx(cand.astype(np.uint8), cv2.MORPH_OPEN, np.ones((k, k), np.uint8))
        n, labels, stats, _ = cv2.connectedComponentsWithStats(opened, connectivity=8)
        worthy = np.zeros(n, dtype=bool)
        worthy[1:] = stats[1:, cv2.CC_STAT_AREA] * res * res >= cfg.min_unseen_area_m2
        labels = np.where(worthy[labels], labels, 0)
        out = np.full(grid.shape, OTHER, dtype=np.int8)
        out[grid < 0] = UNMAPPED
        out[unseen] = SLIVER
        out[given] = GIVEN_UP
        out[labels > 0] = UNSEEN
        out[reach & seen_g] = SEEN
        for f in frontiers:
            for r, c in f.cells:
                out[r, c] = FRONTIER
        return _Result(out, info, labels, comp, dist)

    def classify(self, grid: np.ndarray, info: GridInfo, robot_xy: XY, frontiers: Sequence):
        self._last = self._classify(grid, info, robot_xy, frontiers)
        return self._last.out, info

    @staticmethod
    def _in_scope(info: GridInfo, shape, scope: Optional[Scope]) -> np.ndarray:
        if scope is None:
            return np.ones(shape, dtype=bool)
        xs = info.origin_x + (np.arange(info.width) + 0.5) * info.resolution
        ys = info.origin_y + (np.arange(info.height) + 0.5) * info.resolution
        return (xs[None, :] - scope[0]) ** 2 + (ys[:, None] - scope[1]) ** 2 <= scope[2] ** 2

    def frontier_reach(self, grid: np.ndarray, info: GridInfo, robot_xy: XY):
        """Where a goal can be reached from the robot, for frontier selection: the navigable component at the robot
        grown through every cell that is not occupied (unmapped and half-observed cells included, because Nav2 plans
        through them) and not free-but-too-close-to-a-wall. A door seen at a grazing angle leaves unknown cells
        between its free strips; a pocket closed by occupied cells stays closed. Returns None with no navigable
        component at the robot (nothing can be judged). Otherwise (passable_reached, far_free), where far_free is
        navigable mapped floor outside the robot's own component (another room, seen but not yet connected)."""
        reach, comp, dist = self._reachable(grid, info, robot_xy)
        if not comp.any():
            return None
        cfg = self.cfg
        occ = grid >= cfg.occupied_threshold
        free = (grid >= 0) & (grid <= cfg.free_threshold)
        passable = (~occ & (~free | (dist >= cfg.robot_clearance_m))) | comp
        _, labels = cv2.connectedComponents(passable.astype(np.uint8), connectivity=4)
        ids = np.unique(labels[comp])
        return np.isin(labels, ids[ids > 0]), free & (dist >= cfg.robot_clearance_m) & ~comp

    def reachable_goals(self, grid: np.ndarray, info: GridInfo, robot_xy: XY, frontiers: Sequence, ctx=None):
        """Split frontiers into (reachable, unreachable) by ``frontier_reach``. With no component at the robot
        nothing can be judged: all kept. ``ctx`` is a ``frontier_reach`` result computed by the caller."""
        ctx = self.frontier_reach(grid, info, robot_xy) if ctx is None else ctx
        if ctx is None:
            return list(frontiers), []
        reached = ctx[0]
        kept, dropped = [], []
        for f in frontiers:
            (kept if reached[f.goal_rc] else dropped).append(f)
        return kept, dropped

    def summarize(self, grid: np.ndarray, info: GridInfo, robot_xy: XY, scope: Optional[Scope]) -> Tuple[str, bool]:
        """(text, known) for the explorer's completion detail. Unknown if there are no views or nothing is reachable."""
        if self.views == 0:
            return "camera coverage unknown", False
        self._last = self._classify(grid, info, robot_xy, ())
        seen, unseen, _ = self.stats(scope)
        if not self._last.comp.any():
            return "camera coverage unknown (no reachable space near the robot)", False
        if seen + unseen <= 0:
            return "no reachable space in the focus region", True
        return f"camera saw {100.0 * seen / (seen + unseen):.0f}% of reachable space, {unseen:.1f} m2 unseen", True

    def stats(self, scope: Optional[Scope] = None) -> Tuple[float, float, float]:
        """(seen, unseen, open) in m2 from the last classify result."""
        if self._last is None:
            return 0.0, 0.0, 0.0
        out, info = self._last.out, self._last.info
        out = out[self._in_scope(info, out.shape, scope)] if scope is not None else out
        a = info.resolution ** 2
        count = lambda *vals: float(np.isin(out, vals).sum()) * a  # noqa: E731
        return count(SEEN), count(UNSEEN, SLIVER, GIVEN_UP), count(UNSEEN, GIVEN_UP, FRONTIER)

    # ---------------- view planning ----------------
    def plan_view(self, grid: np.ndarray, info: GridInfo, robot_xy: XY, scope: Optional[Scope] = None,
                  blacklist: Optional[Blacklist] = None, now: float = 0.0) -> Optional[ViewGoal]:
        cfg, res = self.cfg, info.resolution
        result = self._classify(grid, info, robot_xy, ())
        zero = (result.out == UNSEEN) & self._in_scope(info, result.out.shape, scope)
        rr, cc = np.nonzero(zero)
        if rr.size == 0:
            return None
        cx = info.origin_x + (cc + 0.5) * res
        cy = info.origin_y + (rr + 0.5) * res
        labs = result.labels[rr, cc]
        patches = []
        for lab in np.unique(labs):
            m = labs == lab
            px, py = cx[m], cy[m]
            near = float(np.hypot(px - robot_xy[0], py - robot_xy[1]).min())
            i = int(np.argmin((px - px.mean()) ** 2 + (py - py.mean()) ** 2))
            patches.append((near, float(px[i]), float(py[i])))
        patches.sort()
        reach = cfg.person_range_m - 0.5
        nrays = 120
        angles = np.arange(nrays) * (2 * np.pi / nrays)
        headings = np.arange(12) * (np.pi / 6)
        half_sector = (cfg.hfov_rad - 2 * cfg.edge_margin_rad - 0.1) / 2
        best, best_score = None, 0.0
        seen_pts = set()
        for _, ax, ay in patches[:cfg.max_patches]:
            s = cfg.view_spacing_m
            ks = np.arange(math.floor((ax - reach) / s), math.ceil((ax + reach) / s) + 1) * s
            ls = np.arange(math.floor((ay - reach) / s), math.ceil((ay + reach) / s) + 1) * s
            gx, gy = np.meshgrid(ks, ls)
            gx, gy = gx.ravel(), gy.ravel()
            dd = np.hypot(gx - ax, gy - ay)
            keep = (dd >= 0.5) & (dd <= reach)
            gx, gy, dd = gx[keep], gy[keep], dd[keep]
            col = np.floor((gx - info.origin_x) / res).astype(np.int64)
            row = np.floor((gy - info.origin_y) / res).astype(np.int64)
            inb = (row >= 0) & (row < info.height) & (col >= 0) & (col < info.width)
            gx, gy, dd, row, col = gx[inb], gy[inb], dd[inb], row[inb], col[inb]
            ok = result.comp[row, col] & (result.dist[row, col] >= cfg.view_clearance_m)
            order = np.argsort(dd[ok])[:cfg.candidates_per_patch]
            for x, y in zip(gx[ok][order], gy[ok][order]):
                if (x, y) in seen_pts or (blacklist is not None and blacklist.blocked(float(x), float(y), now)):
                    continue
                seen_pts.add((x, y))
                goal = self._score_candidate(grid, info, float(x), float(y), robot_xy, cx, cy, angles, headings,
                                             half_sector, reach)
                if goal is not None and goal[0] > best_score:
                    best_score, best = goal[0], goal[1]
        return None if best is None else self._make_goal(best, cx, cy, half_sector)

    def _score_candidate(self, grid, info, x, y, robot_xy, cx, cy, angles, headings, half_sector, reach):
        """(score, candidate data) or None. Heading gains come from one degree histogram of the visible cells; the
        predicted lattice cells are only built for the winner (see plan_view)."""
        cfg, res = self.cfg, info.resolution
        _, _, _, stop = self._march(grid, info, x, y, angles, reach)
        dx, dy = cx - x, cy - y
        rho = np.hypot(dx, dy)
        near = (rho <= reach) & (rho > 1e-6)
        if not near.any():
            return None
        idx = np.nonzero(near)[0]
        theta = np.arctan2(dy[idx], dx[idx]) % (2 * np.pi)
        step = 2 * np.pi / angles.size
        k0 = np.floor(theta / step).astype(np.int64) % angles.size
        k1 = (k0 + 1) % angles.size
        visible = rho[idx] <= np.minimum(stop[k0], stop[k1]) + res / 2
        if not visible.any():
            return None
        idx, theta = idx[visible], theta[visible]
        hist = np.bincount(np.floor(np.degrees(theta)).astype(np.int64) % 360, minlength=360)
        hs = int(round(math.degrees(half_sector)))
        gains = [int(hist[np.arange(int(round(math.degrees(h))) - hs, int(round(math.degrees(h))) + hs + 1) % 360].sum())
                 for h in headings]
        i = int(np.argmax(gains))
        gain = gains[i] * res * res
        if gain < cfg.min_view_gain_m2:
            return None
        dist = math.hypot(x - robot_xy[0], y - robot_xy[1])
        return gain / (dist + 1.0), (x, y, float(headings[i]), gain, idx, theta)

    def _make_goal(self, data, cx, cy, half_sector) -> ViewGoal:
        x, y, heading, gain, idx, theta = data
        sel = idx[np.abs(_wrap(theta - heading)) <= half_sector]
        r, c, ok = self._lat(cx[sel], cy[sel])
        pairs = np.unique(np.stack([r[ok], c[ok]], axis=1), axis=0)
        return ViewGoal(x, y, float(_wrap(heading)), gain, (pairs[:, 0], pairs[:, 1]))

    def record_attempt(self, goal: ViewGoal) -> None:
        """A view goal was tried: cells it predicted but that are still unseen get one more attempt."""
        r, c = goal.cells
        m = ~self.seen[r, c]
        self.attempts[r[m], c[m]] = np.minimum(self.attempts[r[m], c[m]] + 1, 255)
