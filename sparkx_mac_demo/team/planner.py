"""Occupancy grid from lidar, frontier detection and A* planning (team code).

Log-odds grid, 0.25 m cells, covering [-half, half]^2 in the map frame (half set per world). Each scan clears the cells along every
beam and marks the end cell of a beam as occupied. Planning only uses known free cells, inflated by the
robot radius, with fire hazard circles added.
"""
import heapq
import math

import cv2
import numpy as np

from .interfaces import Pose
from .params import PARAMS

RES = PARAMS["grid_res_m"]


def layout(half_m):
    """Grid size and origin for a map that covers [-half_m, half_m]^2 at RES metres per cell."""
    n = int(math.ceil(2 * half_m / RES))
    return n, -n * RES / 2


ORIGIN, N = layout(32.0)            # default; configure() sets the real extent for a world
L_FREE, L_OCC, L_MIN, L_MAX = -0.4, 0.85, -4.0, 4.0
KNOWN_T = 0.2
MAX_RANGE = 12.0


def to_ij(x, y):
    i = int(np.clip((x - ORIGIN) / RES, 0, N - 1))
    j = int(np.clip((y - ORIGIN) / RES, 0, N - 1))
    return i, j


def to_xy(i, j):
    return ORIGIN + (i + 0.5) * RES, ORIGIN + (j + 0.5) * RES


_XS = ORIGIN + (np.arange(N) + 0.5) * RES
_GX, _GY = np.meshgrid(_XS, _XS, indexing="ij")


def configure(half_m):
    """Set the map extent for this mission. Call before any grid is created."""
    global ORIGIN, N, _XS, _GX, _GY
    N, ORIGIN = layout(half_m)
    _XS = ORIGIN + (np.arange(N) + 0.5) * RES
    _GX, _GY = np.meshgrid(_XS, _XS, indexing="ij")
CAM_FOV = math.radians(87.0)
CAM_RANGE = 12.0


class OccupancyGrid:
    def __init__(self):
        self.l = np.zeros((N, N), dtype=np.float32)
        self.viewed = np.zeros((N, N), dtype=bool)     # cells the camera has looked at (inside its cone)

    def mark_view(self, pose):
        """Record which cells the forward camera covered from this pose (cone of 87 deg, 12 m)."""
        dx, dy = _GX - pose.x, _GY - pose.y
        ang = np.arctan2(dy, dx) - pose.th
        ang = (ang + np.pi) % (2 * np.pi) - np.pi
        self.viewed |= (np.abs(ang) <= CAM_FOV / 2) & (dx * dx + dy * dy <= CAM_RANGE * CAM_RANGE)

    def update(self, pose, scan):
        r_raw = scan.ranges
        hit = np.isfinite(r_raw)
        r = np.where(hit, np.minimum(r_raw, MAX_RANGE), MAX_RANGE)
        ang = pose.th + scan.angles
        S = np.arange(0.0, MAX_RANGE, PARAMS["lidar_free_step_m"])
        d = S[None, :]
        free_mask = d < (r[:, None] - 0.2)
        fx = pose.x + d * np.cos(ang)[:, None]
        fy = pose.y + d * np.sin(ang)[:, None]
        fi = np.clip(((fx[free_mask] - ORIGIN) / RES).astype(int), 0, N - 1)
        fj = np.clip(((fy[free_mask] - ORIGIN) / RES).astype(int), 0, N - 1)
        np.add.at(self.l, (fi, fj), L_FREE)
        if hit.any():
            ox = pose.x + r[hit] * np.cos(ang[hit])
            oy = pose.y + r[hit] * np.sin(ang[hit])
            oi = np.clip(((ox - ORIGIN) / RES).astype(int), 0, N - 1)
            oj = np.clip(((oy - ORIGIN) / RES).astype(int), 0, N - 1)
            np.add.at(self.l, (oi, oj), L_OCC)
        np.clip(self.l, L_MIN, L_MAX, out=self.l)

    def known_free(self):
        return self.l < -KNOWN_T

    def occupied(self):
        return self.l > 0.5

    def blocked_for_planning(self, keepouts, pose=None):
        """Cells the planner must not enter: walls (inflated), unknown space, and fire keepout circles.

        If the rover is already inside a keepout circle, that circle shrinks to just short of the rover,
        so a route out of the hazard exists.
        """
        r_cells = int(math.ceil(PARAMS["robot_radius_m"] / RES))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r_cells + 1, 2 * r_cells + 1))
        inflated = cv2.dilate(self.occupied().astype(np.uint8), kernel) > 0
        blocked = inflated | (np.abs(self.l) <= KNOWN_T)
        if keepouts:
            xs = ORIGIN + (np.arange(N) + 0.5) * RES
            gx, gy = np.meshgrid(xs, xs, indexing="ij")
            for kx, ky, kr in keepouts:
                if pose is not None:
                    d = math.hypot(pose.x - kx, pose.y - ky)
                    if d < kr:
                        kr = max(d - 0.5, 0.0)
                blocked |= (gx - kx) ** 2 + (gy - ky) ** 2 <= kr * kr
        return blocked

    def nearest_free(self, blocked, goal, max_r=5.0):
        """Closest known-free, unblocked cell to goal within max_r metres (None if there is none)."""
        ok = self.known_free() & ~blocked
        idx = np.argwhere(ok)
        if idx.size == 0:
            return None
        xy = np.stack([ORIGIN + (idx[:, 0] + 0.5) * RES, ORIGIN + (idx[:, 1] + 0.5) * RES], axis=1)
        d = np.hypot(xy[:, 0] - goal[0], xy[:, 1] - goal[1])
        k = int(np.argmin(d))
        if d[k] > max_r:
            return None
        return float(xy[k, 0]), float(xy[k, 1])

    def frontiers(self, blocked):
        """Exploration targets: reachable known-free cells that either touch unknown space (frontiers)
        or have never been inside the camera's view. Returns clusters as (cx, cy, size, cells)."""
        free = self.known_free() & ~blocked
        unknown = np.abs(self.l) <= KNOWN_T
        adj = np.zeros_like(unknown)
        adj[1:, :] |= unknown[:-1, :]
        adj[:-1, :] |= unknown[1:, :]
        adj[:, 1:] |= unknown[:, :-1]
        adj[:, :-1] |= unknown[:, 1:]
        fr = (free & (adj | ~self.viewed)).astype(np.uint8)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(fr, connectivity=8)
        clusters = []
        for k in range(1, n):
            size = int(stats[k, cv2.CC_STAT_AREA])
            if size < 6:
                continue
            cells = np.argwhere(labels == k)
            # representative goal: the cell closest to the cluster centroid (always a real target cell)
            c = cells.mean(axis=0)
            i, j = cells[np.argmin(((cells - c) ** 2).sum(axis=1))]
            cx, cy = to_xy(int(i), int(j))
            clusters.append((cx, cy, size, cells))
        return clusters

    def match(self, pose, scan):
        """Two-stage correlative scan matching against a likelihood field.

        Field: distance (m) from each cell to the nearest occupied cell. A candidate pose scores each beam end
        point with exp(-0.5 (d / 0.2 m)^2), averaged over beams.
          coarse: +-0.2 m in 5 cm steps, +-2 deg in 0.5 deg steps
          fine:   +-5 cm in 1.25 cm steps, +-0.5 deg in 0.05 deg steps, around the coarse winner
        The corrected pose is used only if it beats the odometry prediction by a clear margin.
        """
        fin = np.isfinite(scan.ranges)
        occ = self.occupied()
        if fin.sum() < 20 or not occ.any():
            return pose
        field = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * RES
        r, rel = scan.ranges[fin], scan.angles[fin]

        def score(xs, ys, ths):
            ang = ths[:, None] + rel[None, :]
            ex = xs[:, None] + r[None, :] * np.cos(ang)
            ey = ys[:, None] + r[None, :] * np.sin(ang)
            i = np.clip(((ex - ORIGIN) / RES).astype(int), 0, N - 1)
            j = np.clip(((ey - ORIGIN) / RES).astype(int), 0, N - 1)
            return np.exp(-0.5 * (field[i, j] / 0.2) ** 2).mean(axis=1)

        zero = float(score(np.array([pose.x]), np.array([pose.y]), np.array([pose.th]))[0])

        off = np.arange(-0.2, 0.2001, 0.05)
        dth = np.radians(np.arange(-2.0, 2.001, 0.5))
        DX, DY, DT = [a.ravel() for a in np.meshgrid(off, off, dth, indexing="ij")]
        sc = score(pose.x + DX, pose.y + DY, pose.th + DT) - 0.0005 * (np.abs(DX) + np.abs(DY)) - 0.02 * np.abs(DT)
        k = int(np.argmax(sc))
        bx, by, bt = pose.x + DX[k], pose.y + DY[k], pose.th + DT[k]

        off = np.arange(-0.05, 0.0501, 0.0125)
        dth = np.radians(np.arange(-0.5, 0.501, 0.05))
        FX, FY, FT = [a.ravel() for a in np.meshgrid(off, off, dth, indexing="ij")]
        sf = score(bx + FX, by + FY, bt + FT) - 0.0005 * (np.abs(FX) + np.abs(FY)) - 0.02 * np.abs(FT)
        k = int(np.argmax(sf))
        if sf[k] <= zero + 1e-4:
            return pose                              # no clear gain over the prediction: keep it
        return Pose(bx + float(FX[k]), by + float(FY[k]), bt + float(FT[k]))

def astar(blocked, start_xy, goal_xy, max_expansions=80000):
    """8-connected A* on the blocked grid. Returns a list of (x, y) map points, or None."""
    si, sj = to_ij(*start_xy)
    gi, gj = to_ij(*goal_xy)
    if (gi, gj) == (si, sj):
        return [start_xy, goal_xy]
    blocked = blocked.copy()
    blocked[si, sj] = False
    blocked[gi, gj] = False
    h = lambda i, j: math.hypot(i - gi, j - gj)
    open_heap = [(h(si, sj), 0.0, si, sj)]
    came = {}
    g = {(si, sj): 0.0}
    steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    expanded = 0
    while open_heap and expanded < max_expansions:
        _, cost, i, j = heapq.heappop(open_heap)
        if (i, j) == (gi, gj):
            cells = [(i, j)]
            while cells[-1] in came:
                cells.append(came[cells[-1]])
            cells.reverse()
            pts = [to_xy(a, b) for a, b in cells]
            pts[0], pts[-1] = start_xy, goal_xy
            return pts
        if cost > g.get((i, j), math.inf):
            continue
        expanded += 1
        for di, dj, c in steps:
            ni, nj = i + di, j + dj
            if not (0 <= ni < N and 0 <= nj < N) or blocked[ni, nj]:
                continue
            ng = cost + c
            if ng < g.get((ni, nj), math.inf):
                g[(ni, nj)] = ng
                came[(ni, nj)] = (i, j)
                heapq.heappush(open_heap, (ng + h(ni, nj), ng, ni, nj))
    return None
