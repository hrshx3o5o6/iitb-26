"""Offline 2D geometric simulator for labelled traversability data.

Ground-truth geometry is used here ONLY to label training samples. The runtime
node never imports this module.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np

from .features import ACTION_HEADING_RAD, ACTIONS, CLASSES, scan_to_feature_matrix


@dataclass
class LidarConfig:
    samples: int = 360
    angle_min: float = -math.pi
    range_min: float = 0.12
    range_max: float = 10.0
    noise_std: float = 0.01
    dropout: float = 0.01

    @property
    def angle_increment(self) -> float:
        return 2 * math.pi / self.samples


@dataclass
class LabelConfig:
    robot_radius_m: float = 0.22
    collision_margin_m: float = 0.05
    restricted_margin_m: float = 0.25
    primitive_length_m: float = 1.0


@dataclass
class World:
    boxes: np.ndarray    # (N, 4) xmin, ymin, xmax, ymax
    circles: np.ndarray  # (M, 3) cx, cy, r


def random_world(rng: np.random.Generator) -> World:
    w, h = rng.uniform(4, 10), rng.uniform(4, 10)
    t = 0.1
    walls = [(-t, -t, w + t, 0), (-t, h, w + t, h + t), (-t, 0, 0, h), (w, 0, w + t, h)]
    boxes = list(walls)
    for _ in range(rng.integers(0, 9)):
        bw, bh = rng.uniform(0.2, 1.5, size=2)
        x, y = rng.uniform(0, w - bw), rng.uniform(0, h - bh)
        boxes.append((x, y, x + bw, y + bh))
    circles = [(rng.uniform(0, w), rng.uniform(0, h), rng.uniform(0.1, 0.5))
               for _ in range(rng.integers(0, 5))]
    return World(np.array(boxes, dtype=float), np.array(circles, dtype=float).reshape(-1, 3))


def clearance(world: World, px: np.ndarray, py: np.ndarray) -> np.ndarray:
    """Distance from each point to the nearest obstacle surface (0 if inside)."""
    b = world.boxes
    dx = np.maximum(np.maximum(b[None, :, 0] - px[:, None], 0), px[:, None] - b[None, :, 2])
    dy = np.maximum(np.maximum(b[None, :, 1] - py[:, None], 0), py[:, None] - b[None, :, 3])
    d = np.hypot(dx, dy).min(axis=1)
    if len(world.circles):
        c = world.circles
        dc = np.hypot(px[:, None] - c[None, :, 0], py[:, None] - c[None, :, 1]) - c[None, :, 2]
        d = np.minimum(d, np.maximum(dc, 0).min(axis=1))
    return d


def raycast(world: World, x: float, y: float, yaw: float, lidar: LidarConfig,
            rng: np.random.Generator) -> np.ndarray:
    angles = yaw + lidar.angle_min + lidar.angle_increment * np.arange(lidar.samples)
    dx, dy = np.cos(angles), np.sin(angles)
    best = np.full(lidar.samples, np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        for xmin, ymin, xmax, ymax in world.boxes:
            tx1, tx2 = (xmin - x) / dx, (xmax - x) / dx
            ty1, ty2 = (ymin - y) / dy, (ymax - y) / dy
            tmin = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
            tmax = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
            hit = (tmax >= np.maximum(tmin, 0)) & np.isfinite(tmin)
            t = np.where(tmin > 0, tmin, tmax)
            best = np.where(hit & (t > 0) & (t < best), t, best)
        for cx, cy, r in world.circles:
            ox, oy = x - cx, y - cy
            bq = ox * dx + oy * dy
            disc = bq * bq - (ox * ox + oy * oy - r * r)
            t = -bq - np.sqrt(np.where(disc >= 0, disc, np.nan))
            ok = (disc >= 0) & (t > 0) & (t < best)
            best = np.where(ok, t, best)
    best = best + rng.normal(0, lidar.noise_std, size=best.shape)
    best[(best > lidar.range_max) | (rng.random(best.shape) < lidar.dropout)] = np.inf
    return best


def label_action(world: World, x: float, y: float, yaw: float, action: str, cfg: LabelConfig) -> str:
    heading = yaw + ACTION_HEADING_RAD[action]
    s = np.linspace(0.0, cfg.primitive_length_m, 21)
    c = clearance(world, x + s * math.cos(heading), y + s * math.sin(heading)).min()
    if c < cfg.robot_radius_m + cfg.collision_margin_m:
        return "BLOCKED"
    if c < cfg.robot_radius_m + cfg.restricted_margin_m:
        return "RESTRICTED"
    return "SAFE"


def generate(n_worlds: int, poses_per_world: int, seed: int, lidar: LidarConfig = LidarConfig(),
             labels: LabelConfig = LabelConfig()) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return X (n, f), y (n,) class indices, groups (n,) world ids."""
    rng = np.random.default_rng(seed)
    X: List[np.ndarray] = []
    y: List[int] = []
    groups: List[int] = []
    for wid in range(n_worlds):
        world = random_world(rng)
        xmax, ymax = world.boxes[0, 2], world.boxes[1, 3]
        placed = 0
        for _ in range(poses_per_world * 20):
            if placed == poses_per_world:
                break
            px, py = rng.uniform(0, xmax), rng.uniform(0, ymax)
            if clearance(world, np.array([px]), np.array([py]))[0] < labels.robot_radius_m + 0.02:
                continue
            yaw = rng.uniform(-math.pi, math.pi)
            ranges = raycast(world, px, py, yaw, lidar, rng)
            feats = scan_to_feature_matrix(ranges, lidar.angle_min, lidar.angle_increment,
                                           lidar.range_min, lidar.range_max)
            for i, action in enumerate(ACTIONS):
                X.append(feats[i])
                y.append(CLASSES.index(label_action(world, px, py, yaw, action, labels)))
                groups.append(wid)
            placed += 1
    return np.array(X), np.array(y), np.array(groups)
