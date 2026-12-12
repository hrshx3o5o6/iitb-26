"""LiDAR sector features shared by offline training and runtime inference."""
from __future__ import annotations

import math
from typing import Dict, List, Sequence

import numpy as np

FEATURE_SCHEMA_VERSION = 1

# (name, start_deg, end_deg) relative to robot heading, CCW positive.
SECTORS = (
    ("front", -20.0, 20.0),
    ("front_left", 20.0, 60.0),
    ("front_right", -60.0, -20.0),
    ("left", 60.0, 120.0),
    ("right", -120.0, -60.0),
)
SECTOR_NAMES = tuple(s[0] for s in SECTORS)
STATS = ("min", "mean", "p10", "frac_close", "frac_invalid")

ACTIONS = ("FORWARD", "TURN_LEFT", "TURN_RIGHT")
ACTION_SECTORS = {
    "FORWARD": ("front", "front_left", "front_right"),
    "TURN_LEFT": ("front_left", "front", "left"),
    "TURN_RIGHT": ("front_right", "front", "right"),
}
ACTION_HEADING_RAD = {"FORWARD": 0.0, "TURN_LEFT": math.radians(40.0), "TURN_RIGHT": math.radians(-40.0)}
CLASSES = ("SAFE", "RESTRICTED", "BLOCKED")

CLOSE_THRESHOLD_M = 0.6


def feature_names() -> List[str]:
    names = []
    for role in ("primary", "side_a", "side_b"):
        names += [f"{role}_{s}" for s in STATS]
    return names + [f"action_{a}" for a in ACTIONS]


def sector_stats(ranges: Sequence[float], angle_min: float, angle_increment: float,
                 range_min: float, range_max: float) -> Dict[str, np.ndarray]:
    r = np.asarray(ranges, dtype=np.float64)
    angles = angle_min + angle_increment * np.arange(r.size)
    angles = np.degrees(np.arctan2(np.sin(angles), np.cos(angles)))
    valid = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    out = {}
    for name, lo, hi in SECTORS:
        sel = (angles >= lo) & (angles < hi)
        n = int(sel.sum())
        vals = r[sel & valid]
        if n == 0:
            out[name] = np.array([0.0, 0.0, 0.0, 1.0, 1.0])
            continue
        if vals.size == 0:
            # no return in the whole sector: open space beyond sensor range
            out[name] = np.array([range_max, range_max, range_max, 0.0, 1.0])
            continue
        out[name] = np.array([vals.min(), vals.mean(), np.percentile(vals, 10),
                              float((vals < CLOSE_THRESHOLD_M).sum()) / n, 1.0 - vals.size / n])
    return out


def action_features(stats: Dict[str, np.ndarray], action: str) -> np.ndarray:
    parts = [stats[s] for s in ACTION_SECTORS[action]]
    onehot = np.array([1.0 if a == action else 0.0 for a in ACTIONS])
    return np.concatenate(parts + [onehot])


def scan_to_feature_matrix(ranges, angle_min, angle_increment, range_min, range_max) -> np.ndarray:
    stats = sector_stats(ranges, angle_min, angle_increment, range_min, range_max)
    return np.stack([action_features(stats, a) for a in ACTIONS])
