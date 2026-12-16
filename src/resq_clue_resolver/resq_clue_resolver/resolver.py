"""ROS-free structured clue validation and resolution against semantic memory."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

from .rooms import RoomMask

COMPASS = ("NORTH_OF", "SOUTH_OF", "EAST_OF", "WEST_OF")
DIRECTIONAL = COMPASS + ("BEHIND",)
RELATIONS = ("NEAR", "BESIDE", "INSIDE") + DIRECTIONAL
LANDMARK_TYPES = tuple(f"{c}_{k}" for k in ("TANK", "CONTAINER") for c in ("RED", "BLUE", "GREEN", "YELLOW"))
MAX_RADIUS_M = 30.0
TARGET_TYPES = ("SURVIVOR",)

REGION_READY = "REGION_READY"
PENDING_LANDMARK = "PENDING_LANDMARK"
AMBIGUOUS = "AMBIGUOUS"
UNSUPPORTED = "UNSUPPORTED"
INVALID = "INVALID"


@dataclass
class ResolverConfig:
    landmark_types: Tuple[str, ...] = LANDMARK_TYPES
    default_near_radius_m: float = 2.5
    default_beside_radius_m: float = 1.5
    default_direction_radius_m: float = 3.0
    direction_half_angle_deg: float = 60.0
    north_offset_deg: float = 0.0
    min_landmark_confidence: float = 0.75
    duplicate_merge_distance_m: float = 0.5
    stale_after_sec: float = 600.0
    viewpoint_count: int = 8
    viewpoint_standoff_m: float = 1.2
    viewpoint_min_separation_m: float = 1.5
    max_search_viewpoints: int = 3


@dataclass
class LandmarkView:
    id: str
    type: str
    x: float
    y: float
    confidence: float
    status: str
    first_seen: float
    last_seen: float
    created_revision: int
    observer: Optional[Tuple[float, float]] = None  # camera position when first observed


@dataclass
class Resolution:
    status: str
    reason: str
    candidate_ids: List[str] = field(default_factory=list)
    target: Optional[Tuple[float, float]] = None
    radius_m: float = 0.0
    confidence: float = 0.0
    room: Optional[RoomMask] = None
    memory_reference_revision: int = 0
    landmark_first_seen: float = 0.0
    heading_rad: Optional[float] = None
    basis: str = ""


def validate_clue(clue: dict, cfg: ResolverConfig) -> List[str]:
    errors = []
    for key in ("clue_id", "target_entity_type", "landmark_type", "spatial_relation"):
        if not clue.get(key):
            errors.append(f"missing {key}")
    if clue.get("target_entity_type") and clue["target_entity_type"] not in TARGET_TYPES:
        errors.append(f"unsupported target_entity_type {clue['target_entity_type']}")
    if clue.get("landmark_type") and clue["landmark_type"] not in cfg.landmark_types:
        errors.append(f"unknown landmark_type {clue['landmark_type']}")
    if clue.get("spatial_relation") and clue["spatial_relation"] not in RELATIONS:
        errors.append(f"unsupported spatial_relation {clue['spatial_relation']}")
    radius = clue.get("search_radius_m", 0.0)
    if (not isinstance(radius, (int, float)) or isinstance(radius, bool) or not math.isfinite(radius)
            or radius < 0 or radius > MAX_RADIUS_M):
        errors.append(f"search_radius_m must be a finite number from 0 to {MAX_RADIUS_M:.0f} m")
    return errors


def relation_radius(clue: dict, cfg: ResolverConfig) -> float:
    radius = float(clue.get("search_radius_m") or 0.0)
    if radius > 0:
        return radius
    rel = clue["spatial_relation"]
    if rel == "BESIDE":
        return cfg.default_beside_radius_m
    return cfg.default_direction_radius_m if rel in DIRECTIONAL else cfg.default_near_radius_m


def compass_heading(relation: str, north_offset_deg: float = 0.0) -> float:
    """Map heading of a compass direction. North is +Y turned counter-clockwise by the offset; east is north - 90."""
    north = math.pi / 2 + math.radians(north_offset_deg)
    return {"NORTH_OF": north, "WEST_OF": north + math.pi / 2, "SOUTH_OF": north + math.pi,
            "EAST_OF": north - math.pi / 2}[relation]


def _merge_duplicates(cands: List[LandmarkView], merge_m: float) -> List[LandmarkView]:
    """Records closer than merge_m are one physical landmark split by dedup noise."""
    kept: List[LandmarkView] = []
    for c in sorted(cands, key=lambda lm: -lm.confidence):
        if all(math.hypot(c.x - k.x, c.y - k.y) > merge_m for k in kept):
            kept.append(c)
    return kept


RoomFinder = Callable[[float, float], Tuple[Optional[RoomMask], str]]


def resolve(clue: dict, landmarks: Sequence[LandmarkView], now: float, cfg: ResolverConfig,
            room_finder: Optional[RoomFinder] = None) -> Resolution:
    errors = validate_clue(clue, cfg)
    if errors:
        return Resolution(INVALID, "; ".join(errors))

    relation = clue["spatial_relation"]
    of_type = [lm for lm in landmarks if lm.type == clue["landmark_type"]]
    usable = [lm for lm in of_type
              if lm.status == "CONFIRMED" and lm.confidence >= cfg.min_landmark_confidence
              and now - lm.last_seen <= cfg.stale_after_sec]
    if not usable:
        why = (f"{len(of_type)} {clue['landmark_type']} record(s) in memory, none confirmed/confident/fresh"
               if of_type else f"no {clue['landmark_type']} in memory yet")
        return Resolution(PENDING_LANDMARK, why, [lm.id for lm in of_type])

    distinct = _merge_duplicates(usable, cfg.duplicate_merge_distance_m)
    ids = [lm.id for lm in distinct]
    if len(distinct) > 1:
        return Resolution(AMBIGUOUS, f"{len(distinct)} plausible {clue['landmark_type']} landmarks: {ids}; "
                          "not choosing one; collecting more observations while exploring", ids,
                          confidence=distinct[0].confidence / len(distinct),
                          memory_reference_revision=max(lm.created_revision for lm in distinct))

    lm = distinct[0]
    radius = relation_radius(clue, cfg)
    room, heading = None, None
    if relation in COMPASS:
        heading = compass_heading(relation, cfg.north_offset_deg)
        basis = f"{relation.lower().replace('_', ' ')} {lm.id} within {radius:.1f} m"
    elif relation == "BEHIND":
        if lm.observer is None or math.hypot(lm.x - lm.observer[0], lm.y - lm.observer[1]) < 0.05:
            return Resolution(UNSUPPORTED, "BEHIND needs the robot's viewpoint when the landmark was first "
                              "observed; none is recorded", ids)
        heading = math.atan2(lm.y - lm.observer[1], lm.x - lm.observer[0])
        basis = f"behind {lm.id} (far side from the first view) within {radius:.1f} m"
    elif relation == "INSIDE":
        why = "no map yet"
        if room_finder is not None:
            room, why = room_finder(lm.x, lm.y)
        if room is None:
            basis = f"within {radius:.1f} m of {lm.id} (room not separable: {why})"
        else:
            basis = f"inside the room around {lm.id} ({room.area_m2:.1f} m2)"
    else:
        basis = f"within {radius:.1f} m of {lm.id}"
    res = Resolution(REGION_READY,
                     f"{relation} {lm.type} {lm.id} stored at ({lm.x:.2f}, {lm.y:.2f}), "
                     f"first seen t={lm.first_seen:.1f}s, created at memory revision {lm.created_revision}",
                     ids, (lm.x, lm.y), radius, lm.confidence, room, lm.created_revision, lm.first_seen,
                     heading, basis)
    if room is not None:
        cells, ox, oy = rasterize_region(clue, res, cfg)
        res.radius_m = enclosing_circle(cells, ox, oy, 0.1, res)[2]
    return res


def relation_satisfied(relation: str, landmark_xy: Tuple[float, float], point_xy: Tuple[float, float],
                       radius_m: float, room: Optional[RoomMask] = None, heading_rad: Optional[float] = None,
                       half_angle_rad: float = math.radians(60)) -> bool:
    dx, dy = point_xy[0] - landmark_xy[0], point_xy[1] - landmark_xy[1]
    dist = math.hypot(dx, dy)
    if relation in ("NEAR", "BESIDE"):
        return dist <= radius_m
    if relation == "INSIDE":
        return dist <= radius_m if room is None else room.contains(*point_xy)
    if relation in DIRECTIONAL and heading_rad is not None:
        if dist > radius_m:
            return False
        if dist == 0.0:
            return True
        off = math.atan2(math.sin(math.atan2(dy, dx) - heading_rad), math.cos(math.atan2(dy, dx) - heading_rad))
        return abs(off) <= half_angle_rad
    return False


def rasterize_region(clue: dict, res: Resolution, cfg: ResolverConfig, resolution: float = 0.1):
    """Cells where the relation holds, as (bool [row, col], origin_x, origin_y). The only region authority."""
    relation = clue["spatial_relation"]
    lx, ly = res.target
    if res.room is not None:
        rows, cols = np.nonzero(res.room.cells)
        x0 = res.room.origin_x + cols.min() * res.room.resolution
        x1 = res.room.origin_x + (cols.max() + 1) * res.room.resolution
        y0 = res.room.origin_y + rows.min() * res.room.resolution
        y1 = res.room.origin_y + (rows.max() + 1) * res.room.resolution
    else:
        x0, x1, y0, y1 = lx - res.radius_m, lx + res.radius_m, ly - res.radius_m, ly + res.radius_m
    w, h = int(math.ceil((x1 - x0) / resolution)), int(math.ceil((y1 - y0) / resolution))
    half = math.radians(cfg.direction_half_angle_deg)
    cells = np.zeros((h, w), dtype=bool)
    for r in range(h):
        y = y0 + (r + 0.5) * resolution
        for c in range(w):
            cells[r, c] = relation_satisfied(relation, (lx, ly), (x0 + (c + 0.5) * resolution, y), res.radius_m,
                                             res.room, res.heading_rad, half)
    return cells, x0, y0


def enclosing_circle(cells: np.ndarray, origin_x: float, origin_y: float, resolution: float,
                     res: Resolution) -> Tuple[float, float, float]:
    """Circle (x, y, r) around the region. Disc relations give exactly the landmark and radius."""
    if res.room is None and res.heading_rad is None:
        return res.target[0], res.target[1], res.radius_m
    rows, cols = np.nonzero(cells)
    if rows.size == 0:
        return res.target[0], res.target[1], res.radius_m
    xs, ys = origin_x + (cols + 0.5) * resolution, origin_y + (rows + 0.5) * resolution
    cx, cy = float(xs.mean()), float(ys.mean())
    return cx, cy, float(np.hypot(xs - cx, ys - cy).max() + resolution * math.sqrt(0.5))


def search_viewpoints(center: Tuple[float, float], robot_xy: Tuple[float, float], cfg: ResolverConfig,
                      is_free: Callable[[float, float], bool] = lambda x, y: True,
                      in_region: Optional[Callable[[float, float], bool]] = None,
                      is_blocked: Optional[Callable[[float, float], bool]] = None
                      ) -> List[Tuple[float, float, float]]:
    """Approach poses on a ring around the landmark, each facing the centre.

    Sorted by (recently blocked, outside the region, distance from the robot): the relevant side comes first and
    the others stay as fallback. Poses closer than ``viewpoint_min_separation_m`` to a chosen one are dropped, and
    at most ``max_search_viewpoints`` remain. Nav2 still decides actual reachability.
    """
    cx, cy = center
    poses = []
    for k in range(cfg.viewpoint_count):
        a = 2 * math.pi * k / cfg.viewpoint_count
        x = cx + cfg.viewpoint_standoff_m * math.cos(a)
        y = cy + cfg.viewpoint_standoff_m * math.sin(a)
        if is_free(x, y):
            poses.append((x, y, math.atan2(cy - y, cx - x)))
    poses.sort(key=lambda p: (bool(is_blocked and is_blocked(p[0], p[1])),
                              not (in_region is None or in_region(p[0], p[1])),
                              math.hypot(p[0] - robot_xy[0], p[1] - robot_xy[1])))
    kept: List[Tuple[float, float, float]] = []
    for p in poses:
        if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= cfg.viewpoint_min_separation_m for q in kept):
            kept.append(p)
        if len(kept) >= cfg.max_search_viewpoints:
            break
    return kept
