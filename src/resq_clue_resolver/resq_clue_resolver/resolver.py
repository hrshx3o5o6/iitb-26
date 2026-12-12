"""ROS-free structured clue validation and resolution against semantic memory."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence, Tuple

RELATIONS = ("NEAR", "BESIDE", "INSIDE")
TARGET_TYPES = ("SURVIVOR",)

REGION_READY = "REGION_READY"
PENDING_LANDMARK = "PENDING_LANDMARK"
AMBIGUOUS = "AMBIGUOUS"
UNSUPPORTED = "UNSUPPORTED"
INVALID = "INVALID"


@dataclass
class ResolverConfig:
    landmark_types: Tuple[str, ...] = ("RED_TANK", "BLUE_CONTAINER")
    default_near_radius_m: float = 2.5
    default_beside_radius_m: float = 1.5
    min_landmark_confidence: float = 0.75
    duplicate_merge_distance_m: float = 0.5
    stale_after_sec: float = 600.0
    viewpoint_count: int = 8
    viewpoint_standoff_m: float = 1.2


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


@dataclass
class Room:
    name: str
    xmin: float
    ymin: float
    xmax: float
    ymax: float

    def contains(self, x: float, y: float) -> bool:
        return self.xmin <= x <= self.xmax and self.ymin <= y <= self.ymax


@dataclass
class Resolution:
    status: str
    reason: str
    candidate_ids: List[str] = field(default_factory=list)
    target: Optional[Tuple[float, float]] = None
    radius_m: float = 0.0
    confidence: float = 0.0
    room: Optional[Room] = None
    memory_reference_revision: int = 0
    landmark_first_seen: float = 0.0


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
    if not isinstance(radius, (int, float)) or radius < 0 or math.isnan(radius):
        errors.append("search_radius_m must be a non-negative number")
    return errors


def relation_radius(clue: dict, cfg: ResolverConfig) -> float:
    radius = float(clue.get("search_radius_m") or 0.0)
    if radius > 0:
        return radius
    return cfg.default_beside_radius_m if clue["spatial_relation"] == "BESIDE" else cfg.default_near_radius_m


def _merge_duplicates(cands: List[LandmarkView], merge_m: float) -> List[LandmarkView]:
    """Records closer than merge_m are one physical landmark split by dedup noise."""
    kept: List[LandmarkView] = []
    for c in sorted(cands, key=lambda lm: -lm.confidence):
        if all(math.hypot(c.x - k.x, c.y - k.y) > merge_m for k in kept):
            kept.append(c)
    return kept


def resolve(clue: dict, landmarks: Sequence[LandmarkView], now: float, cfg: ResolverConfig,
            rooms: Sequence[Room] = ()) -> Resolution:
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
    room = None
    if relation == "INSIDE":
        room = next((r for r in rooms if r.contains(lm.x, lm.y)), None)
        if room is None:
            return Resolution(UNSUPPORTED, "INSIDE needs a room containing the landmark; none configured", ids)
        radius = math.hypot(room.xmax - room.xmin, room.ymax - room.ymin) / 2.0
    return Resolution(REGION_READY,
                      f"{relation} {lm.type} {lm.id} stored at ({lm.x:.2f}, {lm.y:.2f}), "
                      f"first seen t={lm.first_seen:.1f}s, created at memory revision {lm.created_revision}",
                      ids, (lm.x, lm.y), radius, lm.confidence, room, lm.created_revision, lm.first_seen)


def relation_satisfied(relation: str, landmark_xy: Tuple[float, float], point_xy: Tuple[float, float],
                       radius_m: float, room: Optional[Room] = None) -> bool:
    if relation in ("NEAR", "BESIDE"):
        return math.hypot(point_xy[0] - landmark_xy[0], point_xy[1] - landmark_xy[1]) <= radius_m
    if relation == "INSIDE":
        return room is not None and room.contains(*point_xy)
    return False


def search_viewpoints(center: Tuple[float, float], robot_xy: Tuple[float, float], cfg: ResolverConfig,
                      is_free: Callable[[float, float], bool] = lambda x, y: True
                      ) -> List[Tuple[float, float, float]]:
    """Approach poses on a ring around the landmark, each facing the centre.

    Ordered by distance from the robot so the nearest reachable side is tried
    first; Nav2 still decides actual reachability.
    """
    cx, cy = center
    poses = []
    for k in range(cfg.viewpoint_count):
        a = 2 * math.pi * k / cfg.viewpoint_count
        x = cx + cfg.viewpoint_standoff_m * math.cos(a)
        y = cy + cfg.viewpoint_standoff_m * math.sin(a)
        if is_free(x, y):
            poses.append((x, y, math.atan2(cy - y, cx - x)))
    poses.sort(key=lambda p: math.hypot(p[0] - robot_xy[0], p[1] - robot_xy[1]))
    return poses
