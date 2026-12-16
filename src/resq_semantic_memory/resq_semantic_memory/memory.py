"""ROS-free semantic memory: landmark/survivor records, association, persistence.

Times passed in as ``stamp`` are ROS time in seconds (sim time during a
Gazebo run). Top-level ``started_at``/``updated_at`` are wall-clock ISO 8601 UTC.
"""
from __future__ import annotations

import json
import math
import os
import tempfile
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from typing import Callable, Dict, List, Optional, Tuple

SCHEMA_VERSION = 1

UNVERIFIED = "UNVERIFIED"
LOCATED = "LOCATED"
APPROACHING = "APPROACHING"
AWAITING_CONFIRMATION = "AWAITING_CONFIRMATION"
RESCUED = "RESCUED"
UNREACHABLE = "UNREACHABLE"
STALE = "STALE"
SURVIVOR_STATUSES = (UNVERIFIED, LOCATED, APPROACHING, AWAITING_CONFIRMATION,
                     RESCUED, UNREACHABLE, STALE)

TENTATIVE = "TENTATIVE"
CONFIRMED = "CONFIRMED"

# RESCUED is terminal. Everything else may move between the active states.
_ACTIVE = {UNVERIFIED, LOCATED, APPROACHING, AWAITING_CONFIRMATION, UNREACHABLE, STALE}
ALLOWED_SURVIVOR_TRANSITIONS: Dict[str, set] = {s: _ACTIVE | {RESCUED} for s in _ACTIVE}
ALLOWED_SURVIVOR_TRANSITIONS[RESCUED] = set()


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


@dataclass
class Observation:
    class_label: str
    x: float
    y: float
    confidence: float
    stamp: float
    uncertainty_m: float = 0.5
    observer: Optional[Tuple[float, float]] = None  # camera position in map when observed


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0


@dataclass
class LandmarkRecord:
    id: str
    type: str
    pose: Pose2D
    uncertainty_m: float
    confidence: float
    first_seen: float
    last_seen: float
    observation_count: int
    status: str
    created_revision: int
    updated_revision: int
    confidence_sum: float = 0.0
    observer_x: Optional[float] = None  # camera position at the first observation; never updated
    observer_y: Optional[float] = None


@dataclass
class SurvivorRecord:
    id: str
    pose: Pose2D
    uncertainty_m: float
    confidence: float
    first_seen: float
    last_seen: float
    observation_count: int
    status: str
    created_revision: int
    updated_revision: int
    confirmation_id: Optional[str] = None
    confidence_sum: float = 0.0
    last_close_seen: float = 0.0  # last PERSON detection made within close_range_m of the camera; 0 = never
    contrary_count: int = 0       # net frames with a landmark on this spot and no person (see note_contrary)


@dataclass
class AssociationResult:
    outcome: str  # NEW | UPDATED | MATCHED_RESCUED | AMBIGUOUS
    record: Optional[SurvivorRecord]
    candidate_ids: List[str] = field(default_factory=list)


@dataclass
class MemoryConfig:
    survivor_association_distance_m: float = 0.8
    landmark_association_distance_m: float = 1.0
    ambiguity_margin_m: float = 0.3
    survivor_min_observations: int = 3
    landmark_min_observations: int = 3
    landmark_min_confidence: float = 0.65
    min_uncertainty_m: float = 0.1
    stale_after_sec: float = 120.0
    blocked_region_expiry_sec: float = 120.0
    close_range_m: float = 2.5          # a person detection from this near counts as close evidence
    contrary_min_range_m: float = 1.0   # landmark detections closer than this may be legs or a blob
    contrary_radius_m: float = 0.6      # landmark must lie within this of the survivor record
    contrary_min_confidence: float = 0.75
    contrary_cap: int = 6


class StatusTransitionError(ValueError):
    pass


def _dist(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(ax - bx, ay - by)


def _fuse(rec, obs: Observation, cfg: MemoryConfig, revision: int) -> None:
    """Confidence-weighted running mean of position; shrinking uncertainty."""
    w_old = rec.confidence_sum
    w_new = max(obs.confidence, 1e-3)
    total = w_old + w_new
    rec.pose.x = (rec.pose.x * w_old + obs.x * w_new) / total
    rec.pose.y = (rec.pose.y * w_old + obs.y * w_new) / total
    rec.confidence_sum = total
    rec.observation_count += 1
    rec.last_seen = max(rec.last_seen, obs.stamp)
    rec.uncertainty_m = max(cfg.min_uncertainty_m,
                            min(rec.uncertainty_m, obs.uncertainty_m / math.sqrt(rec.observation_count)))
    rec.updated_revision = revision


def _aggregate_confidence(rec, min_obs: int) -> float:
    mean = rec.confidence_sum / rec.observation_count
    return mean * min(1.0, rec.observation_count / float(min_obs))


class SemanticMemory:
    def __init__(self, mission_id: str, config: Optional[MemoryConfig] = None,
                 map_frame: str = "map", base_frame: str = "base_link") -> None:
        self.config = config or MemoryConfig()
        self.mission_id = mission_id
        self.map_frame = map_frame
        self.base_frame = base_frame
        self.started_at = utc_now_iso()
        self.updated_at = self.started_at
        self.revision = 0
        self.landmarks: List[LandmarkRecord] = []
        self.survivors: List[SurvivorRecord] = []
        self.visited_poses: List[dict] = []
        self.routes: List[dict] = []
        self.blocked_regions: List[dict] = []
        self.clues: List[dict] = []
        self.mission_events: List[dict] = []
        self.artifacts: Dict[str, str] = {}
        self._listeners: List[Callable[[dict], None]] = []

    def _bump(self) -> int:
        self.revision += 1
        self.updated_at = utc_now_iso()
        return self.revision

    def add_listener(self, fn: Callable[[dict], None]) -> None:
        self._listeners.append(fn)

    # ---------------- landmarks ----------------
    def add_or_update_landmark(self, obs: Observation) -> LandmarkRecord:
        cfg = self.config
        same_type = [lm for lm in self.landmarks if lm.type == obs.class_label]
        nearest = min(same_type, key=lambda lm: _dist(lm.pose.x, lm.pose.y, obs.x, obs.y), default=None)
        rev = self._bump()
        if nearest is not None and _dist(nearest.pose.x, nearest.pose.y, obs.x, obs.y) <= cfg.landmark_association_distance_m:
            _fuse(nearest, obs, cfg, rev)
            rec = nearest
        else:
            rec = LandmarkRecord(
                id=f"L-{len(self.landmarks) + 1:04d}", type=obs.class_label,
                pose=Pose2D(obs.x, obs.y), uncertainty_m=obs.uncertainty_m,
                confidence=0.0, first_seen=obs.stamp, last_seen=obs.stamp,
                observation_count=1, status=TENTATIVE, created_revision=rev,
                updated_revision=rev, confidence_sum=max(obs.confidence, 1e-3),
                observer_x=obs.observer[0] if obs.observer else None,
                observer_y=obs.observer[1] if obs.observer else None)
            self.landmarks.append(rec)
        rec.confidence = _aggregate_confidence(rec, cfg.landmark_min_observations)
        if (rec.status == TENTATIVE and rec.observation_count >= cfg.landmark_min_observations
                and rec.confidence >= cfg.landmark_min_confidence):
            rec.status = CONFIRMED
            self.append_event("LANDMARK_CONFIRMED", rec.id, f"{rec.type} at ({rec.pose.x:.2f}, {rec.pose.y:.2f})", obs.stamp)
        return rec

    def get_landmarks(self, landmark_type: Optional[str] = None) -> List[LandmarkRecord]:
        return [lm for lm in self.landmarks if landmark_type is None or lm.type == landmark_type]

    def get_landmark_by_id(self, landmark_id: str) -> Optional[LandmarkRecord]:
        return next((lm for lm in self.landmarks if lm.id == landmark_id), None)

    # ---------------- survivors ----------------
    def _is_close(self, obs: Observation) -> bool:
        return (obs.observer is not None
                and _dist(obs.observer[0], obs.observer[1], obs.x, obs.y) <= self.config.close_range_m)

    def _note_close(self, rec: SurvivorRecord, obs: Observation) -> None:
        """A person seen from close up: remember when, and let the contrary count recover."""
        if self._is_close(obs):
            rec.last_close_seen = max(rec.last_close_seen, obs.stamp)
            rec.contrary_count = max(0, rec.contrary_count - 1)

    def note_contrary(self, obs: Observation) -> Optional[SurvivorRecord]:
        """A landmark detection on the spot of a (not rescued) survivor record, without a person in the same frame.

        Counts only confident detections from 1.0 to close_range_m: from closer in, legs can look like a blob.
        The person detections of a frame are published before its landmarks and share the stamp, so
        ``last_seen == obs.stamp`` means the person was seen in this frame. Returns the record if its count changed.
        """
        cfg = self.config
        if obs.observer is None or obs.confidence < cfg.contrary_min_confidence:
            return None
        rng = _dist(obs.observer[0], obs.observer[1], obs.x, obs.y)
        if not (cfg.contrary_min_range_m <= rng <= cfg.close_range_m):
            return None
        cands = [s for s in self.survivors if s.status != RESCUED
                 and _dist(s.pose.x, s.pose.y, obs.x, obs.y) <= cfg.contrary_radius_m]
        if not cands:
            return None
        rec = min(cands, key=lambda s: _dist(s.pose.x, s.pose.y, obs.x, obs.y))
        if rec.last_seen == obs.stamp or rec.contrary_count >= cfg.contrary_cap:
            return None
        rec.contrary_count += 1
        rec.updated_revision = self._bump()
        return rec

    def associate_survivor(self, obs: Observation) -> AssociationResult:
        cfg = self.config
        radius = cfg.survivor_association_distance_m
        scored = sorted(((_dist(s.pose.x, s.pose.y, obs.x, obs.y), s) for s in self.survivors),
                        key=lambda t: t[0])
        in_range = [(d, s) for d, s in scored if d <= radius]

        if in_range:
            d0, best = in_range[0]
            rivals = [s for d, s in in_range[1:] if d - d0 < cfg.ambiguity_margin_m]
            if rivals:
                ids = [best.id] + [s.id for s in rivals]
                self.append_event("SURVIVOR_ASSOCIATION_AMBIGUOUS", ",".join(ids),
                                  f"obs at ({obs.x:.2f}, {obs.y:.2f})", obs.stamp)
                return AssociationResult("AMBIGUOUS", None, ids)
            rev = self._bump()
            if best.status == RESCUED:
                best.last_seen = max(best.last_seen, obs.stamp)
                best.updated_revision = rev
                return AssociationResult("MATCHED_RESCUED", best, [best.id])
            _fuse(best, obs, cfg, rev)
            self._note_close(best, obs)
            best.confidence = _aggregate_confidence(best, cfg.survivor_min_observations)
            if best.status in (UNVERIFIED, STALE) and best.observation_count >= cfg.survivor_min_observations:
                best.status = LOCATED
                self.append_event("SURVIVOR_LOCATED", best.id,
                                  f"({best.pose.x:.2f}, {best.pose.y:.2f}) conf={best.confidence:.2f}", obs.stamp)
            elif best.status == STALE:
                # Seen again after a failed verification: worth another look (the mission bounds re-approaches).
                best.status = UNVERIFIED
                self.append_event("SURVIVOR_RESEEN", best.id,
                                  f"STALE -> UNVERIFIED at ({best.pose.x:.2f}, {best.pose.y:.2f})", obs.stamp)
            return AssociationResult("UPDATED", best, [best.id])

        rev = self._bump()
        rec = SurvivorRecord(
            id=f"S-{len(self.survivors) + 1:04d}", pose=Pose2D(obs.x, obs.y),
            uncertainty_m=obs.uncertainty_m, confidence=0.0, first_seen=obs.stamp,
            last_seen=obs.stamp, observation_count=1, status=UNVERIFIED,
            created_revision=rev, updated_revision=rev, confidence_sum=max(obs.confidence, 1e-3))
        rec.confidence = _aggregate_confidence(rec, cfg.survivor_min_observations)
        self._note_close(rec, obs)
        self.survivors.append(rec)
        self.append_event("SURVIVOR_CANDIDATE", rec.id, f"({obs.x:.2f}, {obs.y:.2f})", obs.stamp)
        return AssociationResult("NEW", rec, [rec.id])

    def get_survivors(self, status: Optional[str] = None) -> List[SurvivorRecord]:
        return [s for s in self.survivors if status is None or s.status == status]

    def get_survivor_by_id(self, survivor_id: str) -> Optional[SurvivorRecord]:
        return next((s for s in self.survivors if s.id == survivor_id), None)

    def update_survivor_status(self, survivor_id: str, status: str, stamp: float,
                               confirmation_id: Optional[str] = None) -> SurvivorRecord:
        if status not in SURVIVOR_STATUSES:
            raise StatusTransitionError(f"unknown status {status}")
        rec = self.get_survivor_by_id(survivor_id)
        if rec is None:
            raise KeyError(survivor_id)
        if rec.status == status:
            return rec
        if status not in ALLOWED_SURVIVOR_TRANSITIONS[rec.status]:
            raise StatusTransitionError(f"{survivor_id}: {rec.status} -> {status} not allowed")
        if status == RESCUED and not confirmation_id:
            raise StatusTransitionError(f"{survivor_id}: RESCUED requires a confirmation_id")
        old = rec.status
        rec.status = status
        if confirmation_id:
            rec.confirmation_id = confirmation_id
        rec.updated_revision = self._bump()
        self.append_event("SURVIVOR_STATUS", survivor_id, f"{old} -> {status}", stamp)
        return rec

    # ---------------- clues / routes / events ----------------
    def add_clue(self, clue: dict) -> dict:
        record = dict(clue)
        record.setdefault("status", "RECEIVED")
        record["history"] = [{"status": record["status"], "revision": self._bump()}]
        self.clues.append(record)
        return record

    def get_clue(self, clue_id: str) -> Optional[dict]:
        return next((c for c in self.clues if c.get("clue_id") == clue_id), None)

    def update_clue_status(self, clue_id: str, status: str, **details) -> dict:
        clue = self.get_clue(clue_id)
        if clue is None:
            raise KeyError(clue_id)
        clue["status"] = status
        clue.update(details)
        clue["history"].append({"status": status, "revision": self._bump(), **details})
        return clue

    def record_visited_pose(self, pose: Pose2D, stamp: float, min_spacing_m: float = 0.5) -> bool:
        if self.visited_poses:
            last = self.visited_poses[-1]
            if _dist(last["x"], last["y"], pose.x, pose.y) < min_spacing_m:
                return False
        self.visited_poses.append({"x": pose.x, "y": pose.y, "yaw": pose.yaw, "stamp": stamp})
        self._bump()
        return True

    def record_route_attempt(self, start: Pose2D, goal: Pose2D, outcome: str, stamp: float,
                             purpose: str = "") -> dict:
        entry = {"start": asdict(start), "goal": asdict(goal), "outcome": outcome,
                 "purpose": purpose, "stamp": stamp}
        self.routes.append(entry)
        self._bump()
        return entry

    def record_blocked_region(self, x: float, y: float, radius_m: float, stamp: float,
                              reason: str) -> dict:
        entry = {"x": x, "y": y, "radius_m": radius_m, "stamp": stamp,
                 "reason": reason, "status": "temporarily_blocked"}
        self.blocked_regions.append(entry)
        self._bump()
        return entry

    def active_blocked_regions(self, now: float) -> List[dict]:
        """Entries still temporarily blocked and younger than the expiry. Nothing is ever deleted."""
        return [b for b in self.blocked_regions if b["status"] == "temporarily_blocked"
                and now - b["stamp"] < self.config.blocked_region_expiry_sec]

    def clear_blocked_regions(self, x: float, y: float, stamp: float) -> int:
        """A goal at (x, y) succeeded: active regions containing it are no longer blocked."""
        cleared = [b for b in self.active_blocked_regions(stamp) if _dist(b["x"], b["y"], x, y) <= b["radius_m"]]
        for b in cleared:
            b["status"] = "cleared"
            b["cleared_at"] = stamp
        if cleared:
            self._bump()
        return len(cleared)

    def append_event(self, event_type: str, entity_id: str, detail: str, stamp: float) -> dict:
        event = {"event_type": event_type, "entity_id": entity_id, "detail": detail,
                 "stamp": stamp, "wall_time": utc_now_iso(), "revision": self.revision}
        self.mission_events.append(event)
        for fn in self._listeners:
            fn(event)
        return event

    def mark_stale(self, now: float) -> List[str]:
        changed = []
        for s in self.survivors:
            if s.status in (UNVERIFIED, LOCATED) and now - s.last_seen > self.config.stale_after_sec:
                self.update_survivor_status(s.id, STALE, now)
                changed.append(s.id)
        return changed

    # ---------------- persistence ----------------
    def to_dict(self) -> dict:
        return {
            "schema_version": SCHEMA_VERSION,
            "mission_id": self.mission_id,
            "started_at": self.started_at,
            "updated_at": self.updated_at,
            "revision": self.revision,
            "time_convention": "record stamps are ROS time seconds; *_at fields are wall-clock ISO 8601 UTC",
            "robot": {"base_frame": self.base_frame, "map_frame": self.map_frame},
            "landmarks": [asdict(lm) for lm in self.landmarks],
            "survivors": [asdict(s) for s in self.survivors],
            "visited_poses": self.visited_poses,
            "routes": self.routes,
            "blocked_regions": self.blocked_regions,
            "clues": self.clues,
            "mission_events": self.mission_events,
            "artifacts": self.artifacts,
        }

    def save_atomic(self, path: str) -> None:
        write_atomic(path, json.dumps(self.to_dict(), indent=2).encode())

    @classmethod
    def load(cls, path: str, config: Optional[MemoryConfig] = None) -> "SemanticMemory":
        with open(path) as fh:
            data = json.load(fh)
        if data.get("schema_version") != SCHEMA_VERSION:
            raise ValueError(f"unsupported schema_version {data.get('schema_version')}")
        mem = cls(data["mission_id"], config, data["robot"]["map_frame"], data["robot"]["base_frame"])
        mem.started_at = data["started_at"]
        mem.updated_at = data["updated_at"]
        mem.revision = data["revision"]
        for lm in data["landmarks"]:
            mem.landmarks.append(LandmarkRecord(**{**lm, "pose": Pose2D(**lm["pose"])}))
        for s in data["survivors"]:
            mem.survivors.append(SurvivorRecord(**{**s, "pose": Pose2D(**s["pose"])}))
        for key in ("visited_poses", "routes", "blocked_regions", "clues", "mission_events"):
            setattr(mem, key, data[key])
        mem.artifacts = data.get("artifacts", {})
        return mem


def write_atomic(path: str, data: bytes) -> None:
    """Write via a temp file in the same directory, fsync, then rename: readers see old or new, never partial."""
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f".{os.path.basename(path)}.", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "wb") as fh:
            fh.write(data)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise
