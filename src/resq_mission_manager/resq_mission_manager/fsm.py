"""ROS-free, event-driven mission state machine.

Each ``on_*``/``tick`` call returns a list of Actions for the ROS node to
execute. The logic never blocks and never touches ROS, so every transition
is unit-testable.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Tuple

from .region import CoverageView

XY = Tuple[float, float]


class State(str, Enum):
    INITIALIZING = "INITIALIZING"
    EXPLORING = "EXPLORING"
    APPROACHING_SURVIVOR = "APPROACHING_SURVIVOR"
    VERIFYING_SURVIVOR = "VERIFYING_SURVIVOR"
    REQUESTING_RESCUE_CONFIRMATION = "REQUESTING_RESCUE_CONFIRMATION"
    PROCESSING_CLUE = "PROCESSING_CLUE"
    REVISITING_LANDMARK = "REVISITING_LANDMARK"
    SEARCHING_CLUE_REGION = "SEARCHING_CLUE_REGION"
    RESOLVING_NEXT_TASK = "RESOLVING_NEXT_TASK"
    RECOVERING_NAVIGATION = "RECOVERING_NAVIGATION"
    WAITING_FOR_LANDMARK = "WAITING_FOR_LANDMARK"
    CLUE_AMBIGUOUS = "CLUE_AMBIGUOUS"
    RETURNING_TO_BASE = "RETURNING_TO_BASE"
    MISSION_COMPLETE = "MISSION_COMPLETE"
    MISSION_ABORTED = "MISSION_ABORTED"
    SAFE_STOP = "SAFE_STOP"


TERMINAL = {State.MISSION_COMPLETE, State.MISSION_ABORTED, State.SAFE_STOP}
INTERRUPTIBLE = {State.EXPLORING, State.WAITING_FOR_LANDMARK, State.REVISITING_LANDMARK,
                 State.SEARCHING_CLUE_REGION, State.CLUE_AMBIGUOUS}

APPROACH, REVISIT, SEARCH_SPIN, VERIFY_SPIN, RETURN = "APPROACH", "REVISIT", "SEARCH_SPIN", "VERIFY_SPIN", "RETURN"


APPROACHABLE = ("LOCATED", "UNVERIFIED")

@dataclass
class Action:
    kind: str
    data: dict = field(default_factory=dict)


@dataclass
class MissionConfig:
    mission_timeout_sec: float = 600.0
    return_buffer_sec: float = 90.0
    return_speed_mps: float = 0.14
    base_x: float = 0.0
    base_y: float = 0.0
    base_yaw: float = 0.0
    target_rescues: int = 2
    approach_standoff_m: float = 0.7
    assistance_radius_m: float = 1.0
    approach_replan_distance_m: float = 0.5
    max_nav_retries: int = 2
    max_confirmation_attempts: int = 2
    verify_timeout_sec: float = 6.0
    max_local_searches: int = 1
    max_approach_cycles: int = 2
    clue_focus_margin_m: float = 1.5
    clue_focus_timeout_sec: float = 180.0
    clue_spin_viewpoints: int = 8
    service_reply_timeout_sec: float = 15.0
    viewed_max_open_m2: float = 0.5
    viewed_min_seen_share: float = 0.6
    landmark_reresolve_sec: float = 5.0
    person_evidence_max_age_sec: float = 10.0  # newest close PERSON detection may be this old on arrival
    max_contrary_count: int = 3                # net landmark-instead-of-person frames that refuse a rescue


def _d(a: XY, b: XY) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


class MissionLogic:
    def __init__(self, cfg: MissionConfig) -> None:
        self.cfg = cfg
        self.state = State.INITIALIZING
        self.start_time: Optional[float] = None
        self.history: List[dict] = []
        self.nav_token = 0
        self.nav_purpose: Optional[str] = None
        self.nav_goal: Optional[Tuple[float, float, float]] = None
        self.nav_retries = 0
        self.nav_stats = {"succeeded": 0, "failed": 0}
        self.pending: Dict[str, dict] = {}
        self.handled: set = set()
        self.exhausted: set = set()
        self.approach_cycles: Dict[str, int] = {}
        self.approach_started = 0.0
        self.rescued: List[str] = []
        self.current: Optional[dict] = None
        self.confirm_attempts = 0
        self.local_searches = 0
        self.verify_deadline: Optional[float] = None
        self.arrival_time = 0.0
        self.clue_queue: List[dict] = []
        self.deferred_clues: List[dict] = []
        self.active_clue: Optional[dict] = None
        self.resolution: Optional[dict] = None
        self.search_goals: List[Tuple[float, float, float]] = []
        self.clue_focus: Optional[dict] = None
        self.reply_deadline: Optional[float] = None
        self.awaiting_confirmation: Optional[str] = None
        self.exploration_complete = False
        self.return_reason = ""
        self.return_interruptible = False
        self.revisit_evidence: Dict[str, dict] = {}
        self.coverage: Optional[CoverageView] = None
        self.spins_done = 0
        self.rescued_at: Dict[str, dict] = {}
        self.credited: Dict[str, str] = {}
        self.known: Dict[str, dict] = {}
        self.refreshing = False
        self.refreshed: set = set()
        self.resolve_token = 0
        self.confirm_token = 0
        self.final_retried: set = set()  # deferred clues already re-resolved once at the end of exploration
        self.due_clues: set = set()  # deferred clue ids whose landmark appeared while we could not act

    # ---------------- helpers ----------------
    def _go(self, new: State, reason: str, now: float) -> List[Action]:
        old = self.state
        self.state = new
        self.history.append({"t": now, "from": old.value, "to": new.value, "reason": reason})
        return [Action("EVENT", {"type": "STATE_TRANSITION", "entity": "", "detail": f"{old.value} -> {new.value}: {reason}"})]

    def _navigate(self, x: float, y: float, yaw: float, purpose: str, ref: str = "") -> Action:
        if ref != "retry":
            self.nav_retries = 0
        self.nav_token += 1
        self.nav_purpose = purpose
        self.nav_goal = (x, y, yaw)
        return Action("NAVIGATE", {"token": self.nav_token, "x": x, "y": y, "yaw": yaw, "purpose": purpose, "ref": ref})

    def _spin(self, purpose: str) -> Action:
        self.nav_token += 1
        self.nav_purpose = purpose
        return Action("SPIN", {"token": self.nav_token, "angle": 2 * math.pi, "purpose": purpose})

    @staticmethod
    def _event(kind: str, entity: str, detail) -> Action:
        if not isinstance(detail, str):
            detail = json.dumps(detail)
        return Action("EVENT", {"type": kind, "entity": entity, "detail": detail})

    def _target_met(self) -> bool:
        return self.cfg.target_rescues > 0 and len(self.rescued) >= self.cfg.target_rescues

    def reserve(self, robot_xy: Optional[XY] = None) -> float:
        """Seconds kept back for the drive home: the larger of the fixed buffer and distance / speed."""
        buf = self.cfg.return_buffer_sec
        if robot_xy is None or not all(math.isfinite(v) for v in robot_xy) or self.cfg.return_speed_mps <= 0:
            return buf
        dist = math.hypot(robot_xy[0] - self.cfg.base_x, robot_xy[1] - self.cfg.base_y)
        return max(buf, dist / self.cfg.return_speed_mps)

    def deadline(self, robot_xy: Optional[XY] = None) -> float:
        return (self.start_time or 0.0) + self.cfg.mission_timeout_sec - self.reserve(robot_xy)

    # ---------------- lifecycle ----------------
    def start(self, now: float) -> List[Action]:
        self.start_time = now
        return self._go(State.EXPLORING, "mission started without a map", now) + [Action("START_EXPLORATION")]

    def abort(self, reason: str, now: float) -> List[Action]:
        if self.state in TERMINAL:
            return []
        return (self._go(State.MISSION_ABORTED, reason, now)
                + [Action("STOP_EXPLORATION"), Action("CANCEL_NAVIGATION"), Action("SAVE"), Action("SUMMARY")])

    def tick(self, now: float, robot_xy: XY) -> List[Action]:
        if self.state in TERMINAL or self.start_time is None:
            return []
        if self.clue_focus and self.state == State.SEARCHING_CLUE_REGION and now > self.clue_focus["deadline"]:
            return self._finish_focus("clue region search timed out", now, robot_xy)
        if self.state != State.RETURNING_TO_BASE and now >= self.deadline(robot_xy):
            return self._return_to_base(f"time budget reached at t={now - self.start_time:.0f}s "
                                        f"(reserving {self.reserve(robot_xy):.0f}s to return)", now)
        if self.reply_deadline is not None and now > self.reply_deadline:
            self.reply_deadline = None
            why = f"no reply within {self.cfg.service_reply_timeout_sec:.0f}s"
            if self.state == State.REQUESTING_RESCUE_CONFIRMATION and self.current:
                self.awaiting_confirmation = None  # a late reply is superseded by the retry
                self.confirm_token += 1
                return self.on_confirmation(self.current["id"], False, "", f"rescue adapter: {why}", now, robot_xy)
            if self.state == State.PROCESSING_CLUE and self.active_clue:
                self.resolve_token += 1  # a reply that arrives later belongs to this abandoned request
                return self.on_clue_resolution({"status": "PENDING_LANDMARK",
                                                "reason": f"clue resolver: {why}; deferred"}, now, robot_xy)
        if self.state == State.VERIFYING_SURVIVOR and self.verify_deadline is not None and now > self.verify_deadline:
            self.verify_deadline = None
            return self._verification_failed(now, robot_xy)
        return []

    def _return_to_base(self, reason: str, now: float, interruptible: bool = False) -> List[Action]:
        self.return_reason = reason
        self.return_interruptible = interruptible
        self.nav_retries = 0
        acts = self._go(State.RETURNING_TO_BASE, reason, now) + [Action("STOP_EXPLORATION")]
        for clue in self.clue_queue + self.deferred_clues + ([self.active_clue] if self.active_clue else []):
            acts.append(Action("SET_CLUE_STATUS", {"id": clue["clue_id"], "status": "UNRESOLVED",
                                                   "reason": f"mission returning: {reason}"}))
        if self.clue_focus:
            acts.append(Action("SET_EXPLORATION_FOCUS", {}))
        self.clue_queue, self.deferred_clues, self.active_clue, self.clue_focus = [], [], None, None
        self.resolution, self.search_goals = None, []
        return acts + [self._navigate(self.cfg.base_x, self.cfg.base_y, self.cfg.base_yaw, RETURN)]

    # ---------------- task selection ----------------
    def _next_task(self, now: float, robot_xy: XY) -> List[Action]:
        acts = self._go(State.RESOLVING_NEXT_TASK, "selecting next task", now)
        if self.pending:
            return acts + self._approach_nearest(now, robot_xy)
        if self.active_clue and self.resolution:
            acts += self._try_close_clue(now)  # before the target check: a satisfied clue is RESOLVED, not abandoned
        if self._target_met():
            return acts + self._return_to_base(f"all objectives complete ({len(self.rescued)} rescues)", now,
                                               interruptible=True)
        if self.active_clue and self.clue_focus:
            if self.clue_focus.get("done") or now > self.clue_focus["deadline"]:
                acts += self._end_unfound(self.clue_focus.get("done") or "clue region search timed out", now)
            else:
                return acts + self._go(State.SEARCHING_CLUE_REGION, "resuming clue region exploration", now) + \
                    [Action("START_EXPLORATION")]
        if self.active_clue and self.search_goals:
            x, y, yaw = self.search_goals[0]
            return acts + self._go(State.REVISITING_LANDMARK, "continuing clue search", now) + [
                self._navigate(x, y, yaw, REVISIT, self.active_clue["clue_id"])]
        if self.active_clue and self.resolution and not self.search_goals and not self.clue_focus:
            return acts + self._focus_clue_region(now)
        self._requeue_flagged(now)
        if self.clue_queue:
            return acts + self._process_next_clue(now)
        if not self.exploration_complete:
            nxt = State.WAITING_FOR_LANDMARK if self.deferred_clues else State.EXPLORING
            return acts + self._go(nxt, "resuming frontier exploration", now) + [Action("START_EXPLORATION")]
        # Not final: a survivor seen on the way home is a new task (the time budget still applies).
        return acts + self._return_to_base("no reachable frontiers and no remaining tasks; "
                                     f"{self._coverage_text(None)}", now, interruptible=True)

    # ---------------- survivors ----------------
    def _evidence(self, now: float, since: Optional[float], need_close: bool = True) -> Tuple[bool, str]:
        """Is there enough person evidence on the current record to ask for a rescue confirmation?

        Memory owns the facts (``last_close_seen``, ``contrary_count``); this only compares them. A record without
        the fields has no evidence; ``last_seen`` is never used instead.
        close evidence: ``since`` is None -> newest close detection no older than person_evidence_max_age_sec before approach_started;
        otherwise it must be at or after ``since``. ``need_close`` False checks the contrary count only.
        """
        rec = self.current or {}
        contrary = int(rec.get("contrary_count", 0) or 0)
        close = rec.get("last_close_seen")
        has_close = close is not None and close > 0
        age = (now - close) if has_close else None
        text = ("last close person detection " + (f"{age:.1f} s ago" if has_close else "never")
                + f", contrary frames {contrary}")
        if contrary >= self.cfg.max_contrary_count:
            return False, text + f" (limit {self.cfg.max_contrary_count})"
        if not need_close:
            return True, text
        if not has_close:
            return False, text
        if since is None:
            # Measured from the approach start, not from arrival: a recovery spin or a long turn on the way must
            # not use up the allowance of a real survivor seen up close during the approach.
            limit = self.approach_started - self.cfg.person_evidence_max_age_sec
            return (close >= limit), text + f" (must be within {self.cfg.person_evidence_max_age_sec:g} s of approach start)"
        return (close >= since), text

    def on_survivor(self, rec: dict, now: float, robot_xy: XY) -> List[Action]:
        sid = rec["id"]
        self.known[sid] = rec
        returning = self.state == State.RETURNING_TO_BASE
        if rec["status"] == "RESCUED" or self.state in TERMINAL or (returning and not self.return_interruptible):
            return []
        if returning and now >= self.deadline(robot_xy):
            return []
        if self.current and sid == self.current["id"]:
            return self._update_current(rec, now, robot_xy)
        if sid in self.exhausted or rec["status"] not in APPROACHABLE:
            self.pending.pop(sid, None)
            return []
        new = sid not in self.pending
        self.pending[sid] = rec
        acts = [self._event("SURVIVOR_QUEUED", sid, {"x": rec["x"], "y": rec["y"]})] if new else []
        if self.state in INTERRUPTIBLE or returning:
            acts += [Action("STOP_EXPLORATION")] + self._approach_nearest(now, robot_xy)
        return acts

    def _update_current(self, rec: dict, now: float, robot_xy: XY) -> List[Action]:
        moved = _d((rec["x"], rec["y"]), (self.current["x"], self.current["y"]))
        self.current.update(rec)
        if self.state == State.VERIFYING_SURVIVOR:
            ok, text = self._evidence(now, self.arrival_time)
            if ok:
                return self._request_confirmation(now, f"close camera detection at approach pose ({text})")
        if self.state == State.APPROACHING_SURVIVOR and moved > self.cfg.approach_replan_distance_m:
            return [self._event("APPROACH_REPLAN", rec["id"], f"estimate moved {moved:.2f} m")] + \
                self._approach_actions(robot_xy)
        return []

    def _approach_nearest(self, now: float, robot_xy: XY) -> List[Action]:
        sid = min(self.pending, key=lambda k: _d(robot_xy, (self.pending[k]["x"], self.pending[k]["y"])))
        self.current = self.pending.pop(sid)
        self.handled.add(sid)
        self.approach_cycles[sid] = self.approach_cycles.get(sid, 0) + 1
        if self.approach_cycles[sid] >= self.cfg.max_approach_cycles:
            self.exhausted.add(sid)
        self.approach_started = now
        self.confirm_attempts = 0
        self.local_searches = 0
        self.nav_retries = 0
        why = ("survivor {} located by perception" if self.current["status"] == "LOCATED"
               else "investigating survivor candidate {} (single sighting)").format(sid)
        acts = self._go(State.APPROACHING_SURVIVOR, why, now)
        acts.append(Action("SET_SURVIVOR_STATUS", {"id": sid, "status": "APPROACHING"}))
        return acts + self._approach_actions(robot_xy)

    def _approach_actions(self, robot_xy: XY, standoff: Optional[float] = None) -> List[Action]:
        sx, sy = self.current["x"], self.current["y"]
        standoff = self.cfg.approach_standoff_m if standoff is None else standoff
        dist = _d(robot_xy, (sx, sy))
        yaw = math.atan2(sy - robot_xy[1], sx - robot_xy[0])
        if dist <= standoff:
            return [self._navigate(robot_xy[0], robot_xy[1], yaw, APPROACH, self.current["id"])]
        gx, gy = sx - standoff * math.cos(yaw), sy - standoff * math.sin(yaw)
        return [self._navigate(gx, gy, yaw, APPROACH, self.current["id"])]

    def _request_confirmation(self, now: float, reason: str) -> List[Action]:
        self.verify_deadline = None
        self.reply_deadline = now + self.cfg.service_reply_timeout_sec
        sid = self.current["id"]
        self.awaiting_confirmation = sid
        self.confirm_token += 1
        return (self._go(State.REQUESTING_RESCUE_CONFIRMATION, reason, now)
                + [Action("SET_SURVIVOR_STATUS", {"id": sid, "status": "AWAITING_CONFIRMATION"}),
                   Action("REQUEST_CONFIRMATION", {"id": sid, "x": self.current["x"], "y": self.current["y"],
                                                   "token": self.confirm_token})])

    def _verification_failed(self, now: float, robot_xy: XY) -> List[Action]:
        sid = self.current["id"]
        if self.local_searches < self.cfg.max_local_searches:
            self.local_searches += 1
            return [self._event("VERIFY_LOCAL_SEARCH", sid, "no fresh detection; bounded local search")] + \
                [self._spin(VERIFY_SPIN)]
        _, text = self._evidence(now, self.arrival_time)
        acts = [self._event("VERIFY_FAILED", sid, f"no close person detection after local search ({text})"),
                Action("SET_SURVIVOR_STATUS", {"id": sid, "status": "STALE"})]
        self.current = None
        return acts + self._next_task(now, robot_xy)

    def on_confirmation(self, sid: str, confirmed: bool, confirmation_id: str, reason: str,
                        now: float, robot_xy: XY, token: Optional[int] = None) -> List[Action]:
        if token is not None and token != self.confirm_token:
            return [self._event("CONFIRMATION_IGNORED", sid, "reply to an earlier request")]
        if (self.state == State.RETURNING_TO_BASE and confirmed and confirmation_id
                and sid == self.awaiting_confirmation):
            # Requested before the time budget forced the return: the adapter did confirm it.
            self.awaiting_confirmation = None
            self.rescued.append(sid)
            self.rescued_at[sid] = {"xy": (self.current["x"], self.current["y"]), "t": now}
            self.current = None
            return [self._event("RESCUE_CONFIRMED", sid, {"confirmation_id": confirmation_id, "reason": reason,
                                                          "note": "reply arrived after return to base began"})]
        if self.state != State.REQUESTING_RESCUE_CONFIRMATION or not self.current or self.current["id"] != sid:
            return [self._event("CONFIRMATION_IGNORED", sid, f"unexpected in state {self.state.value}")]
        self.reply_deadline = None
        self.awaiting_confirmation = None
        if confirmed and confirmation_id:
            self.rescued.append(sid)
            self.exploration_complete = False  # the explorer re-reports completion if nothing is left
            acts = [self._event("RESCUE_CONFIRMED", sid, {"confirmation_id": confirmation_id, "reason": reason})]
            self.rescued_at[sid] = {"xy": (self.current["x"], self.current["y"]), "t": now}
            self.current = None
            closed = self._try_close_clue(now)
            acts += closed
            if not closed and self._wants_refresh():
                return acts + self._start_refresh(now)
            return acts + self._next_task(now, robot_xy)
        self.confirm_attempts += 1
        acts = [self._event("RESCUE_REJECTED", sid, {"attempt": self.confirm_attempts, "reason": reason})]
        if self.confirm_attempts < self.cfg.max_confirmation_attempts:
            self.nav_retries = 0
            return acts + self._go(State.APPROACHING_SURVIVOR, "moving closer after rejection", now) + \
                self._approach_actions(robot_xy, standoff=self.cfg.approach_standoff_m * 0.5)
        acts.append(Action("SET_SURVIVOR_STATUS", {"id": sid, "status": "LOCATED"}))
        self.current = None
        return acts + self._next_task(now, robot_xy)

    # ---------------- clues ----------------
    def on_clue(self, clue: dict, now: float) -> List[Action]:
        if not clue.get("received_at") or clue["received_at"] <= 0:
            clue["received_at"] = now  # an unset stamp (0) is not a time
        self.clue_queue.append(clue)
        acts = [self._event("CLUE_RECEIVED", clue["clue_id"],
                            f"{clue['spatial_relation']} {clue['landmark_type']} from {clue.get('source_survivor_id')}")]
        if self.state in (State.EXPLORING, State.WAITING_FOR_LANDMARK, State.CLUE_AMBIGUOUS, State.RESOLVING_NEXT_TASK):
            acts += [Action("STOP_EXPLORATION")] + self._process_next_clue(now)
        elif self.state == State.RETURNING_TO_BASE:
            if self.return_interruptible and not self._target_met():
                # Invalidate the return goal so its cancellation result is ignored.
                self.nav_token += 1
                acts += [Action("STOP_EXPLORATION"), Action("CANCEL_NAVIGATION")] + self._process_next_clue(now)
            else:
                self.clue_queue.remove(clue)
                acts.append(Action("SET_CLUE_STATUS", {"id": clue["clue_id"], "status": "UNRESOLVED",
                                                       "reason": f"mission returning: {self.return_reason}"}))
        return acts

    def _process_next_clue(self, now: float) -> List[Action]:
        self.active_clue = self.clue_queue.pop(0)
        self.active_clue.setdefault("received_at", now)
        self.reply_deadline = now + self.cfg.service_reply_timeout_sec
        self.resolve_token += 1
        return self._go(State.PROCESSING_CLUE, f"resolving clue {self.active_clue['clue_id']}", now) + \
            [Action("RESOLVE_CLUE", {"clue": self.active_clue, "token": self.resolve_token})]

    def _landmark_due(self, clue: dict, ltype: str, lid: str, now: float) -> bool:
        """A landmark of the clue's type that is not a known ambiguous candidate. Repeats for the same landmark
        back off (5, 10, 20 ... at most 60 s) so a clue that stays PENDING is not re-resolved in a loop."""
        if clue["landmark_type"] != ltype or lid in clue.get("ambiguous_ids", ()):
            return False
        n, last = clue.get("tries", {}).get(lid, (0, -1e18))
        return n == 0 or now - last >= min(60.0, self.cfg.landmark_reresolve_sec * 2 ** (n - 1))

    def _requeue(self, clues: List[dict], now: float) -> None:
        for c in clues:
            lid = c.pop("due_id", "")
            n, _ = c.setdefault("tries", {}).get(lid, (0, 0))
            c["tries"][lid] = (n + 1, now)
            self.due_clues.discard(c["clue_id"])
        self.clue_queue.extend(clues)
        self.deferred_clues = [c for c in self.deferred_clues if c not in clues]

    def on_landmark_update(self, now: float, landmark_type: str = "", landmark_id: str = "") -> List[Action]:
        if not self.deferred_clues:
            return []
        if landmark_type or landmark_id:
            due = [c for c in self.deferred_clues if self._landmark_due(c, landmark_type, landmark_id, now)]
        else:
            due = list(self.deferred_clues)
        if not due:
            return []
        for c in due:
            c["due_id"] = landmark_id
        if self.state not in (State.EXPLORING, State.WAITING_FOR_LANDMARK, State.CLUE_AMBIGUOUS):
            for c in due:  # cannot act now: remember it for the next task selection
                self.due_clues.add(c["clue_id"])
            return []
        self._requeue(due, now)
        return [Action("STOP_EXPLORATION")] + self._process_next_clue(now)

    def _requeue_flagged(self, now: float) -> None:
        flagged = [c for c in self.deferred_clues if c["clue_id"] in self.due_clues]
        if flagged:
            self._requeue(flagged, now)

    def on_clue_resolution(self, res: dict, now: float, robot_xy: XY) -> List[Action]:
        if self.state != State.PROCESSING_CLUE or not self.active_clue:
            return []
        if res.get("token") is not None and res["token"] != self.resolve_token:
            return []  # a late reply to an earlier request
        self.reply_deadline = None
        clue = self.active_clue
        cid, status = clue["clue_id"], res["status"]
        if self.refreshing:
            return self._apply_refresh(res, now, robot_xy)
        if status == "REGION_READY":
            self.resolution = res
            self.spins_done = 0
            self.search_goals = list(res["search_goals"]) or [(res["target"][0], res["target"][1], 0.0)]
            self.revisit_evidence[cid] = {
                "landmark_id": res["candidate_ids"][0],
                "landmark_first_seen": res["landmark_first_seen"],
                "memory_reference_revision": res["memory_reference_revision"],
                "clue_received_at": clue["received_at"],
                "landmark_predates_clue": res["landmark_first_seen"] < clue["received_at"],
                "revisit_goal_sent": False, "revisit_reached": False}
            closed = self._try_close_clue(now)
            self.revisit_evidence[cid]["revisit_goal_sent"] = not closed
            acts = [self._event("CLUE_RESOLVED_TO_LANDMARK", cid, {**self.revisit_evidence[cid], "reason": res["reason"]}),
                    Action("SET_CLUE_STATUS", {"id": cid, "status": "SEARCHING", "reason": res["reason"]})]
            if closed:
                return acts + closed + self._next_task(now, robot_xy)
            x, y, yaw = self.search_goals[0]
            return (acts + self._go(State.REVISITING_LANDMARK, f"revisiting remembered {clue['landmark_type']}", now)
                    + [self._navigate(x, y, yaw, REVISIT, cid)])
        if status in ("PENDING_LANDMARK", "AMBIGUOUS"):
            if status == "AMBIGUOUS":
                clue["ambiguous_ids"] = list(res.get("candidate_ids") or [])
            self.deferred_clues.append(clue)
            self.active_clue = None
            nxt = State.WAITING_FOR_LANDMARK if status == "PENDING_LANDMARK" else State.CLUE_AMBIGUOUS
            return ([Action("SET_CLUE_STATUS", {"id": cid, "status": status, "reason": res["reason"]})]
                    + self._go(nxt, res["reason"], now) + [Action("START_EXPLORATION")])
        self.active_clue = None
        return [Action("SET_CLUE_STATUS", {"id": cid, "status": "UNRESOLVED", "reason": res["reason"]})] + \
            self._next_task(now, robot_xy)

    # ---------------- satisfaction ----------------
    def _in_region(self, xy: XY) -> bool:
        region = (self.resolution or {}).get("region")
        return region is not None and region.contains(*xy)

    def _candidates(self) -> List[str]:
        """Rescued survivors inside the clue region, excluding the clue's source and ones credited elsewhere."""
        clue = self.active_clue
        return [sid for sid, r in self.rescued_at.items()
                if self._in_region(r["xy"]) and sid != clue.get("source_survivor_id")
                and self.credited.get(sid, clue["clue_id"]) == clue["clue_id"]]

    def _region_viewed(self) -> bool:
        """The camera looked at the region: no usable frontier in it, little open area, and the seen area is a
        minimum share of everything in it that is not known to be occupied or unreachable (unmapped counts against)."""
        region = (self.resolution or {}).get("region")
        if self.coverage is None or region is None:
            return False
        st = self.coverage.stats(region)
        known = st.seen_m2 + st.unseen_m2 + st.unmapped_m2
        return (st.frontier_m2 <= 0 and st.open_m2 < self.cfg.viewed_max_open_m2 and st.seen_m2 > 0
                and st.seen_m2 >= self.cfg.viewed_min_seen_share * known)

    def _unrescued_recorded(self) -> bool:
        return any(self._in_region((r["x"], r["y"])) and r["status"] not in ("RESCUED", "STALE")
                   for r in self.known.values())

    def _try_close_clue(self, now: float) -> List[Action]:
        if not self.active_clue or not self.resolution or self.resolution.get("region") is None:
            return []
        cands = self._candidates()
        if not cands:
            return []
        basis = self.resolution.get("basis", "in the clue region")
        received = self.active_clue.get("received_at", 0.0)
        after = [sid for sid in cands if self.rescued_at[sid]["t"] >= received]
        if after:
            sid = after[0]
            self.credited[sid] = self.active_clue["clue_id"]
            return self._end_clue("RESOLVED", f"survivor {sid} rescued {basis}")
        if self._region_viewed() and not self._unrescued_recorded():
            sid = cands[0]
            self.credited[sid] = self.active_clue["clue_id"]
            return self._end_clue("RESOLVED", f"{sid} was already rescued {basis} before this clue arrived; "
                                              f"{self._coverage_text(self.resolution['region'])}; no other person seen")
        return []

    def _end_unfound(self, why: str, now: float) -> List[Action]:
        closed = self._try_close_clue(now)
        if closed:
            return closed
        reason = self._focus_reason(why)
        cands = self._candidates() if self.resolution and self.resolution.get("region") is not None else []
        if cands and not self._region_viewed():
            reason += (f"; {cands[0]}, rescued before this clue, is in the region but another person "
                       "cannot be ruled out")
        return self._end_clue("UNRESOLVED", reason)

    # ---------------- INSIDE refresh ----------------
    def _wants_refresh(self) -> bool:
        return bool(self.active_clue and self.resolution and not self.refreshing
                    and self.active_clue["spatial_relation"] == "INSIDE")

    def _start_refresh(self, now: float) -> List[Action]:
        self.refreshing = True
        self.reply_deadline = now + self.cfg.service_reply_timeout_sec
        self.resolve_token += 1
        return self._go(State.PROCESSING_CLUE, "re-resolving INSIDE region as the map grew", now) + \
            [Action("RESOLVE_CLUE", {"clue": self.active_clue, "token": self.resolve_token})]

    def _apply_refresh(self, res: dict, now: float, robot_xy: XY) -> List[Action]:
        self.refreshing = False
        acts: List[Action] = []
        if res["status"] == "REGION_READY" and self.resolution is not None:
            for key in ("region", "basis", "focus"):
                self.resolution[key] = res[key]
            if self.clue_focus:
                x, y, r = res["focus"]
                self.clue_focus.update({"x": x, "y": y, "radius": r + self.cfg.clue_focus_margin_m})
                acts.append(self._focus_action())
        return acts + self._next_task(now, robot_xy)

    def _end_clue(self, status: str, reason: str) -> List[Action]:
        acts = [Action("SET_CLUE_STATUS", {"id": self.active_clue["clue_id"], "status": status, "reason": reason})]
        if self.clue_focus:
            acts.append(Action("SET_EXPLORATION_FOCUS", {}))
        self.active_clue, self.resolution, self.search_goals, self.clue_focus = None, None, [], None
        return acts

    def coverage_summary(self) -> Optional[dict]:
        """Overall camera coverage for the mission summary, defined as in the log text: seen share of reachable
        space. The unmapped area (mostly outside the building) is reported separately and labelled."""
        if self.coverage is None:
            return None
        st = self.coverage.stats(None)
        total = st.seen_m2 + st.unseen_m2
        return {"seen_fraction": round(st.seen_m2 / total if total > 0 else 0.0, 3),
                "unseen_m2": round(st.unseen_m2, 1),
                "unmapped_m2": round(st.unmapped_m2, 1),
                "unmapped_note": "mapped-as-unknown area, mostly outside the building; not part of seen_fraction"}

    def _coverage_text(self, region) -> str:
        if self.coverage is None:
            return "camera coverage unknown"
        st = self.coverage.stats(region)
        what = "of the region" if region is not None else "of reachable space"
        if region is None:  # overall: the unmapped outside of the building is not part of the search space
            total = st.seen_m2 + st.unseen_m2
            return f"camera saw {100 * (st.seen_m2 / total if total > 0 else 0.0):.0f}% {what} ({st.unseen_m2:.1f} m2 unseen)"
        unmapped = f", {st.unmapped_m2:.1f} m2 unmapped" if st.unmapped_m2 > 0 else ""
        return f"camera saw {100 * st.seen_fraction:.0f}% {what} ({st.unseen_m2:.1f} m2 unseen{unmapped})"

    def _focus_reason(self, why: str) -> str:
        ev = self.revisit_evidence.get(self.active_clue["clue_id"]) or {}
        region = (self.resolution or {}).get("region")
        source = (self.active_clue or {}).get("source_survivor_id")
        if self._unrescued_recorded():
            tail = "a person recorded in the region was not rescued"
        elif source in self.rescued_at and self._in_region(self.rescued_at[source]["xy"]):
            tail = f"{source}, rescued in the region, is this clue's own source; no other survivor detected"
        else:
            tail = "no survivor detected"
        return (f"{why}; viewpoints {'reached' if ev.get('revisit_reached') else 'unreachable'}; "
                f"{self._coverage_text(region)}; {tail}")

    def _focus_action(self) -> Action:
        f = self.clue_focus
        inside = self.active_clue["spatial_relation"] == "INSIDE"
        # The room may not be fully mapped yet: for INSIDE the view circle is the frontier circle.
        view_r = f["radius"] if inside else f["radius"] - self.cfg.clue_focus_margin_m
        return Action("SET_EXPLORATION_FOCUS", {"x": f["x"], "y": f["y"], "radius": f["radius"], "view_radius": view_r})

    def _focus_clue_region(self, now: float) -> List[Action]:
        """Viewpoints are used up: explore the still-unmapped part of the clue region before giving up."""
        cid = self.active_clue["clue_id"]
        if self.active_clue["spatial_relation"] == "INSIDE" and cid not in self.refreshed:
            self.refreshed.add(cid)  # the room grows as it is mapped: ask the resolver once more
            return self._start_refresh(now)
        tx, ty, fr = self.resolution["focus"]
        r = fr + self.cfg.clue_focus_margin_m
        self.clue_focus = {"x": tx, "y": ty, "radius": r, "deadline": now + self.cfg.clue_focus_timeout_sec}
        return self._go(State.SEARCHING_CLUE_REGION,
                        f"viewpoints searched; exploring unmapped part of clue region (r={r:.1f} m)", now) + \
            [self._focus_action(), Action("START_EXPLORATION")]

    def _finish_focus(self, why: str, now: float, robot_xy: XY) -> List[Action]:
        self.clue_focus["done"] = why
        return [Action("STOP_EXPLORATION")] + self._next_task(now, robot_xy)

    def on_focus_exhausted(self, now: float, robot_xy: XY) -> List[Action]:
        if not self.clue_focus:
            return []
        if self.state != State.SEARCHING_CLUE_REGION:
            self.clue_focus["done"] = "clue region search finished"
            return []
        return self._finish_focus("clue region search finished", now, robot_xy)

    # ---------------- navigation ----------------
    def on_exploration_complete(self, now: float, robot_xy: XY) -> List[Action]:
        self.exploration_complete = True
        if self.clue_focus:
            return self.on_focus_exhausted(now, robot_xy)
        if self.state in (State.EXPLORING, State.WAITING_FOR_LANDMARK, State.CLUE_AMBIGUOUS):
            self._requeue_flagged(now)  # a landmark appeared meanwhile: resolve those before giving up
            # Memory may hold the landmark at a confidence the resolver still rejects, or a resolver call may have
            # timed out: no update will ever flag such a clue. Re-resolve each deferred clue once before closing it.
            last = [c for c in self.deferred_clues if c["clue_id"] not in self.final_retried]
            self.final_retried.update(c["clue_id"] for c in last)
            self._requeue(last, now)
            acts = [Action("SET_CLUE_STATUS", {"id": c["clue_id"], "status": "UNRESOLVED",
                                               "reason": "exploration exhausted before landmark resolved"})
                    for c in self.deferred_clues]
            self.deferred_clues = []
            return acts + self._next_task(now, robot_xy)
        return []

    def on_nav_result(self, token: int, succeeded: bool, now: float, robot_xy: XY) -> List[Action]:
        if token != self.nav_token or self.state in TERMINAL:
            return []
        purpose = self.nav_purpose
        self.nav_stats["succeeded" if succeeded else "failed"] += 1
        acts = [self._event("NAV_RESULT", "", {"purpose": purpose, "succeeded": succeeded,
                                                "goal": self.nav_goal, "robot": robot_xy})]
        if purpose == RETURN:
            if succeeded:
                return acts + self._go(State.MISSION_COMPLETE, "returned to base", now) + \
                    [Action("SAVE"), Action("SUMMARY")]
            return acts + self._retry_or(now, robot_xy, lambda: self._go(State.SAFE_STOP, "cannot reach base", now)
                                         + [Action("SAVE"), Action("SUMMARY")])
        if purpose == APPROACH:
            if succeeded:
                self.arrival_time = now
                # After a distance refusal the camera sees only legs: the second try needs no new close evidence.
                ok, text = self._evidence(now, None, need_close=self.confirm_attempts == 0)
                if ok:
                    return acts + self._request_confirmation(now, f"close person evidence on arrival ({text})")
                self.verify_deadline = now + self.cfg.verify_timeout_sec
                return acts + self._go(State.VERIFYING_SURVIVOR,
                                       f"at approach pose; no sufficient person evidence ({text})", now)
            return acts + self._retry_or(now, robot_xy, lambda: self._give_up_survivor(now, robot_xy))
        if purpose == VERIFY_SPIN:
            if self.state == State.VERIFYING_SURVIVOR:
                self.verify_deadline = now + self.cfg.verify_timeout_sec
            return acts
        if purpose == REVISIT:
            if succeeded:
                ev = self.revisit_evidence.get(self.active_clue["clue_id"]) if self.active_clue else None
                if ev is not None:
                    ev["revisit_reached"] = True
                return acts + self._go(State.SEARCHING_CLUE_REGION, "at clue search viewpoint", now) + \
                    [self._spin(SEARCH_SPIN)]
            return acts + self._retry_or(now, robot_xy, lambda: self._revisit_blocked(now, robot_xy))
        if purpose == SEARCH_SPIN:
            if self.search_goals:
                self.search_goals.pop(0)
            self.spins_done += 1
            if self.spins_done >= self.cfg.clue_spin_viewpoints:
                self.search_goals = []  # coverage-driven views take over from blind spins
            closed = self._try_close_clue(now)
            if closed:
                return acts + closed + self._next_task(now, robot_xy)
            if self.search_goals:
                x, y, yaw = self.search_goals[0]
                return acts + self._go(State.REVISITING_LANDMARK, "next viewpoint around landmark", now) + \
                    [self._navigate(x, y, yaw, REVISIT, self.active_clue["clue_id"])]
            return acts + self._focus_clue_region(now)
        return acts

    def _retry_or(self, now: float, robot_xy: XY, give_up) -> List[Action]:
        if self.nav_retries < self.cfg.max_nav_retries and self.nav_goal is not None:
            self.nav_retries += 1
            resume = self.state
            x, y, yaw = self.nav_goal
            purpose = self.nav_purpose
            acts = self._go(State.RECOVERING_NAVIGATION, f"{purpose} failed; retry {self.nav_retries}", now)
            acts += [Action("CLEAR_COSTMAPS")] + self._go(resume, "replanning on current costmap", now)
            return acts + [self._navigate(x, y, yaw, purpose, "retry")]
        self.nav_retries = 0
        return give_up()

    def _give_up_survivor(self, now: float, robot_xy: XY) -> List[Action]:
        sid = self.current["id"]
        self.current = None
        acts = [Action("SET_SURVIVOR_STATUS", {"id": sid, "status": "UNREACHABLE"})]
        if self.nav_goal is not None:
            acts.append(self._event("ROUTE_BLOCKED", sid, {"x": self.nav_goal[0], "y": self.nav_goal[1],
                                                           "radius_m": 0.5,
                                                           "reason": "gave up approaching survivor after retries"}))
        return acts + self._next_task(now, robot_xy)

    def _revisit_blocked(self, now: float, robot_xy: XY) -> List[Action]:
        x, y, _ = self.search_goals.pop(0)
        cid = self.active_clue["clue_id"]
        acts = [self._event("ROUTE_BLOCKED", cid,
                            {"x": x, "y": y, "radius_m": 0.5, "reason": "Nav2 failed after retries on current costmap"})]
        if not self.search_goals:
            return acts + self._focus_clue_region(now)
        return acts + self._next_task(now, robot_xy)
