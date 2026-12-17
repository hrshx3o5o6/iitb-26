"""Referee for the demo. It knows the ground truth. The team only sees the API methods and public info.

Implements the parts of docs/RULES.md that the demo exercises. Numbers follow the SparkX v1.6 rules where
they are stated. Where the demo cannot reproduce the official formula exactly, the simplification is noted
next to the code (map quality and semantic record are approximations).
"""
from dataclasses import dataclass, field

import cv2
import numpy as np

from team import planner
from team.interfaces import Hint

from .geometry import line_of_sight
from .world import BASE_ZONE_M

RESCUE_RADIUS_M = 2.0
STOP_DWELL_S = 2.0
REPORT_TOL_M = 1.0
REPORT_WINDOW_S = 10.0
ZONE_RESET_S = 30.0
REPORT_GAP_S = 3.0
IDLE_LIMIT_S = 60.0
IDLE_MOVE_M = 0.5
CLUE_RADIUS_MAX_M = 8.0
VIEW_RANGE_M = 60.0
CLOSE_BEFORE_M = 8.0

# Grid used for the map score. The team publishes its grid on the same layout.
MAP_RES = 0.25


@dataclass
class Event:
    t: float
    type: str
    delta: float
    detail: str


@dataclass
class ClueLog:
    hint_id: str
    released_at: float
    publishes: list = field(default_factory=list)     # (t, cx, cy, r)
    jumps: int = 0


class Referee:
    def __init__(self, world, time_limit_s=None):
        self.world = world
        self.time_limit_s = world.spec.time_limit_s if time_limit_s is None else time_limit_s
        self.map_half = max(world.spec.half_x, world.spec.half_y) + 4.0
        self.t = 0.0
        self.running = True
        self.finish_reason = None
        self.robot_xy = (0.0, 0.0)
        self.events = []
        self.score_events = []                 # (t, delta) for the event log
        self.rescued = {}                      # survivor id -> rescue time
        self.rejects = 0
        self.last_report_t = None
        self.still_t = 0.0
        self.idle_t = 0.0
        self.idle_anchor = (0.0, 0.0)
        self.in_contact = False
        self.zone_t = {}
        self.out_t = {}
        self.late = set()
        self.clue_logs = {}
        self.released_for = {}                 # survivor id -> hint id
        self.seen_after_release = {}           # survivor id -> first time in view (<= 60 m, clear)
        self.close_before_release = set()      # survivor id -> within 8 m before its clue existed
        self.record = None
        self.final = None
        self.survivors = world.survivors()
        self.fires = world.fires

    # ------------------------------------------------------------------ public information
    def info(self):
        return {
            "rules_version": "demo-1 (subset of SparkX v1.6)",
            "time_limit_s": self.time_limit_s,
            "rescue_radius_m": RESCUE_RADIUS_M,
            "stop_dwell_s": STOP_DWELL_S,
            "report_tolerance_m": REPORT_TOL_M,
            "report_window_s": REPORT_WINDOW_S,
            "idle_limit_s": IDLE_LIMIT_S,
            "idle_move_m": IDLE_MOVE_M,
            "base_zone_radius_m": BASE_ZONE_M,
            "markers_total": len(self.world.markers),
            "map_half_m": self.map_half,
            "marker_dictionary": "DICT_4X4_100",
            "marker_tag_size_m": 0.825,
            "survivors_total": None,           # hidden, as in the competition
        }

    def status(self):
        return {"running": self.running, "time_left_s": max(0.0, self.time_limit_s - self.t),
                "score": self._score_now(), "rescued": len(self.rescued)}

    def _score_now(self):
        return sum(d for _, d in self.score_events)

    # ------------------------------------------------------------------ clock and physics checks
    def tick(self, t, robot, dt, contact_kind):
        """Called once per simulation step with the true robot state. Never visible to the team."""
        if not self.running:
            return
        self.t = t
        self.robot_xy = (robot.x, robot.y)
        speed = abs(robot.v)
        self.still_t = self.still_t + dt if (speed < 0.05 and abs(robot.w) < 0.1) else 0.0

        moved = np.hypot(robot.x - self.idle_anchor[0], robot.y - self.idle_anchor[1])
        if moved >= IDLE_MOVE_M:
            self.idle_anchor = (robot.x, robot.y)
            self.idle_t = 0.0
        else:
            self.idle_t += dt
            if self.idle_t >= IDLE_LIMIT_S:
                self._event("IDLE", -10.0, "no 0.5 m of movement in 60 s")
                self.idle_t = 0.0

        if contact_kind and not self.in_contact:
            if contact_kind in ("survivor", "mannequin", "decoy"):
                self._event("SURVIVOR_CONTACT", -50.0, f"touched a {contact_kind}")
            else:
                self._event("COLLISION", -10.0, f"contact with {contact_kind}")
        self.in_contact = contact_kind is not None

        for f in self.fires:
            if np.hypot(robot.x - f.x, robot.y - f.y) < f.radius:
                self._add(-2.0 * dt)

        for s in self.survivors:
            if s.id in self.rescued:
                continue
            d = np.hypot(robot.x - s.x, robot.y - s.y)
            clear = line_of_sight((robot.x, robot.y), (s.x, s.y), self.world.rects)
            if d <= RESCUE_RADIUS_M and clear:
                self.zone_t[s.id] = self.zone_t.get(s.id, 0.0) + dt
                self.out_t[s.id] = 0.0
                if self.zone_t[s.id] > REPORT_WINDOW_S and s.id not in self.late:
                    self.late.add(s.id)
                    self._event("LATE_REPORT", 0.0, f"{s.id}: window exceeded (charged at the end)")
            else:
                self.out_t[s.id] = self.out_t.get(s.id, 0.0) + dt
                if self.out_t[s.id] >= ZONE_RESET_S:
                    self.zone_t[s.id] = 0.0
            hint = self.released_for.get(s.id)
            if hint is not None and s.id not in self.seen_after_release:
                if d <= VIEW_RANGE_M and clear:
                    self.seen_after_release[s.id] = t
            if hint is None and d <= CLOSE_BEFORE_M and clear:
                self.close_before_release.add(s.id)

        if t >= self.time_limit_s:
            self.running = False
            self.finish_reason = "TIME_LIMIT"

    def _event(self, kind, delta, detail):
        self.events.append(Event(self.t, kind, delta, detail))
        if delta:
            self._add(delta)

    def _add(self, delta):
        self.score_events.append((self.t, delta))

    # ------------------------------------------------------------------ API used by the team
    def report_survivor(self, x, y, rover_x=None, rover_y=None):
        """x, y: the reported survivor position. rover_x, rover_y: the rover's own map-frame estimate (its TF).

        As in the competition rules, the position error is measured relative to the rover's own estimate,
        so drift of the whole map does not count, only the error of the report relative to the rover.
        """
        if not self.running:
            return {"code": "MISSION_NOT_RUNNING", "success": False, "score_delta": 0, "hints": []}
        if self.last_report_t is not None and self.t - self.last_report_t < REPORT_GAP_S:
            return {"code": "RATE_LIMITED", "success": False, "score_delta": 0, "hints": []}
        self.last_report_t = self.t
        if self.still_t < STOP_DWELL_S:
            return self._reject("NOT_STOPPED", "rover has not been still for 2 s")
        rx, ry = self.robot_xy
        candidates = []
        for s in self.survivors:
            if s.id in self.rescued:
                continue
            if np.hypot(rx - s.x, ry - s.y) <= RESCUE_RADIUS_M and \
                    line_of_sight((rx, ry), (s.x, s.y), self.world.rects):
                candidates.append(s)
        if not candidates:
            return self._reject("NO_SURVIVOR_IN_RANGE", "no un-rescued survivor could be confirmed here")
        s = min(candidates, key=lambda c: np.hypot(rx - c.x, ry - c.y))
        if rover_x is None:
            rover_x, rover_y = rx, ry
        err = float(np.hypot((x - rover_x) - (s.x - rx), (y - rover_y) - (s.y - ry)))
        if err > REPORT_TOL_M:
            return self._reject("NO_SURVIVOR_IN_RANGE", "no un-rescued survivor could be confirmed here")
        return self._confirm(s, err)

    def _reject(self, code, why):
        self.rejects += 1
        delta = -25.0 if self.rejects <= 3 else -50.0
        self._event("RESCUE_REJECTED", delta, f"{code}: {why}")
        return {"code": code, "success": False, "score_delta": delta, "hints": []}

    def _confirm(self, s, err):
        self.rescued[s.id] = self.t
        gain = 100.0 + 20.0 * max(0.0, 1.0 - err)
        self._event("RESCUE_CONFIRMED", gain, f"{s.id} rescued, position error {err:.2f} m")
        hints = []
        clue = self.world.clue_released_by(s.id)
        if clue is not None:
            self.released_for[clue.survivor_id] = clue.hint_id     # keyed by the target the clue points to
            self.clue_logs[clue.hint_id] = ClueLog(hint_id=clue.hint_id, released_at=self.t)
            hints.append(Hint(clue.hint_id, clue.text, clue.marker_id, clue.bearing_deg, clue.distance_m))
        if self.zone_t.get(s.id, 0.0) > REPORT_WINDOW_S:
            self.late.add(s.id)
        return {"code": "CONFIRMED", "success": True, "survivor_id": s.id,
                "score_delta": gain, "hints": hints}

    def publish_clues(self, clues):
        """clues: list of dicts with hint_id, status, search_center (x, y), search_radius_m. Map frame."""
        seen = set()
        for c in clues:
            hid = c.get("hint_id")
            if hid in seen or hid not in self.clue_logs:
                continue                       # only the first entry per hint counts in a message
            seen.add(hid)
            if c.get("status") != "SEARCHING":
                continue
            cx, cy = c["search_center"]
            r = float(c["search_radius_m"])
            log = self.clue_logs[hid]
            if log.publishes:
                _, px, py, _ = log.publishes[-1]
                if np.hypot(cx - px, cy - py) > 3.0:
                    log.jumps += 1
            log.publishes.append((self.t, float(cx), float(cy), r))

    def submit_record(self, record):
        if not self.running and self.finish_reason is not None and self.final is not None:
            return {"accepted": False, "message": "record frozen"}
        self.record = record
        return {"accepted": True, "message": "record stored (the last submission counts)"}

    def end_mission(self, reason="COMPLETED"):
        if not self.running:
            return {"accepted": False, "message": "mission already finished"}
        self.running = False
        in_base = np.hypot(*self.robot_xy) <= BASE_ZONE_M
        self.finish_reason = f"END_MISSION:{reason} ({'in base' if in_base else 'outside base'})"
        if in_base and self.rescued:
            self._event("RETURN_BONUS", 100.0, "EndMission inside the base zone with >= 1 rescue")
        if in_base and len(self.rescued) == len(self.survivors):
            minutes_left = int((self.time_limit_s - self.t) // 60)
            if minutes_left > 0:
                self._event("TIME_BONUS", 5.0 * minutes_left, f"all rescued and home, {minutes_left} full min left")
        return {"accepted": True, "message": self.finish_reason}

    # ------------------------------------------------------------------ scoring at the end
    def finalize(self):
        if self.final is not None:
            return self.final
        self.running = False
        if self.finish_reason is None:
            self.finish_reason = "TIME_LIMIT"
        clue_bonus = self._clue_bonus()
        late_pen = -20.0 * len(self.late)
        map_score, map_detail = self._map_score()
        sem_score, sem_detail = self._semantic_score()
        event_total = self._score_now()
        total = event_total + clue_bonus + late_pen + map_score + sem_score
        self.final = {
            "finish_reason": self.finish_reason,
            "survivors_total": len(self.survivors),
            "rescued": sorted(self.rescued),
            "rejected_reports": self.rejects,
            "collision_and_rescue_events": round(event_total, 1),
            "clue_bonus": clue_bonus,
            "late_reports": sorted(self.late),
            "late_penalty": late_pen,
            "map_score": round(map_score, 1),
            "map_detail": map_detail,
            "semantic_score": round(sem_score, 1),
            "semantic_detail": sem_detail,
            "total": round(total),
            "mission_time_s": round(self.t, 1),
        }
        return self.final

    def _clue_bonus(self):
        bonus = 0.0
        for sid, hint in self.released_for.items():
            if sid not in self.rescued or sid in self.close_before_release:
                continue
            log = self.clue_logs[hint]
            seen = self.seen_after_release.get(sid)
            if seen is None:
                continue
            valid = [p for p in log.publishes if log.released_at <= p[0] < seen]
            if not valid or log.jumps > 1:
                continue
            _, cx, cy, r = valid[-1]
            s = next(x for x in self.survivors if x.id == sid)
            if r <= CLUE_RADIUS_MAX_M and np.hypot(cx - s.x, cy - s.y) <= r + 1.0:
                bonus += 50.0
                # Recorded only in the event list: finalize() adds the bonus to the total itself.
                self.events.append(Event(self.t, "CLUE_BONUS", 50.0, f"{sid} found through {hint}"))
        return bonus

    def _truth_grids(self):
        n, origin = planner.layout(self.map_half)
        xs = origin + (np.arange(n) + 0.5) * MAP_RES
        gx, gy = np.meshgrid(xs, xs, indexing="ij")
        occ = np.zeros((n, n), dtype=bool)
        for x0, y0, x1, y1 in self.world.rects:
            occ |= (gx >= x0) & (gx <= x1) & (gy >= y0) & (gy <= y1)
        n_lab, lab = cv2.connectedComponents((~occ).astype(np.uint8), connectivity=4)
        bi = int((0.0 - origin) / MAP_RES)
        reach = lab == lab[bi, bi]
        return occ, reach

    def _map_score(self):
        """Demo approximation of the map score: coverage x wall precision x free precision, each in [0, 1]."""
        if self.record is None or self.record.get("grid_logodds") is None:
            return 0.0, {"note": "no map submitted"}
        l = np.asarray(self.record["grid_logodds"])
        occ_t, reach = self._truth_grids()
        known = np.abs(l) > 0.2
        t_occ = l > 0.5
        t_free = l < -0.2
        free_truth = reach & ~occ_t
        coverage = float((known & free_truth).sum() / max(free_truth.sum(), 1))
        near_wall = cv2.dilate(occ_t.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        wall_prec = float((t_occ & near_wall).sum() / max(t_occ.sum(), 1))
        free_prec = float((t_free & ~occ_t).sum() / max(t_free.sum(), 1))
        score = 100.0 * coverage * wall_prec * free_prec
        return score, {"coverage": round(coverage, 3), "wall_precision": round(wall_prec, 3),
                       "free_precision": round(free_prec, 3)}

    def _semantic_score(self):
        """Demo approximation: 50 x (mean of marker and survivor recall) x precision."""
        if self.record is None:
            return 0.0, {"note": "no record submitted"}
        markers = {m.id: (m.x, m.y) for m in self.world.markers}
        listed_markers = self.record.get("markers", [])
        found_m = {mid for mid, mx, my in listed_markers
                   if mid in markers and np.hypot(mx - markers[mid][0], my - markers[mid][1]) <= 2.0}
        listed_surv = self.record.get("survivors", [])
        true_listed, matched = 0, set()
        for rec in listed_surv:
            for s in self.survivors:
                if s.id not in matched and np.hypot(rec["x"] - s.x, rec["y"] - s.y) <= 2.0:
                    matched.add(s.id)
                    true_listed += 1
                    break
        listed = len(listed_markers) + len(listed_surv)
        true_listed += len(found_m)
        precision = true_listed / listed if listed else 0.0
        recall_m = len(found_m) / max(len(markers), 1)
        recall_s = len(matched) / max(len(self.survivors), 1)
        score = 50.0 * 0.5 * (recall_m + recall_s) * precision
        return score, {"marker_recall": round(recall_m, 2), "survivor_recall": round(recall_s, 2),
                       "precision": round(precision, 2)}
