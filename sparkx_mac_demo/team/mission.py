"""Mission state machine (team code, the demo's mission.py).

States
  EXPLORE         frontier exploration on the lidar grid; inside a clue search circle when one is active
  LOOK            one full turn in place so the camera sweeps the area
  INVESTIGATE     drive to a standoff point 1.5 m from a survivor candidate
  DWELL           stop, stay still for 2.5 s, re-check the candidate, then report it to the referee
  RETURN          plan to the base, submit the record, end the mission inside the base zone
  DONE            mission ended

Priorities: a verified candidate beats exploration; a rescue releases a clue; time left decides RETURN.
"""
import math

from .control import pure_pursuit
from .params import PARAMS

VISIT_EXPIRY_S = 90.0            # a looked-at frontier may be looked at again after this long
from . import planner
from .planner import astar


class Mission:
    def __init__(self, api, info, memory, grid):
        self.api = api
        self.info = info
        self.mem = memory
        self.grid = grid
        self.state = "EXPLORE"
        self.return_state = "EXPLORE"
        self.events = []                 # (t, text) for the run log
        self.goal = None
        self.path = None
        self.replan_t = -1e9
        self.visited = []                # (x, y) frontier goals already handled
        self.spin_until = 0.0
        self.cand = None
        self.inv_started = 0.0
        self.dwell_t = 0.0
        self.hints = {}                  # hint_id -> Hint received from the referee
        self.clue_status = {}            # hint_id -> PENDING | SEARCHING | RESOLVED | UNRESOLVED
        self.clue = None                 # the active search circle, if any
        self.return_t = None
        self.done = False
        self._prog_pos = None            # stuck detection: where the rover was when it last made progress
        self._prog_t = 0.0
        self.recover_until = 0.0

    # ------------------------------------------------------------------ bookkeeping
    def _set(self, t, state, why=""):
        if state != self.state:
            self.events.append((t, f"{self.state} -> {state} {why}".rstrip()))
        self.state = state

    def _publish(self):
        out = []
        for hid in self.hints:
            d = {"hint_id": hid, "status": self.clue_status[hid]}
            if self.clue_status[hid] == "SEARCHING" and self.clue is not None and self.clue["hid"] == hid:
                d["search_center"] = self.clue["centre"]
                d["search_radius_m"] = self.clue["radius"]
            out.append(d)
        self.api.publish_clues(out)

    def receive_hint(self, t, hint):
        if hint.hint_id not in self.hints:
            self.hints[hint.hint_id] = hint
            self.clue_status[hint.hint_id] = "PENDING"
            self.events.append((t, f"clue {hint.hint_id} received: {hint.text}"))

    def _activate_clue(self, t):
        if self.clue is not None:
            return
        for hid in sorted(self.hints):
            if self.clue_status[hid] != "PENDING":
                continue
            r = self.mem.resolve_clue(self.hints[hid])
            if r is None:
                continue                  # the named marker has not been seen yet: keep exploring
            centre, radius = r
            self.clue = {"hid": hid, "centre": centre, "radius": radius, "t0": t, "centre_done": False}
            self.clue_status[hid] = "SEARCHING"
            self._publish()
            self.events.append((t, f"clue {hid}: search circle at ({centre[0]:.1f}, {centre[1]:.1f}) r={radius} m"))
            return

    def _resolve_clue(self, t, status, why):
        if self.clue is None:
            return
        hid = self.clue["hid"]
        self.clue_status[hid] = status
        self.clue = None
        self._publish()
        self.events.append((t, f"clue {hid} {status}: {why}"))

    # ------------------------------------------------------------------ helpers
    def _candidate_ready(self):
        return bool(self.mem.candidates_ready())

    def _drive_to(self, t, pose, goal):
        """Plan (replanning every few seconds) and follow. Returns (v, w, 'driving'|'arrived'|'failed')."""
        if self.goal != goal or self.path is None or t - self.replan_t > PARAMS["replan_period_s"]:
            self.goal = goal
            self.replan_t = t
            blocked = self.grid.blocked_for_planning(self.mem.keepouts(), pose)
            self.path = astar(blocked, (pose.x, pose.y), goal)
            if self.path is None:                    # goal itself unreachable (unknown or blocked): nearest free cell
                alt = self.grid.nearest_free(blocked, goal, max_r=5.0)
                if alt is not None:
                    self.path = astar(blocked, (pose.x, pose.y), alt)
            if self.path is None:
                return 0.0, 0.0, "failed"
        v, w, arrived = pure_pursuit(pose, self.path)
        if arrived:
            return 0.0, 0.0, "arrived"
        return v, w, "driving"

    def _pick_frontier(self, pose, restrict=None, t=0.0):
        blocked = self.grid.blocked_for_planning(self.mem.keepouts(), pose)
        best = None
        for cx, cy, size, _ in self.grid.frontiers(blocked):
            # a frontier we looked at recently is skipped; after VISIT_EXPIRY_S it may be looked at again
            if any(math.hypot(cx - vx, cy - vy) < 2.0 and t - vt < VISIT_EXPIRY_S for vx, vy, vt in self.visited):
                continue
            if restrict is not None and math.hypot(cx - restrict[0][0], cy - restrict[0][1]) > restrict[1]:
                continue
            score = math.hypot(cx - pose.x, cy - pose.y) - 0.05 * min(size, 200)
            if best is None or score < best[0]:
                best = (score, cx, cy)
        return None if best is None else (best[1], best[2])

    # ------------------------------------------------------------------ main step
    def step(self, t, pose):
        if self.done:
            return 0.0, 0.0
        self._activate_clue(t)
        left = self.api.status()["time_left_s"]
        reserve = math.hypot(pose.x, pose.y) / PARAMS["cruise_speed_mps"] + PARAMS["return_margin_s"]
        if self.state not in ("RETURN", "DONE") and left < reserve:
            self._set(t, "RETURN", f"time budget ({left:.0f} s left, {reserve:.0f} s needed)")
            self.return_t = t
        rec = self._stuck_check(t, pose)
        if rec is not None:
            return rec
        handler = {"EXPLORE": self._s_explore, "LOOK": self._s_look, "INVESTIGATE": self._s_investigate,
                   "DWELL": self._s_dwell, "RETURN": self._s_return}[self.state]
        return handler(t, pose)

    def _stuck_check(self, t, pose):
        """No progress for 15 s while driving: drop the goal, back away for 2 s, then carry on."""
        if self.state == "RECOVER":
            if t >= self.recover_until:
                self._prog_pos, self._prog_t = (pose.x, pose.y), t
                self._set(t, "EXPLORE", "recovered")
                return None
            return -0.4, 0.0
        if self._prog_pos is None or math.hypot(pose.x - self._prog_pos[0], pose.y - self._prog_pos[1]) >= 0.4:
            self._prog_pos, self._prog_t = (pose.x, pose.y), t
            return None
        driving = self.state in ("EXPLORE", "INVESTIGATE", "RETURN") and self.goal is not None
        if driving and t - self._prog_t > 15.0:
            if self.goal is not None and self.state == "EXPLORE":
                self.visited.append((self.goal[0], self.goal[1], t))
            if self.state == "INVESTIGATE":
                self._abandon(t, "rover stuck")
            self.goal = None
            self.path = None
            self.recover_until = t + 2.0
            self._set(t, "RECOVER", "stuck for 15 s: backing away")
            return -0.4, 0.0
        return None

    def _s_explore(self, t, pose):
        if self._candidate_ready():
            return self._begin_investigate(t, pose)
        restrict = (self.clue["centre"], self.clue["radius"]) if self.clue else None
        if self.clue and t - self.clue["t0"] > PARAMS["clue_timeout_s"]:
            self._resolve_clue(t, "UNRESOLVED", "time limit for the search area")
            restrict = None
        if self.clue is not None and not self.clue["centre_done"] and self.goal is None:
            self.clue["centre_done"] = True          # first go to the middle of the search circle and look
            self.goal = self.clue["centre"]
        if self.goal is None:
            f = self._pick_frontier(pose, restrict, t)
            if f is None:
                if self.clue is not None:
                    if not self.clue["centre_done"]:
                        self.clue["centre_done"] = True
                        self.goal = self.clue["centre"]
                    else:
                        self._resolve_clue(t, "UNRESOLVED", "search area explored, nobody found")
                        return 0.0, 0.0
                else:
                    self._set(t, "RETURN", "no frontiers left")
                    self.return_t = t
                    return self._s_return(t, pose)
            else:
                self.goal = f
        v, w, st = self._drive_to(t, pose, self.goal)
        if st == "arrived":
            self.visited.append((self.goal[0], self.goal[1], t))
            self.goal = None
            self.return_state = "EXPLORE"
            self.spin_until = t + PARAMS["look_spin_s"]
            self._set(t, "LOOK", "at frontier")
            return 0.0, 0.0
        if st == "failed":
            self.visited.append((self.goal[0], self.goal[1], t))
            self.goal = None
            return 0.0, 0.0
        return v, w

    def _s_look(self, t, pose):
        if self._candidate_ready():
            return self._begin_investigate(t, pose)
        if t >= self.spin_until:
            self._set(t, self.return_state)
            return 0.0, 0.0
        return 0.0, 1.0

    def _begin_investigate(self, t, pose):
        rec = self.mem.candidates_ready()[0]
        rec["attempts"] += 1
        self.cand = rec
        self.inv_started = t
        self.goal = None
        self.path = None
        self._set(t, "INVESTIGATE", f"{rec['id']} seen {rec['n']} times at ({rec['x']:.1f}, {rec['y']:.1f})")
        return self._s_investigate(t, pose)

    def _s_investigate(self, t, pose):
        rec = self.cand
        if t - self.inv_started > PARAMS["investigate_timeout_s"]:
            return self._abandon(t, "approach timed out")
        dist = self._range_to(rec, pose, t)
        if dist <= 1.9:
            self.dwell_t = t
            self._set(t, "DWELL", f"{rec['id']} at {dist:.2f} m")
            return 0.0, 0.0
        if self.goal is None:
            dist = max(dist, 0.01)
            ux, uy = (pose.x - rec["x"]) / dist, (pose.y - rec["y"]) / dist
            standoff = (rec["x"] + PARAMS["standoff_m"] * ux, rec["y"] + PARAMS["standoff_m"] * uy)
            self.goal = standoff
        v, w, st = self._drive_to(t, pose, self.goal)
        if st == "failed":
            return self._abandon(t, "no path to a standoff point")
        if st == "arrived":
            self.dwell_t = t
            self._set(t, "DWELL", f"{rec['id']} (standoff)")
            return 0.0, 0.0
        return v, w

    def _range_to(self, rec, pose, t):
        """Distance to the candidate. The camera's own range (fresh detection) beats the map estimate."""
        if "local" in rec and t - rec["last_seen"] < 1.5:
            return math.hypot(*rec["local"])
        return math.hypot(rec["x"] - pose.x, rec["y"] - pose.y)

    def _s_dwell(self, t, pose):
        rec = self.cand
        if t - self.dwell_t < PARAMS["dwell_s"]:
            return 0.0, 0.0
        if t - rec["last_seen"] > 1.5:
            return self._abandon(t, "not seen again on the approach")
        if self._range_to(rec, pose, t) > 1.95:      # the camera says we are not yet in the 2 m zone
            self.goal = None
            self._set(t, "INVESTIGATE", f"{rec['id']} still out of range, closing in")
            return 0.0, 0.0
        # Report the position relative to the rover's own estimate: the offset seen by the camera, rotated into
        # the map frame using the current pose. Map drift then cancels, as the rules intend.
        if "local" in rec:
            lx, ly = rec["local"]
            rx = pose.x + lx * math.cos(pose.th) - ly * math.sin(pose.th)
            ry = pose.y + lx * math.sin(pose.th) + ly * math.cos(pose.th)
        else:
            rx, ry = rec["x"], rec["y"]
        res = self.api.report_survivor(rx, ry, pose.x, pose.y)
        if res["code"] == "RATE_LIMITED":               # not judged: keep still and try again shortly
            return 0.0, 0.0
        if res["success"]:
            rec["status"] = "RESCUED"
            rec["rescued_as"] = res.get("survivor_id")
            self.events.append((t, f"RESCUED {rec['id']} = {rec['rescued_as']} (+{res['score_delta']:.0f})"))
            for h in res["hints"]:
                self.receive_hint(t, h)
            if self.clue is not None and math.hypot(rec["x"] - self.clue["centre"][0],
                                                    rec["y"] - self.clue["centre"][1]) <= self.clue["radius"] + 1.0:
                self._resolve_clue(t, "RESOLVED", f"rescued {rec['rescued_as']} inside the search circle")
        else:
            rec["status"] = "CANDIDATE" if rec["attempts"] < 2 else "REJECTED"
            self.events.append((t, f"report on {rec['id']} rejected: {res['code']} ({res['score_delta']:+.0f})"))
        self.cand = None
        self.goal = None
        self._set(t, "EXPLORE", "report answered")
        return 0.0, 0.0

    def _abandon(self, t, why):
        rec = self.cand
        if rec is not None:
            rec["status"] = "CANDIDATE" if rec["attempts"] < 2 else "UNREACHABLE"
        self.cand = None
        self.goal = None
        self.path = None
        self._set(t, "EXPLORE", f"abandoned candidate: {why}")
        return 0.0, 0.0

    def _s_return(self, t, pose):
        if self.return_t is None:
            self.return_t = t
        in_base = math.hypot(pose.x, pose.y) <= PARAMS["base_zone_goal_m"]   # estimate; the base zone is 3 m
        too_long = t - self.return_t > 240.0
        if in_base or too_long:
            self.api.submit_record(self._record())
            self.api.end_mission("COMPLETED")
            self.done = True
            self._set(t, "DONE", "in base" if in_base else "return timed out; ended outside base")
            return 0.0, 0.0
        v, w, st = self._drive_to(t, pose, (0.0, 0.0))
        if st == "failed":
            if not getattr(self, "_noroute_logged", False):
                self._noroute_logged = True
                self.events.append((t, f"no route to base from ({pose.x:.1f}, {pose.y:.1f}); turning to look"))
            return 0.0, 0.5                # no plan to base yet: turn and look for a route
        return v, w

    def _record(self):
        return self.mem.record(self.grid.l.copy(), PARAMS["grid_res_m"], planner.ORIGIN)
