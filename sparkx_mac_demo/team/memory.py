"""Semantic memory and clue resolution (team code).

Fuses repeated detections into one record per object, keeps survivors, markers and fire hazards in the map
frame, and turns a clue into a search circle.
"""
import math

from .params import PARAMS

START_HEADING_ENU_RAD = 0.0       # the demo's map frame is the start frame with x forward at start


class SemanticMemory:
    def __init__(self):
        self.survivors = []        # dicts: id, x, y, n, status, last_seen, attempts
        self.markers = {}          # marker id -> dict(x, y, n)
        self.fires = []            # (x, y)
        self._next = 1

    # ---------------------------------------------------------------- fusion
    def ingest(self, detections, t):
        for d in detections:
            if d.kind == "survivor":
                self._fuse_survivor(d, t)
            elif d.kind == "marker":
                self._fuse_marker(d)
            elif d.kind == "fire":
                self._fuse_fire(d)

    def _fuse_survivor(self, d, t):
        best, best_dist = None, math.inf
        for r in self.survivors:
            dist = math.hypot(r["x"] - d.x, r["y"] - d.y)
            # Survivors are never closer than 7 m to each other (RULES section 6), so a detection within 6 m of a
            # rescued person is that person again, even with map drift. Others use the normal fusion radius.
            limit = PARAMS["rescued_match_radius_m"] if r["status"] == "RESCUED" else PARAMS["fuse_radius_m"]
            if dist <= limit and dist < best_dist:
                best, best_dist = r, dist
        if best is None:
            best = {"id": f"cand-{self._next:02d}", "x": d.x, "y": d.y, "n": 0, "status": "CANDIDATE",
                    "last_seen": t, "attempts": 0, "rescued_as": None}
            self._next += 1
            self.survivors.append(best)
        if best["status"] == "RESCUED":
            best["last_seen"] = t
            return
        n = best["n"]
        best["x"] = (best["x"] * n + d.x) / (n + 1)          # running mean of the observations
        best["y"] = (best["y"] * n + d.y) / (n + 1)
        best["n"] = n + 1
        best["last_seen"] = t
        if "local" in d.extra:
            best["local"] = d.extra["local"]         # latest robot-frame offset: used for the report

    def _fuse_marker(self, d):
        mid = d.extra["marker_id"]
        m = self.markers.get(mid)
        if m is None:
            self.markers[mid] = {"x": d.x, "y": d.y, "n": 1}
        else:
            m["x"] = (m["x"] * m["n"] + d.x) / (m["n"] + 1)
            m["y"] = (m["y"] * m["n"] + d.y) / (m["n"] + 1)
            m["n"] += 1

    def _fuse_fire(self, d):
        """One record per fire. Position estimates drift between viewpoints, so a fire within 6 m of a known
        one is the same fire; the stored position is the running mean."""
        for k, (fx, fy, n) in enumerate(self.fires):
            if math.hypot(fx - d.x, fy - d.y) < 6.0:
                self.fires[k] = ((fx * n + d.x) / (n + 1), (fy * n + d.y) / (n + 1), n + 1)
                return
        self.fires.append((d.x, d.y, 1))

    # ---------------------------------------------------------------- queries
    def candidates_ready(self):
        """Survivor candidates seen often enough to approach, most-observed first."""
        ready = [r for r in self.survivors
                 if r["status"] == "CANDIDATE" and r["n"] >= PARAMS["confirm_obs"] and r["attempts"] < 2]
        return sorted(ready, key=lambda r: -r["n"])

    def keepouts(self):
        return [(x, y, PARAMS["fire_keepout_m"]) for x, y, _ in self.fires]

    def resolve_clue(self, hint):
        """Turn a clue into a search circle (centre, radius) in the map frame, or None if the marker is unseen.

        Interface formula: a = pi/2 - bearing - start_heading, point = marker + distance * (cos a, sin a).
        """
        m = self.markers.get(hint.marker_id)
        if m is None:
            return None
        a = math.pi / 2 - math.radians(hint.bearing_deg) - START_HEADING_ENU_RAD
        cx = m["x"] + hint.distance_m * math.cos(a)
        cy = m["y"] + hint.distance_m * math.sin(a)
        return (cx, cy), PARAMS["search_radius_m"]

    # ---------------------------------------------------------------- what the team hands in
    def record(self, grid_logodds, grid_res, grid_origin):
        survivors = [{"id": r["id"], "x": r["x"], "y": r["y"], "status": r["status"]}
                     for r in self.survivors if r["status"] in ("RESCUED",) or
                     (r["status"] == "CANDIDATE" and r["n"] >= PARAMS["confirm_obs"])]
        markers = [(mid, m["x"], m["y"]) for mid, m in self.markers.items()]
        return {"grid_logodds": grid_logodds, "grid_res": grid_res, "grid_origin": grid_origin,
                "survivors": survivors, "markers": markers}
