"""Turn a simulation snapshot into what the front end may show: only what the rover knows.

Nothing here reads true positions. The map is the rover's own grid, reduced to a small string per row so a
frame stays small enough to stream twice a second.
"""
import numpy as np

from team import planner

MAP_CELLS = 96          # the drawn map is at most this many cells wide


def encode_grid(logodds):
    """Rows (top = far +y) of '0' unknown, '1' free, '2' wall, reduced by block so walls are never lost."""
    g = logodds.T                                    # rows = y, columns = x
    n = g.shape[0]
    f = max(1, int(np.ceil(n / MAP_CELLS)))
    m = n // f * f
    occ = (g[:m, :m] > 0.5).reshape(m // f, f, m // f, f).any(axis=(1, 3))
    free = (g[:m, :m] < -0.2).reshape(m // f, f, m // f, f).any(axis=(1, 3))
    cell = np.zeros(occ.shape, dtype=np.uint8)
    cell[free] = 1
    cell[occ] = 2                                    # a wall anywhere in the block wins
    rows = ["".join(map(str, r)) for r in cell[::-1]]   # flip: first row is the top (largest y)
    return {"rows": rows, "cell": float(f * planner.RES), "x0": float(planner.ORIGIN),
            "y0": float(planner.ORIGIN), "n": int(occ.shape[1]), "m": int(occ.shape[0])}


def build(snap):
    mem = snap["memory"]
    world = snap["world"]
    markers_seen = [{"id": int(mid), "x": round(m["x"], 2), "y": round(m["y"], 2)}
                    for mid, m in mem.markers.items()]
    located = [{"x": round(r["x"], 2), "y": round(r["y"], 2)} for r in mem.survivors
               if r["status"] == "RESCUED" or r["n"] >= 2]
    rescued = sum(1 for r in mem.survivors if r["status"] == "RESCUED")
    fires = [{"x": round(x, 2), "y": round(y, 2)} for x, y, _ in mem.fires]
    circle = None
    from team.interfaces import Hint
    for hid, st in snap["clue_status"].items():
        if st != "SEARCHING":
            continue
        clue = next((c for c in world.clues if c.hint_id == hid), None)
        if clue is not None and clue.marker_id in mem.markers:
            res = mem.resolve_clue(Hint(hid, "", clue.marker_id, clue.bearing_deg, clue.distance_m))
            if res is not None:
                (cx, cy), r = res
                circle = {"x": round(cx, 2), "y": round(cy, 2), "r": r, "hint": hid}
    clues = [{"hint": hid, "status": st} for hid, st in snap["clue_status"].items()]
    est = snap["est"]
    return {
        "type": "frame",
        "t": round(snap["t"], 1),
        "time_limit": snap["time_limit"],
        "state": snap["state"],
        "score": round(snap["score"]),
        "rescued": rescued,
        "rover": {"x": round(est.x, 2), "y": round(est.y, 2), "th": round(est.th, 3)},
        "map": encode_grid(snap["grid"]),
        "markers": markers_seen,
        "located": located,
        "fires": fires,
        "clue_circle": circle,
        "clues": clues,
        "events": [{"src": src.strip(), "text": msg} for src, msg in snap["new_events"]],
    }


def static_setup(world):
    """Once per mission: what the page needs to draw the arena and the base. Public information only."""
    sp = world.spec
    return {"type": "setup", "arena": {"half_x": sp.half_x, "half_y": sp.half_y},
            "streets": {"x": [-sp.sx, 0.0, sp.sx], "y": [-sp.sy, 0.0, sp.sy]},
            "size": sp.size, "difficulty": sp.difficulty, "lighting": sp.lighting,
            "time_limit": sp.time_limit_s, "name": world.public_info()["name"]}
