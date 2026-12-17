"""Snapshot -> topic messages, named after the SparkX interfaces (docs/INTERFACES.md of the competition kit).

Two audiences, two namespaces:
  * team-visible topics carry only what the rover knows (its map, its memory, its clues, its state);
  * /organiser/ground_truth carries the truth (track, people, fires). It exists for the organiser view only.

Type strings are JSON labels: 'sparkx/...' names mirror the competition message definitions. This is not a
ROS 2 type registry. The bridge is read-only and serves the viewer on 127.0.0.1.
"""
import base64
import re

import cv2
import numpy as np

from web.snapshot import encode_grid

TOPICS = {
    "status": ("/sparkx/mission/status", "sparkx/MissionStatus"),
    "events": ("/sparkx/mission/events", "sparkx/MissionEvent"),
    "hints": ("/sparkx/mission/hints", "sparkx/Hint"),
    "behavior": ("/team/behavior_state", "sparkx/BehaviorState"),
    "clues": ("/team/clues", "sparkx/ClueArray"),
    "semantic": ("/team/semantic_map", "sparkx/SemanticMap"),
    "map": ("/map", "sparkx/CompactGrid"),
    "rgb": ("/camera/color/compressed", "sensor_msgs/CompressedImage"),
    "thermal": ("/thermal/compressed", "sensor_msgs/CompressedImage"),
    "truth": ("/organiser/ground_truth", "sparkx/GroundTruth"),
}
THERMAL_RANGE_K = (290.0, 330.0)            # same palette range as the competition dashboard
THERMAL_LUT = np.array([[0, 0, 0], [70, 10, 110], [190, 30, 60], [240, 110, 20], [250, 210, 50], [255, 255, 245]],
                       dtype=np.float32)
_EVENT = re.compile(r"^(?P<type>[A-Z_]+)(?: (?P<delta>[+-]\d+))?(?: (?P<rest>.*))?$")


def _jpeg_b64(bgr, quality=70):
    ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return base64.b64encode(buf.tobytes()).decode() if ok else ""


def thermal_bgr(kelvin):
    lo, hi = THERMAL_RANGE_K
    x = np.clip((kelvin - lo) / (hi - lo), 0, 1) * (len(THERMAL_LUT) - 1)
    i = np.minimum(x.astype(int), len(THERMAL_LUT) - 2)
    f = (x - i)[..., None]
    rgb = THERMAL_LUT[i] * (1 - f) + THERMAL_LUT[i + 1] * f
    return rgb[..., ::-1].astype(np.uint8)


def _events(new_events, t):
    out = []
    for src, text in new_events:
        m = _EVENT.match(text.strip()) if src.strip() == "REF" else None
        if m:
            out.append({"t": round(t, 1), "source": "referee", "type": m["type"],
                        "score_delta": int(m["delta"] or 0), "description": m["rest"] or ""})
        else:
            out.append({"t": round(t, 1), "source": "team", "type": "TEAM",
                        "score_delta": 0, "description": text})
    return out


def team_messages(snap):
    """The topics any team-facing subscriber may see."""
    mem, world = snap["memory"], snap["world"]
    t = snap["t"]
    msgs = {}
    msgs["status"] = {"state": snap["state"], "time_left_s": round(snap["status"]["time_left_s"], 1),
                      "time_limit_s": snap["time_limit"], "score": round(snap["status"]["score"]),
                      "rescued": snap["status"]["rescued"], "running": snap["status"]["running"]}
    msgs["behavior"] = {"state": snap["state"], "detail": "",
                        "target": {"x": round(snap["est"].x, 2), "y": round(snap["est"].y, 2)},
                        "heading_rad": round(snap["est"].th, 3)}
    clue_msgs, hint_msgs = [], []
    from team.interfaces import Hint
    for hid, st in snap["clue_status"].items():
        clue = next((c for c in world.clues if c.hint_id == hid), None)
        if clue is None:
            continue
        hint_msgs.append({"hint_id": hid, "text": clue.text, "marker_id": clue.marker_id,
                          "marker_bearing_deg": clue.bearing_deg, "marker_distance_m": clue.distance_m,
                          "relation": clue.relation})
        entry = {"hint_id": hid, "status": st}
        if st == "SEARCHING" and clue.marker_id in mem.markers:
            res = mem.resolve_clue(Hint(hid, "", clue.marker_id, clue.bearing_deg, clue.distance_m))
            if res is not None:
                (cx, cy), r = res
                entry.update(search_center={"x": round(cx, 2), "y": round(cy, 2)}, search_radius_m=r)
        clue_msgs.append(entry)
    msgs["hints"] = hint_msgs
    msgs["clues"] = {"clues": clue_msgs}
    msgs["semantic"] = {"objects": (
        [{"id": r["id"], "kind": "survivor", "x": round(r["x"], 2), "y": round(r["y"], 2),
          "observations": r["n"], "status": r["status"]} for r in mem.survivors]
        + [{"id": f"marker-{mid}", "kind": "marker", "x": round(m["x"], 2), "y": round(m["y"], 2),
            "observations": m["n"], "status": "CONFIRMED"} for mid, m in mem.markers.items()]
        + [{"id": f"fire-{i}", "kind": "fire", "x": round(x, 2), "y": round(y, 2), "observations": n,
            "status": "HAZARD"} for i, (x, y, n) in enumerate(mem.fires)])}
    msgs["map"] = encode_grid(snap["grid"])
    frame = snap.get("frame")
    if frame is not None:
        msgs["rgb"] = {"format": "jpeg", "data": _jpeg_b64(cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR))}
        msgs["thermal"] = {"format": "jpeg", "data": _jpeg_b64(thermal_bgr(frame.thermal_k))}
    msgs["events"] = _events(snap["new_events"], t)
    return msgs


def organiser_message(snap):
    world = snap["world"]
    track = [[round(a, 2), round(b, 2), round(c, 2), round(d, 3)] for a, b, c, d in snap["truth_track"][-1200:]]
    return {
        "track": track,
        "survivors": [{"id": s.id, "x": round(s.x, 2), "y": round(s.y, 2), "rescued": s.id in snap["rescued_ids"]}
                      for s in world.survivors()],
        "mannequins": [{"id": p.id, "x": round(p.x, 2), "y": round(p.y, 2)} for p in world.people if p.kind == "mannequin"],
        "heat_sources": [{"kind": d.kind, "x": round(d.x, 2), "y": round(d.y, 2)} for d in world.decoys],
        "fires": [{"x": f.x, "y": f.y, "radius": f.radius} for f in world.fires],
        "markers": [{"id": m.id, "x": m.x, "y": m.y} for m in world.markers],
        "clues": [{"hint_id": c.hint_id, "target": c.survivor_id, "released_by": c.released_by,
                   "relation": c.relation, "text": c.text} for c in world.clues],
        "rects": [[round(float(v), 2) for v in r] for r in world.rects],
        "time_limit_s": snap["time_limit"],
    }
