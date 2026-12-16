#!/usr/bin/env python3
"""Export mission replay data for the viewer (viewer/, React) from run directories.

Usage: python3 scripts/export_replay.py runs/<id> [more runs...] [-o viewer/public/runs] [--no-truth]
Writes <mission_id>.json per run and updates index.json in the output directory.

Reads only what the mission wrote: semantic_memory.json, mission_summary.json and the saved map
(map.pgm or map.png + map.yaml). Ground-truth object positions are taken from the world generator
for comparison in the report only (runtime nodes never read them); --no-truth leaves them out.
If a run directory has truth.json (a generated evaluation world, copied there after the mission ended), the true
positions come from that file instead.
Needs numpy and Pillow.
"""
import argparse
import base64
import importlib.util
import io
import json
import os
import re
import sys

import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(ROOT, "src", "resq_simulation", "worlds", "generate_world.py")


def load_map(run):
    meta = {}
    for line in open(os.path.join(run, "map.yaml")):
        k, _, v = line.partition(":")
        meta[k.strip()] = v.strip()
    img = Image.open(os.path.join(run, meta["image"])).convert("L")
    origin = [float(x) for x in meta["origin"].strip("[]").split(",")]
    res = float(meta["resolution"])
    known = np.argwhere(np.asarray(img) != 205)  # 205 = never observed
    if known.size:  # crop to the observed area plus a margin; row 0 is the map's top (largest y)
        pad = 12
        r0, c0 = np.maximum(known.min(axis=0) - pad, 0)
        r1, c1 = np.minimum(known.max(axis=0) + pad + 1, [img.height, img.width])
        origin[0] += c0 * res
        origin[1] += (img.height - r1) * res
        img = img.crop((int(c0), int(r0), int(c1), int(r1)))
    buf = io.BytesIO()
    img.save(buf, format="PNG", optimize=True)
    return {"png": base64.b64encode(buf.getvalue()).decode(), "w": img.width, "h": img.height,
            "res": res, "ox": origin[0], "oy": origin[1]}


def ground_truth():
    spec = importlib.util.spec_from_file_location("resq_world", WORLD)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    out = [{"name": n.replace("_", " "), "kind": "PERSON", "x": x, "y": y} for n, x, y, _ in mod.SURVIVORS]
    out.append({"name": "red tank", "kind": "RED_TANK", "x": mod.RED_TANK[0], "y": mod.RED_TANK[1]})
    out.append({"name": "blue container", "kind": "BLUE_CONTAINER", "x": mod.BLUE_CONTAINER[0],
                "y": mod.BLUE_CONTAINER[1]})
    return out


def run_truth(run):
    """True positions from <run>/truth.json when it exists (generated worlds), else None."""
    path = os.path.join(run, "truth.json")
    if not os.path.exists(path):
        return None
    doc = json.load(open(path))
    out = [{"name": s["name"].replace("_", " "), "kind": "PERSON", "x": s["x"], "y": s["y"]}
           for s in doc.get("survivors", [])]
    out += [{"name": lm["name"].replace("_", " "), "kind": lm["label"], "x": lm["x"], "y": lm["y"]}
            for lm in doc.get("landmarks", [])]
    return out


def collect(run, truth):
    mem = json.load(open(os.path.join(run, "semantic_memory.json")))
    summ = json.load(open(os.path.join(run, "mission_summary.json")))
    events = sorted(mem["mission_events"], key=lambda e: e["stamp"])
    goals, focus = [], []
    for e in events:
        if e["event_type"] == "NAV_RESULT":
            d = json.loads(e["detail"])
            goals.append({"t": e["stamp"], "purpose": d["purpose"], "ok": d["succeeded"],
                          "x": d["goal"][0], "y": d["goal"][1]})
        m = re.search(r"exploring unmapped part of clue region \(r=([\d.]+) m\)", e["detail"])
        if m:
            focus.append({"t": e["stamp"], "r": float(m.group(1))})
    clue_targets = {}
    for e in events:
        if e["event_type"] == "CLUE_RESOLVED_TO_LANDMARK":
            clue_targets[e["entity_id"]] = {"t": e["stamp"], **json.loads(e["detail"])}
    lms = {lm["id"]: lm for lm in mem["landmarks"]}
    clues = []
    for c in mem["clues"]:
        tgt = clue_targets.get(c["clue_id"])
        lm = lms.get(tgt["landmark_id"]) if tgt else None
        clues.append({"id": c["clue_id"], "status": c["status"], "relation": c["spatial_relation"],
                      "landmark_type": c["landmark_type"], "radius": c["search_radius_m"],
                      "received": c.get("received_at"), "resolved_at": tgt["t"] if tgt else None,
                      "landmark": tgt["landmark_id"] if tgt else None,
                      "predates": tgt["landmark_predates_clue"] if tgt else None,
                      "x": lm["pose"]["x"] if lm else None, "y": lm["pose"]["y"] if lm else None})
    end = max([summ["state_history"][-1]["t"]] + [e["stamp"] for e in events])
    return {
        "mission": mem["mission_id"], "end": end, "summary": {k: v for k, v in summ.items() if k != "state_history"},
        "states": summ["state_history"],
        "poses": [{"t": p["stamp"], "x": p["x"], "y": p["y"], "yaw": p.get("yaw", 0.0)} for p in mem["visited_poses"]],
        "events": [{"t": e["stamp"], "type": e["event_type"], "id": e["entity_id"], "detail": e["detail"]}
                   for e in events],
        "survivors": [{"id": s["id"], "x": s["pose"]["x"], "y": s["pose"]["y"], "first": s["first_seen"],
                       "status": s["status"], "obs": s["observation_count"], "conf_id": s.get("confirmation_id")}
                      for s in mem["survivors"]],
        "landmarks": [{"id": lm["id"], "type": lm["type"], "x": lm["pose"]["x"], "y": lm["pose"]["y"],
                       "first": lm["first_seen"], "status": lm["status"], "obs": lm["observation_count"]}
                      for lm in mem["landmarks"]],
        "clues": clues, "goals": goals, "focus": focus, "truth": truth,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", help="run directories (runs/<id> or docs/evidence/<id>)")
    ap.add_argument("-o", "--out", default=os.path.join(ROOT, "viewer", "public", "runs"))
    ap.add_argument("--no-truth", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    truth = [] if a.no_truth else ground_truth()
    index_path = os.path.join(a.out, "index.json")
    index = {r["id"]: r for r in (json.load(open(index_path)) if os.path.exists(index_path) else [])}
    for run in a.runs:
        missing = [f for f in ("semantic_memory.json", "mission_summary.json", "map.yaml")
                   if not os.path.exists(os.path.join(run, f))]
        if missing:
            print(f"skip {run}: missing {', '.join(missing)}")
            continue
        own = None if a.no_truth else run_truth(run)
        data = collect(run, truth if own is None else own)
        data["map"] = load_map(run)
        mid = data["mission"]
        if not re.fullmatch(r"[A-Za-z0-9_-]+", mid):
            print(f"skip {run}: mission id {mid!r} is not a plain name")
            continue
        out = os.path.join(a.out, f"{mid}.json")
        with open(out, "w") as fh:
            json.dump(data, fh, separators=(",", ":"))
        s = data["summary"]
        index[mid] = {"id": mid, "folder": os.path.basename(os.path.normpath(run)),
                      "rescues": len(s.get("confirmed_rescues", [])), "elapsed": s.get("elapsed_sec"),
                      "final_state": s.get("final_state")}
        print(f"wrote {out} ({os.path.getsize(out) // 1024} KB)")
    with open(index_path, "w") as fh:
        json.dump(sorted(index.values(), key=lambda r: r["id"]), fh, indent=1)


if __name__ == "__main__":
    sys.exit(main())
