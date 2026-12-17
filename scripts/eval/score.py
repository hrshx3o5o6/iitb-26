#!/usr/bin/env python3
"""Scorer and report for generated-world evaluation. Run inside the container (needs numpy and cv2).

  score.py run --run DIR --truth FILE --outcome FILE --out FILE
  score.py report --batch-dir DIR

Reads what a finished mission wrote plus the truth file of its world, never during a mission. Missing inputs give
null, not an exception. The logic is in pure functions: match_survivors, score_run, map_coverage, wilson,
aggregate, to_markdown.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import statistics
import sys
from collections import Counter
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "src", "resq_simulation", "worlds"))

MATCH_M = 1.0
LANDMARK_MATCH_M = 1.2
CLUE_CLASSES = ("not_released", "stale_at_release", "target_rescued_after", "target_not_rescued", "mismatch")


# ----------------------------------------------------------------------------- pure functions


def match_survivors(records: Sequence[Tuple[float, float]], truths: Sequence[Tuple[float, float]],
                    max_dist: float = MATCH_M):
    """One-to-one matching, nearest pair first, within ``max_dist``.

    Returns (matches [(record_index, truth_index, distance)], unmatched record indices).
    """
    pairs = sorted((math.hypot(r[0] - t[0], r[1] - t[1]), i, j)
                   for i, r in enumerate(records) for j, t in enumerate(truths))
    used_r, used_t, matches = set(), set(), []
    for d, i, j in pairs:
        if d > max_dist:
            break
        if i in used_r or j in used_t:
            continue
        used_r.add(i)
        used_t.add(j)
        matches.append((i, j, d))
    return matches, [i for i in range(len(records)) if i not in used_r]


def wilson(k: int, n: int, z: float = 1.96) -> Tuple[float, float]:
    if n <= 0:
        return 0.0, 1.0
    p = k / n
    denom = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / denom
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / denom
    return max(0.0, centre - half), min(1.0, centre + half)


def map_coverage(truth: dict, pgm: Optional[np.ndarray], res: float, origin: Sequence[float]) -> Optional[float]:
    """Of the true floor cells connected to base (no inflation), the share saved as free (254) in the map."""
    if pgm is None or not truth:
        return None
    import random_world as rw
    from grid_check import component, free_mask
    fields = {f.name for f in __import__("dataclasses").fields(rw.WorldSpec)}
    spec = rw.WorldSpec(**{k: v for k, v in truth.items() if k in fields})
    grid = rw._grid(spec)
    mask = free_mask(grid, rw._shapes(rw._tagged_shapes(spec)), 0.0)
    floor = component(grid, mask, (0.0, 0.0))
    if not floor.any():
        return None
    h, w = pgm.shape
    cols = np.floor((grid.X[floor] - origin[0]) / res).astype(int)
    rows = h - 1 - np.floor((grid.Y[floor] - origin[1]) / res).astype(int)
    inside = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
    free = np.zeros(cols.shape, dtype=bool)
    free[inside] = pgm[rows[inside], cols[inside]] == 254
    return float(free.mean())


# Survivor model collision plate (measured from the model): 0.5 x 0.35 m, 2 cm high, centred 0.1 m to the model's
# right. The sensed chassis (6 cm up) and guards (7 cm up) cannot touch it; the wheels and casters can.
PLATE = (0.0, -0.1, 0.5, 0.35)
WHEEL_PARTS = (("wheel_left", 0.0, 0.17, 0.0447), ("wheel_right", 0.0, -0.17, 0.0447),
               ("front_caster", 0.15, 0.0, 0.028), ("rear_caster", -0.15, 0.0, 0.028))
# Robot outline in its own frame, from resq.urdf.xacro: the chassis box and the two wheel guards (0.464 m overall).
OUTLINE = ((0.0, 0.0, 0.40, 0.30), (0.0, 0.191, 0.13, 0.082), (0.0, -0.191, 0.13, 0.082))
KEEP_OUT_R = 0.30   # disc the generator keeps around a person: a keep-out zone, not the body
# The person model's legs and feet (z 0.06 to 0.40 m, within 0.215 m of the centre), as 0.03 m cells (column, row) in
# the model frame, taken from the Fuel model's mesh.
LEG_Q = 0.03
LEG_CELLS = ((-7, -3), (-7, -2), (-7, -1), (-7, 0), (-6, -4), (-6, -3), (-6, -2), (-6, -1), (-6, 0), (-6, 1),
             (-5, -5), (-5, -4), (-5, -3), (-5, -2), (-5, -1), (-5, 0), (-5, 1), (-4, -6), (-4, -5), (-4, -4),
             (-4, -3), (-4, -2), (-4, -1), (-4, 0), (-4, 1), (-3, -5), (-3, -4), (-3, -3), (-3, -2), (-3, -1),
             (-3, 0), (-3, 1), (2, -4), (2, -3), (2, -2), (2, -1), (2, 0), (3, -6), (3, -5), (3, -4), (3, -3),
             (3, -2), (3, -1), (3, 0), (3, 1), (4, -6), (4, -5), (4, -4), (4, -3), (4, -1), (4, 0), (4, 1),
             (5, -5), (5, -4), (5, -3), (5, -2), (5, -1), (5, 0), (5, 1), (6, -4), (6, -3), (6, -2), (6, -1),
             (6, 0))


def _rect_dist(px, py, cx, cy, sx, sy):
    return np.hypot(np.maximum(np.abs(px - cx) - sx / 2, 0.0), np.maximum(np.abs(py - cy) - sy / 2, 0.0))


_LEG_PTS = np.array([((i + ox) * LEG_Q, (j + oy) * LEG_Q) for i, j in LEG_CELLS
                     for ox, oy in ((0, 0), (1, 0), (0, 1), (1, 1), (0.5, 0.5))])


def contact_estimate(truth: Optional[dict], poses: Optional[Sequence[dict]]) -> Optional[dict]:
    """ESTIMATE of wheel/caster passes over survivor collision plates and of the closest approach to a person.

    From the recorded SLAM poses, linearly interpolated in 10 steps between neighbours (the spacing is reported:
    median and largest gap), not from the simulator. Pose uncertainty is about 0.1 m. The contact sensor cannot see
    the 2 cm plates, so this is the only indication of wheels crossing one. Per survivor:

    * ``min_wheel_to_plate_m``: smallest gap between a wheel or caster and the plate (<= 0: ``wheel_over_plate``);
    * ``min_disc_gap_m``: smallest gap between the robot outline (chassis and guards) and the 0.30 m keep-out disc;
    * ``min_legs_gap_m``: the same to the modelled legs (6 to 40 cm height only). It is clipped at 0 and never
      below 0: 0 means the robot outline overlaps the modelled legs, and ``legs_overlap`` says so explicitly (true
      for a drive-through or a robot parked on a person). The disc gap is negative inside the keep-out zone.

    ``null`` if poses or truth are missing.
    """
    if not truth or not poses or len(poses) < 2:
        return None
    dts = [b["stamp"] - a["stamp"] for a, b in zip(poses, poses[1:])]
    per = []
    for q in truth.get("survivors", []):
        cq, sq = math.cos(q["yaw"]), math.sin(q["yaw"])
        wx = q["x"] + cq * _LEG_PTS[:, 0] - sq * _LEG_PTS[:, 1]
        wy = q["y"] + sq * _LEG_PTS[:, 0] + cq * _LEG_PTS[:, 1]
        gap_plate, part_at, gap_disc, gap_legs = math.inf, None, math.inf, math.inf
        overlap = False
        for a, b in zip(poses, poses[1:]):
            dyaw = (b["yaw"] - a["yaw"] + math.pi) % (2 * math.pi) - math.pi
            for k in range(10):
                u = k / 10
                x, y = a["x"] + u * (b["x"] - a["x"]), a["y"] + u * (b["y"] - a["y"])
                h = a["yaw"] + u * dyaw
                if math.hypot(x - q["x"], y - q["y"]) > 1.5:
                    continue
                ch, sh = math.cos(h), math.sin(h)
                for name, lx, ly, rad in WHEEL_PARTS:
                    X, Y = x + ch * lx - sh * ly - q["x"], y + sh * lx + ch * ly - q["y"]
                    g = float(_rect_dist(cq * X + sq * Y, -sq * X + cq * Y, *PLATE)) - rad
                    if g < gap_plate:
                        gap_plate, part_at = g, name
                dx, dy = q["x"] - x, q["y"] - y
                bx, by = ch * dx + sh * dy, -sh * dx + ch * dy
                gap_disc = min(gap_disc, min(float(_rect_dist(bx, by, *o)) for o in OUTLINE) - KEEP_OUT_R)
                lx_ = ch * (wx - x) + sh * (wy - y)
                ly_ = -sh * (wx - x) + ch * (wy - y)
                g_legs = min(float(_rect_dist(lx_, ly_, *o).min()) for o in OUTLINE)
                overlap = overlap or g_legs <= 1e-9
                gap_legs = min(gap_legs, g_legs)
        r3 = lambda v: None if v == math.inf else round(v, 3)   # noqa: E731
        per.append({"survivor": q["name"], "min_wheel_to_plate_m": r3(gap_plate), "part": part_at,
                    "wheel_over_plate": gap_plate <= 0.0, "min_disc_gap_m": r3(gap_disc), "min_legs_gap_m": r3(gap_legs),
                    "legs_overlap": overlap})
    discs = [p["min_disc_gap_m"] for p in per if p["min_disc_gap_m"] is not None]
    legs = [p["min_legs_gap_m"] for p in per if p["min_legs_gap_m"] is not None]
    return {"estimate": True,
            "basis": "SLAM poses, linearly interpolated, uncertainty about 0.1 m; not simulator contacts",
            "pose_dt_median_s": round(statistics.median(dts), 2), "pose_dt_max_s": round(max(dts), 2),
            "wheel_plate_passes": sum(1 for p in per if p["wheel_over_plate"]),
            "min_disc_gap_m": min(discs) if discs else None, "min_legs_gap_m": min(legs) if legs else None,
            "legs_overlap": any(p["legs_overlap"] for p in per),
            "per_survivor": per}


def _rescue_times(memory: dict) -> Dict[str, float]:
    return {e["entity_id"]: e["stamp"] for e in memory.get("mission_events", []) if e["event_type"] == "RESCUE_CONFIRMED"}


def _score_clues(truth: dict, memory: dict, truth_rescue_time: Dict[int, float],
                 summary: Optional[dict] = None) -> List[dict]:
    released = sorted(memory.get("clues", []), key=lambda c: (c.get("received_at") or 0.0, c["clue_id"]))
    names = [s["name"] for s in truth["survivors"]]
    out = []
    for k, tc in enumerate(truth["clues"]):
        entry = {"index": k + 1, "text": tc["text"], "target": tc["target"], "status": None, "reason": None}
        if k >= len(released):
            entry["outcome"] = "not_released"
            out.append(entry)
            continue
        rc = released[k]
        ev = ((summary or {}).get("revisit_evidence") or {}).get(rc["clue_id"])
        entry.update(clue_id=rc["clue_id"], status=rc.get("status"), reason=rc.get("reason"),
                     released_at=rc.get("received_at"),
                     clue_directed_goal_sent=None if summary is None else bool(ev and ev.get("revisit_goal_sent")))
        if rc.get("landmark_type") != tc["landmark_type"] or rc.get("spatial_relation") != tc["relation"]:
            entry["outcome"] = "mismatch"
        else:
            t = truth_rescue_time.get(names.index(tc["target"]))
            if t is None:
                entry["outcome"] = "target_not_rescued"
            elif rc.get("received_at") is not None and t <= rc["received_at"] + 0.05:
                entry["outcome"] = "stale_at_release"
            else:
                entry["outcome"] = "target_rescued_after"
        out.append(entry)
    return out


def score_run(truth: Optional[dict], summary: Optional[dict], memory: Optional[dict], contacts: Optional[dict],
              log_text: Optional[str], coverage: Optional[float], outcome: Optional[dict]) -> dict:
    outcome = outcome or {}
    res: dict = {"run_id": outcome.get("run_id"), "batch": outcome.get("batch"), "world": outcome.get("world"),
                 "seed": outcome.get("seed"), "variant": outcome.get("variant"), "lighting": outcome.get("lighting"),
                 "outcome": outcome.get("outcome"), "wall_sec": outcome.get("wall_sec"),
                 "commit": outcome.get("commit"), "dirty": outcome.get("dirty"),
                 "interruptions": outcome.get("interruptions") or [],
                 "blockage": (outcome.get("blockage") or {}).get("status") if outcome.get("blockage") else None,
                 "final_state": (summary or {}).get("final_state")}
    survivors_truth = [(s["x"], s["y"]) for s in truth["survivors"]] if truth else None
    res["survivors_total"] = len(survivors_truth) if survivors_truth is not None else None
    res.update(rescued=None, false_rescues=None, position_error_m=None, survivors_detected=None, false_landmarks=None,
               clues=None)
    if memory is not None and survivors_truth is not None:
        recs = memory.get("survivors", [])
        rescued_recs = [s for s in recs if s.get("status") == "RESCUED"]
        matches, unmatched = match_survivors([(s["pose"]["x"], s["pose"]["y"]) for s in rescued_recs], survivors_truth)
        res["rescued"] = len(matches)
        res["false_rescues"] = len(unmatched)
        errs = [d for _, _, d in matches]
        res["position_error_m"] = ({"mean": sum(errs) / len(errs), "max": max(errs), "per_match": errs}
                                   if errs else {"mean": None, "max": None, "per_match": []})
        res["survivors_detected"] = sum(
            any(math.hypot(s["pose"]["x"] - t[0], s["pose"]["y"] - t[1]) <= MATCH_M for s in recs)
            for t in survivors_truth)
        lms = [(lm["label"], lm["x"], lm["y"]) for lm in truth["landmarks"]]
        res["false_landmarks"] = sum(
            1 for lm in memory.get("landmarks", []) if lm.get("status") == "CONFIRMED"
            and not any(lm["type"] == t and math.hypot(lm["pose"]["x"] - x, lm["pose"]["y"] - y) <= LANDMARK_MATCH_M
                        for t, x, y in lms))
        stamps = _rescue_times(memory)
        truth_time = {}
        for i, j, _ in matches:
            t = stamps.get(rescued_recs[i]["id"])
            if t is not None:
                truth_time[j] = t
        res["clues"] = _score_clues(truth, memory, truth_time, summary)
    s = summary or {}
    res["clue_directed_states_entered"] = None if summary is None else any(
        t.get("to") in ("REVISITING_LANDMARK", "SEARCHING_CLUE_REGION") for t in summary.get("state_history", []))
    res["returned_to_base"] = s.get("returned_to_base")
    res["final_distance_to_base_m"] = s.get("final_distance_to_base_m")
    res["elapsed_sec"] = s.get("elapsed_sec")
    if contacts is None or not contacts.get("sensor_advertised"):
        res["collisions"] = None
    else:
        eps = contacts.get("episodes", [])
        res["collisions"] = {"episodes": len(eps), "seconds": round(sum(e["end"] - e["start"] for e in eps), 3),
                             "models": sorted({e["model"] for e in eps}),
                             "survivor_contacts": sum(1 for e in eps if e["model"].startswith("survivor_"))}
    parts = []
    if summary is not None and isinstance(summary.get("navigation"), dict):
        parts.append(summary["navigation"].get("failed"))
    if summary is not None and log_text is not None:
        parts.append(sum(1 for line in log_text.splitlines()
                         if "[EXPLORE]" in line and ("failed (status" in line or "timed out" in line)))
    parts = [p for p in parts if p is not None]
    res["nav_failures"] = sum(parts) if parts else None
    res["contact_estimate"] = contact_estimate(truth, (memory or {}).get("visited_poses"))
    res["legs_overlap"] = (res["contact_estimate"] or {}).get("legs_overlap")
    res["map_coverage"] = coverage
    res["mission_success"] = bool(
        outcome.get("outcome") == "completed" and res["rescued"] is not None
        and res["rescued"] == res["survivors_total"] and res["false_rescues"] == 0
        and res["returned_to_base"] is True)
    return res


def _median(xs):
    xs = [x for x in xs if x is not None]
    return statistics.median(xs) if xs else None


def _mean(xs):
    xs = [x for x in xs if x is not None]
    return sum(xs) / len(xs) if xs else None


def aggregate(results: Sequence[dict]) -> dict:
    """Per-variant summary plus per-seed differences when both variants are present."""
    by_variant: Dict[str, List[dict]] = {}
    for r in results:
        by_variant.setdefault(r.get("variant") or "?", []).append(r)
    out = {"variants": {}, "pairs": None, "warnings": [], "interruptions": []}
    for variant, rs in sorted(by_variant.items()):
        n = len(rs)
        # pooled over every run whose truth is known: a run with no memory file rescued 0 of its survivors
        known = [r for r in rs if r.get("survivors_total") is not None]
        k_resc, n_resc = sum(r.get("rescued") or 0 for r in known), sum(r["survivors_total"] for r in known)
        succ = sum(1 for r in rs if r.get("mission_success"))
        ret = sum(1 for r in rs if r.get("returned_to_base") is True)
        coll = [r["collisions"] for r in rs if r.get("collisions") is not None]
        errs = [e for r in rs if r.get("position_error_m") for e in r["position_error_m"]["per_match"]]
        clue = Counter(c["outcome"] for r in rs for c in (r.get("clues") or []))
        out["variants"][variant] = {
            "n_runs": n, "n_completed": sum(1 for r in rs if r.get("outcome") == "completed"),
            "rescued": k_resc, "survivors": n_resc,
            "runs_without_memory": sum(1 for r in rs if r.get("rescued") is None),
            "false_landmarks": sum(r.get("false_landmarks") or 0 for r in rs),
            "survivors_detected": sum(r.get("survivors_detected") or 0 for r in rs),
            "nav_failures": sum(r.get("nav_failures") or 0 for r in rs),
            "runs_without_nav_failures_measured": sum(1 for r in rs if r.get("nav_failures") is None),
            "wheel_plate_passes_est": sum((r.get("contact_estimate") or {}).get("wheel_plate_passes", 0) for r in rs),
            "contact_estimates": sum(1 for r in rs if r.get("contact_estimate")),
            "clue_directed_goals": sum(1 for r in rs for c in (r.get("clues") or [])
                                       if c.get("clue_directed_goal_sent")),
            "clues_released": sum(1 for r in rs for c in (r.get("clues") or []) if c["outcome"] != "not_released"),
            "success": [succ, n, *wilson(succ, n)], "returned": [ret, n, *wilson(ret, n)],
            "false_rescues": sum(r["false_rescues"] or 0 for r in rs),
            "collision_episodes": sum(c["episodes"] for c in coll), "collisions_measured": len(coll),
            "mean_position_error_m": _mean(errs),
            "median_time_completed_sec": _median([r.get("elapsed_sec") for r in rs if r.get("outcome") == "completed"]),
            "mean_coverage": _mean([r.get("map_coverage") for r in rs]),
            "clue_outcomes": {c: clue.get(c, 0) for c in CLUE_CLASSES}}
    if len(by_variant) >= 2 and {"ml_on", "ml_off"} <= set(by_variant):
        on = {r["world"]: r for r in by_variant["ml_on"]}
        off = {r["world"]: r for r in by_variant["ml_off"]}
        diffs = []
        for world in sorted(set(on) & set(off)):
            a, b = on[world], off[world]
            d = {"world": world}
            d["rescued"] = (a["rescued"] - b["rescued"]) if a.get("rescued") is not None and b.get("rescued") is not None else None
            d["elapsed_sec"] = (a["elapsed_sec"] - b["elapsed_sec"]) if a.get("elapsed_sec") is not None and b.get("elapsed_sec") is not None else None
            d["collisions"] = (a["collisions"]["episodes"] - b["collisions"]["episodes"]) if a.get("collisions") and b.get("collisions") else None
            diffs.append(d)
        out["pairs"] = {"n_pairs": len(diffs), "differences": diffs,
                        "note": "ml_on minus ml_off. The sample is descriptive; no significance claim is made."}
    commits = {r.get("commit") for r in results if r.get("commit")}
    if len(commits) > 1:
        out["warnings"].append(f"results come from {len(commits)} different commits: {sorted(commits)}")
    if any(r.get("dirty") for r in results):
        out["warnings"].append("some runs were made from a dirty working tree")
    for r in results:
        if r.get("interruptions"):
            out["interruptions"].append({"run_id": r["run_id"], "interrupted_directories": r["interruptions"]})
    return out


def _fmt(v, nd=1, none="-"):
    if v is None:
        return none
    return f"{v:.{nd}f}" if isinstance(v, float) else str(v)


def to_markdown(results: Sequence[dict], agg: dict, title: str = "Evaluation report") -> str:
    lines = [f"# {title}", "", "## Runs", "",
             f"Runs: planned {agg.get('planned', len(results))}, attempted {agg.get('attempted', len(results))}.", "",
             "| run | world | variant | outcome | rescued | false rescues | detected | false landmarks | clues (outcome, clue-directed goal) | sensed contacts (chassis, guards) | est. wheel passes over plates (min gap m to 0.30 m keep-out disc / to legs; pose spacing) | nav failures | returned | time s | coverage | blockage | success |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in sorted(results, key=lambda r: r.get("run_id") or ""):
        resc = "-" if r.get("rescued") is None else f"{r['rescued']}/{r['survivors_total']}"
        clues = "-" if r.get("clues") is None else ", ".join(
            f"{c['outcome']} ({'goal sent' if c.get('clue_directed_goal_sent') else 'no goal' if c.get('clue_directed_goal_sent') is False else '?'})"
            for c in r["clues"]) or "none"
        ce = r.get("contact_estimate")
        est = "not estimated" if not ce else (
            f"{ce['wheel_plate_passes']} of {len(ce['per_survivor'])} (disc {ce['min_disc_gap_m']:.3f}, "
            f"legs {ce['min_legs_gap_m']:.3f}, legs overlap: {'yes' if ce['legs_overlap'] else 'no'}; "
            f"poses {_fmt(ce['pose_dt_median_s'])} s median, {_fmt(ce['pose_dt_max_s'])} s max apart)")
        status = r.get("outcome") if not r.get("scoring_status") else f"{r.get('outcome')} ({r['scoring_status']})"
        coll = "not measured" if r.get("collisions") is None else (
            f"{r['collisions']['episodes']} ({', '.join(r['collisions']['models']) or 'none'})")
        lines.append(f"| {r.get('run_id')} | {r.get('world')} | {r.get('variant')} | {status} | {resc} | "
                     f"{_fmt(r.get('false_rescues'))} | {_fmt(r.get('survivors_detected'))} | {_fmt(r.get('false_landmarks'))} | "
                     f"{clues} | {coll} | {est} | {_fmt(r.get('nav_failures'))} | {_fmt(r.get('returned_to_base'))} | "
                     f"{_fmt(r.get('elapsed_sec'))} | {_fmt(r.get('map_coverage'), 2)} | {_fmt(r.get('blockage'))} | "
                     f"{'yes' if r.get('mission_success') else 'no'} |")
    for variant, v in agg["variants"].items():
        s, rt = v["success"], v["returned"]
        co = v["clue_outcomes"]
        lines += ["", f"## Variant {variant}", "",
                  f"- runs: n = {v['n_runs']} (planned {v.get('planned', v['n_runs'])}), completed {v['n_completed']}",
                  f"- survivors rescued (pooled over runs with known truth; a run with no memory file counts 0): "
                  f"{v['rescued']}/{v['survivors']}; runs without a memory file: {v['runs_without_memory']}",
                  f"- mission success: {s[0]}/{s[1]} (95% Wilson {s[2]:.2f}-{s[3]:.2f})",
                  f"- returned to base: {rt[0]}/{rt[1]} (95% Wilson {rt[2]:.2f}-{rt[3]:.2f})",
                  f"- false rescues: {v['false_rescues']}",
                  f"- sensed contact episodes (chassis and wheel guards only; nothing lower than about 6 cm is sensed): "
                  f"{v['collision_episodes']} in {v['collisions_measured']} of {v['n_runs']} runs measured",
                  f"- ESTIMATED wheel/caster passes over survivor plates (from SLAM poses, not sensed): "
                  f"{v['wheel_plate_passes_est']} survivor-passes in {v['contact_estimates']} run(s) with poses",
                  f"- survivors detected: {v['survivors_detected']}; false landmarks: {v['false_landmarks']}; "
                  f"failed navigation goals: {v['nav_failures']} ({v['runs_without_nav_failures_measured']} run(s) not measured)",
                  f"- clues released: {v['clues_released']}; with a clue-directed goal sent: {v['clue_directed_goals']}",
                  f"- mean position error of rescued survivors: {_fmt(v['mean_position_error_m'], 2)} m",
                  f"- median mission time of completed runs: {_fmt(v['median_time_completed_sec'])} s",
                  f"- mean map coverage: {_fmt(v['mean_coverage'], 2)}",
                  "- clue outcomes: " + ", ".join(f"{k} {n}" for k, n in co.items())]
    if agg.get("pairs"):
        p = agg["pairs"]
        lines += ["", "## ml_on minus ml_off, per world", "", f"{p['n_pairs']} pairs. {p['note']}", "",
                  "| world | rescued | time s | collision episodes |", "|---|---|---|---|"]
        for d in p["differences"]:
            lines.append(f"| {d['world']} | {_fmt(d['rescued'])} | {_fmt(d['elapsed_sec'])} | {_fmt(d['collisions'])} |")
    if agg["interruptions"]:
        lines += ["", "## Interruptions", ""]
        lines += [f"- {i['run_id']}: set aside {', '.join(i['interrupted_directories'])}" for i in agg["interruptions"]]
    if agg["warnings"]:
        lines += ["", "## Warnings", ""] + [f"- {w}" for w in agg["warnings"]]
    return "\n".join(lines) + "\n"


# ----------------------------------------------------------------------------- file layer


def _json(path):
    try:
        with open(path) as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return None


def _text(path):
    try:
        with open(path, errors="replace") as fh:
            return fh.read()
    except OSError:
        return None


def load_map(run_dir: str):
    try:
        import cv2
        meta = {}
        for line in open(os.path.join(run_dir, "map.yaml")):
            k, _, v = line.partition(":")
            meta[k.strip()] = v.strip()
        img = cv2.imread(os.path.join(run_dir, meta.get("image", "map.pgm")), cv2.IMREAD_UNCHANGED)
        if img is None:
            return None, None, None
        origin = [float(x) for x in meta["origin"].strip("[]").split(",")]
        return img, float(meta["resolution"]), origin
    except (OSError, KeyError, ValueError):
        return None, None, None


def score_dir(run_dir: str, truth_path: str, outcome_path: str) -> dict:
    truth = _json(truth_path)
    pgm, res, origin = load_map(run_dir)
    coverage = None
    if truth is not None and pgm is not None:
        try:
            coverage = map_coverage(truth, pgm, res, origin)
        except Exception as exc:   # a scoring problem must not hide the rest of the result
            print(f"map coverage failed: {exc}", file=sys.stderr)
    result = score_run(truth, _json(os.path.join(run_dir, "mission_summary.json")),
                       _json(os.path.join(run_dir, "semantic_memory.json")),
                       _json(os.path.join(run_dir, "contacts.json")), _text(os.path.join(run_dir, "mission.log")),
                       coverage, _json(outcome_path))
    return result


def planned_from_settings(batch: dict) -> List[dict]:
    """Planned runs of a batch.json that has no ``runs`` list: seeds x variants (and the baseline)."""
    worlds = (["resq_disaster_eval"] if batch.get("baseline") else []) + [
        f"rw_{int(seed):04d}" + (f"_{batch['lighting']}" if batch.get("lighting") else "")
        for seed in batch.get("seeds", [])]
    out = []
    for i, world in enumerate(worlds):
        order = list(batch.get("variants") or ["ml_on"])
        if i % 2 == 1:
            order.reverse()
        out += [{"run_id": f"ev_{batch.get('batch')}_{world}_{v}", "world": world, "variant": v} for v in order]
    return out


def collect_results(batch_dir: str, batch: dict):
    """(results, not_run, planned): one entry per planned run; attempted runs without a result stay in the table."""
    results_dir = os.path.join(batch_dir, "results")
    files = sorted(os.listdir(results_dir)) if os.path.isdir(results_dir) else []
    expected = list(batch.get("runs") or planned_from_settings(batch))
    known = {r["run_id"] for r in expected}
    for f in files:                      # anything with a result or an outcome is planned too
        for suffix in (".result.json", ".outcome.json", ".failure.json"):
            if f.endswith(suffix) and f[:-len(suffix)] not in known:
                expected.append({"run_id": f[:-len(suffix)]})
                known.add(f[:-len(suffix)])
    results, not_run = [], []
    for run in expected:
        rid = run["run_id"]
        doc = _json(os.path.join(results_dir, f"{rid}.result.json"))
        if doc:
            results.append(doc)
            continue
        outcome = _json(os.path.join(results_dir, f"{rid}.outcome.json"))
        failure = _json(os.path.join(results_dir, f"{rid}.failure.json"))
        base = {"run_id": rid, "world": run.get("world") or (outcome or {}).get("world"),
                "variant": run.get("variant") or (outcome or {}).get("variant"), "seed": run.get("seed")}
        truth = _json(os.path.join(batch_dir, "worlds", f"{base['world']}.truth.json")) if base["world"] else None
        if outcome:
            stub = score_run(truth, None, None, None, None, None, {**base, **outcome})
            stub["scoring_status"] = "not_scored"
            results.append(stub)
        elif failure:
            stub = score_run(truth, None, None, None, None, None, {**base, "outcome": failure.get("status")})
            stub["scoring_status"] = failure.get("detail") or failure.get("status")
            results.append(stub)
        else:
            not_run.append({**base, "status": "not_run"})
    return results, not_run, expected


def write_report(batch_dir: str) -> dict:
    batch = _json(os.path.join(batch_dir, "batch.json")) or {}
    results, not_run, planned = collect_results(batch_dir, batch)
    agg = aggregate(results)
    agg["not_run"] = not_run
    agg["planned"] = len(planned)
    agg["attempted"] = len(results)
    for variant, v in agg["variants"].items():
        v["planned"] = sum(1 for r in planned if (r.get("variant") or "?") == variant)
    if any(r.get("scoring_status") for r in results):
        agg["warnings"].append("some attempted runs have no score: " + ", ".join(
            f"{r['run_id']} ({r['scoring_status']})" for r in results if r.get("scoring_status")))
    if not_run:
        agg["warnings"].append("not run: " + ", ".join(r["run_id"] for r in not_run))
    doc = {"batch": batch, "runs": results, "aggregate": agg}
    with open(os.path.join(batch_dir, "report.json"), "w") as fh:
        json.dump(doc, fh, indent=1, sort_keys=True)
    with open(os.path.join(batch_dir, "report.md"), "w") as fh:
        fh.write(to_markdown(results, agg, f"Evaluation report: batch {batch.get('batch', os.path.basename(batch_dir))}"))
    return doc


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--run", required=True)
    r.add_argument("--truth", required=True)
    r.add_argument("--outcome", required=True)
    r.add_argument("--out", required=True)
    b = sub.add_parser("report")
    b.add_argument("--batch-dir", required=True)
    a = ap.parse_args(argv)
    if a.cmd == "run":
        result = score_dir(a.run, a.truth, a.outcome)
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        with open(a.out, "w") as fh:
            json.dump(result, fh, indent=1, sort_keys=True)
        print(f"wrote {a.out}")
    else:
        doc = write_report(a.batch_dir)
        print(f"wrote report for {len(doc['runs'])} run(s) in {a.batch_dir}")
        for w in doc["aggregate"]["warnings"]:
            print(f"WARNING: {w}")
        return 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
