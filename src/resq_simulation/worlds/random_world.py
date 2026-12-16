#!/usr/bin/env python3
"""Seeded random world generator for RESQ evaluation (simulation side only).

  random_world.py (--seed N | --baseline) --out DIR [--lighting day|dim|dusk]

Writes <name>.sdf, <name>.mission.yaml and <name>.truth.json.

* The SDF is the world the simulator loads (with a Contact plugin for the evaluation bumper).
* The mission overlay is the published brief: time limit, unknown survivor count and the clue texts. It holds no
  survivor, landmark or room positions.
* The truth file holds every position. Only the scorer and the replay exporter read it, and only after a mission has
  ended. No runtime node reads it.

Everything is deterministic: the only random source is random.Random(f"resq-world-v1:{seed}:{attempt}").
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import random
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import generate_world as gw  # noqa: E402
from grid_check import (Disc, Grid, Rect, component, distance_to, free_mask, geodesic,  # noqa: E402
                        ring_hits, ring_ok)

ROBOT_INFLATE = 0.30   # 0.24 m Nav2 robot radius plus 0.06 m margin
SURVIVOR_R = 0.30
SECTOR_DEG = 30        # accepted half-angle is 60 deg at runtime (clue_resolver.direction_half_angle_deg)
MAX_ATTEMPTS = 300
TIME_LIMIT = 900.0
GENERATOR_VERSION = 1
CLUE_MARGIN = 0.5      # the robot stores surface points, not centres
STANDOFF = 0.75        # rescue approach standoff
VIEW_DIST = 1.3        # clue viewpoint distance
WALL_T = gw.T

LABELS = [f"{c}_{k}" for k in ("TANK", "CONTAINER") for c in ("RED", "BLUE", "GREEN", "YELLOW")]
RGB = {"RED": "0.8 0.05 0.05", "BLUE": "0.05 0.15 0.8", "GREEN": "0.05 0.6 0.1", "YELLOW": "0.85 0.75 0.05"}
RELATIONS = ("NEAR", "BESIDE", "INSIDE", "NORTH_OF", "SOUTH_OF", "EAST_OF", "WEST_OF")
AXIS = {"NORTH_OF": (0.0, 1.0), "SOUTH_OF": (0.0, -1.0), "EAST_OF": (1.0, 0.0), "WEST_OF": (-1.0, 0.0)}
LIGHTING = {
    "day": ("0.6 0.6 0.6", "0.7 0.7 0.75", "0.9 0.9 0.9"),
    "dim": ("0.45 0.45 0.45", "0.45 0.45 0.5", "0.65 0.65 0.65"),
    "dusk": ("0.3 0.3 0.3", "0.2 0.2 0.25", "0.4 0.4 0.4"),
}
CONTACT_PLUGIN = '\n    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>'
BASELINE_CLUE = "SURVIVOR,RED_TANK,BESIDE,2.5"   # the published clue of resq.yaml
DEBRIS_RGB = "0.4 0.35 0.3"
WALL_RGB = "0.75 0.75 0.72"
EPS = 1e-9


@dataclass
class WorldSpec:
    name: str
    seed: int = 0
    attempt: int = 0
    lighting: str = "day"
    sun_direction: List[float] = field(default_factory=lambda: [-0.3, 0.2, -0.9])
    family: str = "manual"
    orientation_deg: int = 0
    bounds: List[float] = field(default_factory=lambda: [-1.5, -5.0, 12.5, 5.0])
    rooms: List[dict] = field(default_factory=list)
    walls: List[list] = field(default_factory=list)
    doors: List[dict] = field(default_factory=list)
    obstacles: List[dict] = field(default_factory=list)
    landmarks: List[dict] = field(default_factory=list)
    survivors: List[dict] = field(default_factory=list)
    clues: List[dict] = field(default_factory=list)
    blockage: Optional[dict] = None


def _r(v: float) -> float:
    return round(float(v), 2) + 0.0


# ----------------------------------------------------------------------------- geometry helpers


def _seg_dist(seg, x, y) -> float:
    x1, y1, x2, y2 = seg
    dx, dy = x2 - x1, y2 - y1
    n2 = dx * dx + dy * dy
    t = 0.0 if n2 == 0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / n2))
    return math.hypot(x - (x1 + t * dx), y - (y1 + t * dy))


def _wall_dist(walls, x, y) -> float:
    return min((_seg_dist(w, x, y) for w in walls), default=math.inf)


def _wall_rect(w) -> Rect:
    x1, y1, x2, y2 = w
    return Rect((x1 + x2) / 2, (y1 + y2) / 2, math.hypot(x2 - x1, y2 - y1), WALL_T, math.atan2(y2 - y1, x2 - x1))


def _obstacle_shape(o):
    if o["shape"] == "cylinder":
        return Disc(o["x"], o["y"], o["r"])
    return Rect(o["x"], o["y"], o["sx"], o["sy"], o["yaw"])


def _bound(cat: str, o: dict) -> float:
    if cat == "survivor":
        return SURVIVOR_R
    if o["shape"] == "cylinder":
        return o["r"]
    return math.hypot(o["sx"], o["sy"]) / 2


def _in_rect(room, x, y, shrink=0.0) -> bool:
    return (room["x0"] + shrink <= x <= room["x1"] - shrink) and (room["y0"] + shrink <= y <= room["y1"] - shrink)


def _room_of(rooms, x, y, kinds=("room",)):
    for r in rooms:
        if r["kind"] in kinds and _in_rect(r, x, y):
            return r
    return None


def _grid(spec: WorldSpec) -> Grid:
    """Grid snapped to multiples of 0.05 m so a 90 degree rotation maps cells onto cells exactly."""
    x0, y0, x1, y1 = spec.bounds
    q = 0.05
    xmin, ymin = math.floor((x0 - 1.0) / q) * q, math.floor((y0 - 1.0) / q) * q
    xmax, ymax = math.ceil((x1 + 1.0) / q) * q, math.ceil((y1 + 1.0) / q) * q
    return Grid(xmin, ymin, xmax, ymax, q)


def _tagged_shapes(spec: WorldSpec, blockage: bool = False):
    out = [("wall", _wall_rect(w)) for w in spec.walls]
    out += [(f"obstacle:{i}", _obstacle_shape(o)) for i, o in enumerate(spec.obstacles)]
    out += [(f"landmark:{i}", _obstacle_shape(lm)) for i, lm in enumerate(spec.landmarks)]
    out += [(f"survivor:{i}", Disc(s["x"], s["y"], SURVIVOR_R)) for i, s in enumerate(spec.survivors)]
    if blockage and spec.blockage:
        b = spec.blockage
        out.append(("blockage", Rect(b["x"], b["y"], b["sx"], b["sy"], b["yaw"])))
    return out


def _shapes(tagged, skip=None):
    return [s for t, s in tagged if t != skip]


def _door_points(spec):
    return [(d["x"], d["y"]) for d in spec.doors]


# ----------------------------------------------------------------------------- reachability


def _approach_points(grid, reach, tagged, centre, radius, own_tag):
    return ring_ok(grid, reach, _shapes(tagged, own_tag), centre, radius)


def _walk_distance(grid, reach, dist, pts) -> float:
    best = math.inf
    for pt in pts:
        if pt is None:
            continue
        cell = grid.cell(*pt)
        best = min(best, float(dist[cell]))
    return best


def _walk_order(spec: WorldSpec):
    """Survivor indices, farthest by walking distance first, with the distances."""
    grid = _grid(spec)
    tagged = _tagged_shapes(spec)
    mask = free_mask(grid, _shapes(tagged), ROBOT_INFLATE)
    if grid.cell(0.0, 0.0) is None or not mask[grid.cell(0.0, 0.0)]:
        return [], []
    reach = component(grid, mask, (0.0, 0.0))
    dist, _ = geodesic(grid, mask, (0.0, 0.0))
    dists = []
    for i, s in enumerate(spec.survivors):
        pts = _approach_points(grid, reach, tagged, (s["x"], s["y"]), STANDOFF, f"survivor:{i}")
        dists.append(_walk_distance(grid, reach, dist, pts))
    order = sorted(range(len(dists)), key=lambda i: (-dists[i], i))
    return order, dists


def _reach_problems(spec: WorldSpec, blockage: bool) -> List[str]:
    problems = []
    grid = _grid(spec)
    tagged = _tagged_shapes(spec, blockage=blockage)
    label = " with the blockage" if blockage else ""
    base = grid.cell(0.0, 0.0)
    mask = free_mask(grid, _shapes(tagged), ROBOT_INFLATE)
    if base is None or not mask[base]:
        return [f"base cell is not free{label}"]
    reach = component(grid, mask, (0.0, 0.0))
    for i, s in enumerate(spec.survivors):
        n = ring_hits(grid, reach, _shapes(tagged, f"survivor:{i}"), (s["x"], s["y"]), STANDOFF)
        if n < 4:
            problems.append(f"{s['name']}: only {n} of 16 approach bearings at {STANDOFF} m are reachable{label}")
    for i, lm in enumerate(spec.landmarks):
        n = ring_hits(grid, reach, _shapes(tagged, f"landmark:{i}"), (lm["x"], lm["y"]), VIEW_DIST)
        if n < 4:
            problems.append(f"{lm['name']}: only {n} of 16 viewpoints at {VIEW_DIST} m are reachable{label}")
    return problems


# ----------------------------------------------------------------------------- clue truth


def clue_true(relation, target_xy, landmark_xy, radius_m, rooms, margin=0.0) -> bool:
    """True if the relation holds even if the stored positions are off by ``margin``."""
    dx, dy = target_xy[0] - landmark_xy[0], target_xy[1] - landmark_xy[1]
    dist = math.hypot(dx, dy)
    if relation in ("NEAR", "BESIDE"):
        return dist <= radius_m - margin
    if relation == "INSIDE":
        room = _room_of(rooms, landmark_xy[0], landmark_xy[1])
        return (room is not None and _in_rect(room, landmark_xy[0], landmark_xy[1], margin)
                and _in_rect(room, target_xy[0], target_xy[1], margin))
    if relation in AXIS:
        if dist > radius_m - margin:
            return False
        if dist == 0.0:
            return True
        ax, ay = AXIS[relation]
        cosang = (dx * ax + dy * ay) / dist
        return math.degrees(math.acos(max(-1.0, min(1.0, cosang)))) <= SECTOR_DEG
    return False


def _clue_radius(relation: str) -> float:
    return {"NEAR": 3.0, "BESIDE": 2.0, "INSIDE": 0.0}.get(relation, 3.0)


def _clue_text(target_label: str, landmark_label: str, relation: str, radius: float) -> str:
    return f"{target_label},{landmark_label},{relation},{radius:.1f}"


# ----------------------------------------------------------------------------- spacing rules


def _objects(spec: WorldSpec):
    """(category, name, record) for everything that takes part in the spacing rules."""
    out = [("survivor", s["name"], s) for s in spec.survivors]
    out += [("landmark", lm["name"], lm) for lm in spec.landmarks]
    out += [("pillar" if o.get("kind") == "pillar" else "debris", o["name"], o) for o in spec.obstacles]
    return out


def _pair_gap(a_cat, b_cat) -> float:
    pair = frozenset((a_cat, b_cat))
    if pair == {"survivor"}:
        return 2.0
    if pair == {"landmark"}:
        return 1.5
    if pair == {"survivor", "landmark"}:
        return 1.0
    if pair in ({"debris", "survivor"}, {"debris", "landmark"}):
        return 0.9
    return 0.0


def _object_problems(cat, rec, others, spec) -> List[str]:
    """Rules for one object against walls, base, doors and the objects in ``others`` (cat, name, rec)."""
    problems = []
    name = rec["name"]
    b = _bound(cat, rec)
    x, y = rec["x"], rec["y"]
    if cat != "pillar":
        need_wall = {"survivor": 0.7, "landmark": max(0.65, b + 0.125), "debris": b + 0.125}[cat]
        dw = _wall_dist(spec.walls, x, y)
        if dw < need_wall - EPS:
            problems.append(f"{name}: {dw:.2f} m from a wall, needs {need_wall:.2f}")
        need_base = {"survivor": 2.5, "landmark": 1.5, "debris": 1.0}[cat]
        if math.hypot(x, y) < need_base - EPS:
            problems.append(f"{name}: {math.hypot(x, y):.2f} m from base, needs {need_base}")
        need_door = {"survivor": 1.0, "landmark": 1.0, "debris": 0.9}[cat]
        for dx_, dy_ in _door_points(spec):
            if math.hypot(x - dx_, y - dy_) < need_door - EPS:
                problems.append(f"{name}: closer than {need_door} m to a door centre")
                break
        room = _room_of(spec.rooms, x, y, kinds=("room",))
        if room is not None and room.get("sealed"):
            problems.append(f"{name}: inside a sealed room")
        if cat == "survivor" and (room is None or room.get("sealed")):
            problems.append(f"{name}: not inside an unsealed room")
    for ocat, oname, orec in others:
        if oname == name:
            continue
        need = max(_pair_gap(cat, ocat), b + _bound(ocat, orec) + 0.1)
        d = math.hypot(x - orec["x"], y - orec["y"])
        if d < need - EPS:
            problems.append(f"{name} and {oname}: {d:.2f} m apart, needs {need:.2f}")
    return problems


# ----------------------------------------------------------------------------- check


def check(spec: WorldSpec) -> List[str]:
    """Problems with the world; an empty list means valid."""
    problems = []
    objs = _objects(spec)
    for cat, _name, rec in objs:
        if cat == "pillar":
            continue
        problems += _object_problems(cat, rec, objs, spec)
    labels = [lm["label"] for lm in spec.landmarks]
    if len(set(labels)) != len(labels):
        problems.append("landmark labels are not unique")
    lms = {lm["name"]: lm for lm in spec.landmarks}
    surv = {s["name"]: s for s in spec.survivors}
    for c in spec.clues:
        s, lm = surv.get(c["target"]), lms.get(c["landmark"])
        if s is None or lm is None:
            problems.append(f"clue {c.get('text')}: unknown target or landmark")
            continue
        if not clue_true(c["relation"], (s["x"], s["y"]), (lm["x"], lm["y"]), c["radius_m"], spec.rooms, CLUE_MARGIN):
            problems.append(f"clue {c['text']} is not true with a {CLUE_MARGIN} m margin")
    problems += _reach_problems(spec, blockage=False)
    if not any("base cell" in p for p in problems) and spec.clues:
        order, _ = _walk_order(spec)
        wanted = [surv[c["target"]] for c in spec.clues if c["target"] in surv]
        got = [spec.survivors[i] for i in order[:len(spec.clues)]]
        if [w["name"] for w in wanted] != [g["name"] for g in got]:
            problems.append("clue targets are not the farthest survivors in order on the full grid")
    if spec.blockage:
        problems += _reach_problems(spec, blockage=True)
    return problems


# ----------------------------------------------------------------------------- generation


class _Fail(Exception):
    """This attempt cannot be completed."""


def _place(rng, sample, ok, tries=50):
    for _ in range(tries):
        cand = sample()
        if ok(cand):
            return cand
    raise _Fail


def _cuts(rng, x0, x1, n):
    if n == 1:
        return [x0, x1]
    cands = [_r(x0 + 0.5 * i) for i in range(1, int(round((x1 - x0) * 2)))]
    for _ in range(50):
        edges = [x0] + sorted(rng.sample(cands, n - 1)) + [x1]
        if min(b - a for a, b in zip(edges, edges[1:])) >= 3.0 - EPS:
            return edges
    raise _Fail


def _rotate_point(x, y, deg):
    if deg == 0:
        return x, y
    if deg == 90:
        return _r(-y), _r(x)
    return _r(y), _r(-x)


def _rotate(spec: WorldSpec, deg: int) -> WorldSpec:
    if deg == 0:
        return spec
    rad = math.radians(deg)

    def pt(rec, extra_yaw=True):
        rec = dict(rec)
        rec["x"], rec["y"] = _rotate_point(rec["x"], rec["y"], deg)
        if "yaw" in rec and extra_yaw:
            rec["yaw"] = round(rec["yaw"] + rad, 6)
        return rec

    walls = []
    for x1, y1, x2, y2 in spec.walls:
        ax, ay = _rotate_point(x1, y1, deg)
        bx, by = _rotate_point(x2, y2, deg)
        walls.append([ax, ay, bx, by])
    rooms = []
    for r in spec.rooms:
        ax, ay = _rotate_point(r["x0"], r["y0"], deg)
        bx, by = _rotate_point(r["x1"], r["y1"], deg)
        rooms.append({**r, "x0": min(ax, bx), "x1": max(ax, bx), "y0": min(ay, by), "y1": max(ay, by)})
    ax, ay = _rotate_point(spec.bounds[0], spec.bounds[1], deg)
    bx, by = _rotate_point(spec.bounds[2], spec.bounds[3], deg)
    doors = []
    for d in spec.doors:
        d2 = pt(d, extra_yaw=False)
        d2["wall"] = "v" if d["wall"] == "h" else "h"
        doors.append(d2)
    return dataclasses.replace(
        spec, orientation_deg=deg, bounds=[min(ax, bx), min(ay, by), max(ax, bx), max(ay, by)], rooms=rooms,
        walls=walls, doors=doors, obstacles=[pt(o) for o in spec.obstacles],
        landmarks=[pt(lm) for lm in spec.landmarks], survivors=[pt(s) for s in spec.survivors])


def _build_structure(rng):
    family = "spine" if rng.random() < 0.7 else "hall"
    hw = rng.choice([0.9, 1.0, 1.1, 1.2] if family == "spine" else [1.6, 1.8, 2.0])
    length = rng.choice([12.0, 12.5, 13.0, 13.5, 14.0])
    x0 = -1.5
    x1 = _r(x0 + length)
    dn, ds = rng.choice([3.5, 4.0, 4.5]), rng.choice([3.5, 4.0, 4.5])
    obstacles = []
    if family == "hall":
        for i, (lo, hi) in enumerate(((3.0, 5.0), (7.0, 9.0)), start=1):
            obstacles.append({"name": f"pillar_{i}", "kind": "pillar", "shape": "cylinder", "x": _r(rng.uniform(lo, hi)),
                              "y": 0.0, "r": 0.25, "h": 2.0})
    while True:
        n_north, n_south = rng.randint(1, 3), rng.randint(1, 3)
        if 3 <= n_north + n_south <= 5:
            break
    edges_n = _cuts(rng, x0, x1, n_north)
    edges_s = _cuts(rng, x0, x1, n_south)
    rooms = [{"name": "corridor", "kind": "corridor", "x0": x0, "x1": x1, "y0": -hw, "y1": hw, "sealed": False}]
    for i in range(n_north):
        rooms.append({"name": f"room_n{i + 1}", "kind": "room", "x0": edges_n[i], "x1": edges_n[i + 1], "y0": hw,
                      "y1": _r(hw + dn), "sealed": False, "side": "n"})
    for i in range(n_south):
        rooms.append({"name": f"room_s{i + 1}", "kind": "room", "x0": edges_s[i], "x1": edges_s[i + 1],
                      "y0": _r(-hw - ds), "y1": -hw, "sealed": False, "side": "s"})
    real = [r for r in rooms if r["kind"] == "room"]
    if len(real) >= 4 and rng.random() < 0.5:
        rng.choice(real)["sealed"] = True
    # doors
    doors = []
    for r in real:
        if r["sealed"]:
            continue
        sign = 1.0 if r["side"] == "n" else -1.0
        first = None
        for k in range(2):
            if k == 1:
                if r["x1"] - r["x0"] < 5.0 or rng.random() >= 0.4:
                    break
            width = rng.choice([0.9, 1.0, 1.1, 1.2])
            if k == 0:
                c = _r(rng.uniform(r["x0"] + 0.9, r["x1"] - 0.9))
                first = c
            else:
                c = _place(rng, lambda: _r(rng.uniform(r["x0"] + 0.9, r["x1"] - 0.9)), lambda v: abs(v - first) >= 2.0)
            doors.append({"x": c, "y": sign * hw, "width": width, "kind": "corridor", "wall": "h",
                          "rooms": [r["name"], "corridor"]})
    for side in ("n", "s"):
        side_rooms = [r for r in real if r["side"] == side]
        for a, b in zip(side_rooms, side_rooms[1:]):
            if a["sealed"] or b["sealed"] or rng.random() >= 0.4:
                continue
            sign = 1.0 if side == "n" else -1.0
            width = rng.choice([0.9, 1.0, 1.1, 1.2])
            dy = _r(sign * rng.uniform(hw + 0.9, hw + (dn if side == "n" else ds) - 0.9))
            doors.append({"x": a["x1"], "y": dy, "width": width, "kind": "connect", "wall": "v",
                          "rooms": [a["name"], b["name"]]})
    # walls
    top, bottom = _r(hw + dn), _r(-hw - ds)
    walls = [[x0, bottom, x1, bottom], [x0, top, x1, top], [x0, bottom, x0, top], [x1, bottom, x1, top]]
    for sign in (1.0, -1.0):
        gaps = sorted((d["x"] - d["width"] / 2, d["x"] + d["width"] / 2) for d in doors
                      if d["wall"] == "h" and d["y"] == sign * hw)
        cur = x0
        for g0, g1 in gaps:
            walls.append([cur, sign * hw, _r(g0), sign * hw])
            cur = _r(g1)
        walls.append([cur, sign * hw, x1, sign * hw])
    for side, sign in (("n", 1.0), ("s", -1.0)):
        side_rooms = [r for r in real if r["side"] == side]
        outer = top if side == "n" else bottom
        for a in side_rooms[:-1]:
            cx = a["x1"]
            gap = [d for d in doors if d["wall"] == "v" and d["x"] == cx and d["y"] * sign > 0]
            if gap:
                d = gap[0]
                walls.append([cx, sign * hw, cx, _r(d["y"] - d["width"] / 2 * sign)])
                walls.append([cx, _r(d["y"] + d["width"] / 2 * sign), cx, outer])
            else:
                walls.append([cx, sign * hw, cx, outer])
    return family, hw, [x0, bottom, x1, top], rooms, walls, doors, obstacles


def _sample_in(rng, room, margin_x, margin_y):
    return (_r(rng.uniform(room["x0"] + margin_x, room["x1"] - margin_x)),
            _r(rng.uniform(room["y0"] + margin_y, room["y1"] - margin_y)))


def _landmark_record(rng, label, x, y, name_taken):
    colour, kind = label.split("_")
    rec = {"name": label.lower(), "label": label, "x": x, "y": y, "rgb": RGB[colour]}
    if kind == "TANK":
        rec.update(shape="cylinder", r=_r(rng.uniform(0.28, 0.38)), h=_r(rng.uniform(0.9, 1.2)), yaw=0.0)
    else:
        rec.update(shape="box", sx=_r(rng.uniform(0.9, 1.3)), sy=_r(rng.uniform(0.5, 0.7)),
                   sz=_r(rng.uniform(0.6, 0.7)), yaw=rng.choice([0.0, round(math.pi / 2, 6)]))
    return rec


def _attempt(seed: int, attempt: int, lighting: Optional[str]):
    rng = random.Random(f"resq-world-v1:{seed}:{attempt}")
    family, hw, bounds, rooms, walls, doors, obstacles = _build_structure(rng)
    spec = WorldSpec(name="", seed=seed, attempt=attempt, family=family, bounds=bounds, rooms=rooms, walls=walls,
                     doors=doors, obstacles=obstacles)
    corridor = rooms[0]
    open_rooms = [r for r in rooms if r["kind"] == "room" and not r["sealed"]]
    if not open_rooms:
        raise _Fail

    def conflicts(cat, rec):
        return _object_problems(cat, rec, _objects(spec), spec)

    # 5. survivors
    n = rng.randint(2, 5)
    for k in range(1, n + 1):
        def sample():
            room = rng.choice(open_rooms)
            x, y = _sample_in(rng, room, 0.7, 0.7)
            return {"name": f"survivor_{k}", "x": x, "y": y, "yaw": round(math.radians(45 * rng.randint(0, 7)), 6),
                    "room": room["name"]}
        spec.survivors.append(_place(rng, sample, lambda rec: not conflicts("survivor", rec)))
    # 6. rank by walking distance, farthest first; one clue for each of the n // 2 farthest
    order, dists = _walk_order(spec)
    if len(order) != n or any(not math.isfinite(d) for d in dists):
        raise _Fail
    n_clues = n // 2
    targets = [spec.survivors[i] for i in order[:n_clues]]
    labels = rng.sample(LABELS, max(n_clues, rng.randint(2, 4)))   # distinct draws; the first n_clues go with clues
    clue_landmarks = []
    for target, label in zip(targets, labels[:n_clues]):
        room = _room_of(rooms, target["x"], target["y"])

        def sample():
            a, d = rng.uniform(0, 2 * math.pi), rng.uniform(1.2, 2.4)
            return _landmark_record(rng, label, _r(target["x"] + d * math.cos(a)), _r(target["y"] + d * math.sin(a)),
                                    None)

        def ok(rec):
            return _room_of(rooms, rec["x"], rec["y"]) is room and not conflicts("landmark", rec)
        lm = _place(rng, sample, ok)
        spec.landmarks.append(lm)
        clue_landmarks.append(lm)
    # 7. further landmarks
    regions = [corridor] + open_rooms
    for label in labels[n_clues:]:
        def sample():
            reg = rng.choice(regions)
            x, y = _sample_in(rng, reg, 0.65, 0.65)
            return _landmark_record(rng, label, x, y, None)
        spec.landmarks.append(_place(rng, sample, lambda rec: not conflicts("landmark", rec)))
    # 8. debris
    for k in range(1, rng.randint(2, 5) + 1):
        def sample():
            reg = rng.choice(regions)
            x, y = _sample_in(rng, reg, 0.3, 0.3)
            if rng.random() < 0.5:
                return {"name": f"debris_{k}", "kind": "debris", "shape": "box", "x": x, "y": y,
                        "sx": _r(rng.uniform(0.3, 0.8)), "sy": _r(rng.uniform(0.3, 0.8)),
                        "sz": _r(rng.uniform(0.4, 0.6)), "yaw": round(rng.uniform(0, math.pi), 4)}
            return {"name": f"debris_{k}", "kind": "debris", "shape": "cylinder", "x": x, "y": y,
                    "r": _r(rng.uniform(0.2, 0.3)), "h": _r(rng.uniform(0.4, 0.6))}
        spec.obstacles.append(_place(rng, sample, lambda rec: not conflicts("debris", rec)))
    # 9. rotate
    spec = _rotate(spec, rng.choice([0, 90, 270]))
    # 10. clue text, after rotation
    lm_by_label = {lm["label"]: lm for lm in spec.landmarks}
    surv_by_name = {s["name"]: s for s in spec.survivors}
    for target, lm0 in zip(targets, clue_landmarks):
        lm, s = lm_by_label[lm0["label"]], surv_by_name[target["name"]]
        options = [rel for rel in RELATIONS
                   if clue_true(rel, (s["x"], s["y"]), (lm["x"], lm["y"]), _clue_radius(rel), spec.rooms, CLUE_MARGIN)]
        if not options:
            raise _Fail
        rel = rng.choice(options)
        spec.clues.append({"text": _clue_text("SURVIVOR", lm["label"], rel, _clue_radius(rel)), "target": s["name"],
                           "landmark": lm["name"], "landmark_type": lm["label"], "relation": rel,
                           "radius_m": _clue_radius(rel)})
    # lighting and sun
    sun = [round(0.3 * rng.choice([-1, 1]), 1), round(0.2 * rng.choice([-1, 1]), 1), -0.9]
    pick = rng.choice(sorted(LIGHTING))
    spec.sun_direction = sun
    spec.lighting = lighting or pick
    return spec, rng


def generate(seed: int, lighting: Optional[str] = None) -> WorldSpec:
    if lighting is not None and lighting not in LIGHTING:
        raise ValueError(f"lighting must be one of {sorted(LIGHTING)}")
    for attempt in range(MAX_ATTEMPTS):
        try:
            spec, rng = _attempt(seed, attempt, lighting)
        except _Fail:
            continue
        if check(spec):
            continue
        spec.name = f"rw_{seed:04d}" + (f"_{lighting}" if lighting else "")
        spec.blockage = blockage_site(spec, rng)
        return spec
    raise RuntimeError(f"no valid world for seed {seed} after {MAX_ATTEMPTS} attempts")


# ----------------------------------------------------------------------------- baseline


def baseline() -> WorldSpec:
    """The resq_disaster geometry, from the generate_world constants."""
    rooms = [
        {"name": "corridor", "kind": "corridor", "x0": -1.5, "x1": 12.5, "y0": -1.0, "y1": 1.0, "sealed": False},
        {"name": "room_a", "kind": "room", "x0": -1.5, "x1": 6.0, "y0": 1.0, "y1": 5.0, "sealed": False},
        {"name": "room_b", "kind": "room", "x0": 6.0, "x1": 12.5, "y0": 1.0, "y1": 5.0, "sealed": False},
        {"name": "room_c", "kind": "room", "x0": 3.0, "x1": 12.5, "y0": -5.0, "y1": -1.0, "sealed": False},
        {"name": "storage", "kind": "room", "x0": -1.5, "x1": 3.0, "y0": -5.0, "y1": -1.0, "sealed": True},
    ]
    doors = [
        {"x": 3.0, "y": 1.0, "width": 1.0, "kind": "corridor", "wall": "h", "rooms": ["room_a", "corridor"]},
        {"x": 9.0, "y": 1.0, "width": 1.0, "kind": "corridor", "wall": "h", "rooms": ["room_b", "corridor"]},
        {"x": 6.45, "y": -1.0, "width": 0.9, "kind": "corridor", "wall": "h", "rooms": ["room_c", "corridor"]},
        {"x": 11.5, "y": -1.0, "width": 1.0, "kind": "corridor", "wall": "h", "rooms": ["room_c", "corridor"]},
    ]
    obstacles = []
    for name, x, y, sx, sy, sz, yaw in gw.DEBRIS_BOXES:
        obstacles.append({"name": name, "kind": "debris", "shape": "box", "x": x, "y": y, "sx": sx, "sy": sy,
                          "sz": sz, "yaw": yaw})
    for name, x, y, r, h in gw.DEBRIS_CYL:
        obstacles.append({"name": name, "kind": "debris", "shape": "cylinder", "x": x, "y": y, "r": r, "h": h})
    x, y, r, h = gw.RED_TANK
    bx, by, bsx, bsy, bsz = gw.BLUE_CONTAINER
    landmarks = [
        {"name": "red_tank", "label": "RED_TANK", "x": x, "y": y, "rgb": RGB["RED"], "shape": "cylinder", "r": r,
         "h": h, "yaw": 0.0},
        {"name": "blue_container", "label": "BLUE_CONTAINER", "x": bx, "y": by, "rgb": RGB["BLUE"], "shape": "box",
         "sx": bsx, "sy": bsy, "sz": bsz, "yaw": 0},
    ]
    survivors = []
    for name, sx_, sy_, yaw in gw.SURVIVORS:
        room = _room_of(rooms, sx_, sy_)
        survivors.append({"name": name, "x": sx_, "y": sy_, "yaw": yaw, "room": room["name"] if room else None})
    clue = {"text": BASELINE_CLUE, "target": "survivor_2", "landmark": "red_tank", "landmark_type": "RED_TANK",
            "relation": "BESIDE", "radius_m": 2.5}
    return WorldSpec(name="resq_disaster_eval", seed=0, attempt=0, lighting="day", sun_direction=[-0.3, 0.2, -0.9],
                     family="baseline", orientation_deg=0, bounds=[-1.5, -5.0, 12.5, 5.0], rooms=rooms,
                     walls=[list(w) for w in gw.WALLS], doors=doors, obstacles=obstacles, landmarks=landmarks,
                     survivors=survivors, clues=[clue], blockage=None)


# ----------------------------------------------------------------------------- blockage


def blockage_site(spec: WorldSpec, rng: random.Random) -> Optional[dict]:
    """A box that can appear mid-mission without cutting off a survivor or trapping the robot, or None."""
    grid = _grid(spec)
    tagged = _tagged_shapes(spec)
    mask = free_mask(grid, _shapes(tagged), ROBOT_INFLATE)
    base = grid.cell(0.0, 0.0)
    if base is None or not mask[base] or not spec.survivors:
        return None
    reach0 = component(grid, mask, (0.0, 0.0))
    dist, pred = geodesic(grid, mask, (0.0, 0.0))
    cols = grid.cols
    survivors = [(s["x"], s["y"]) for s in spec.survivors]
    points = []
    seen = set()
    for i, s in enumerate(spec.survivors):
        pts = _approach_points(grid, reach0, tagged, (s["x"], s["y"]), STANDOFF, f"survivor:{i}")
        goal = min((p for p in pts if p is not None), key=lambda p: dist[grid.cell(*p)], default=None)
        if goal is None:
            continue
        idx = grid.cell(*goal)
        flat = idx[0] * cols + idx[1]
        path = []
        while flat >= 0:
            r, c = divmod(flat, cols)
            path.append((float(grid.X[r, c]), float(grid.Y[r, c])))
            flat = int(pred[r, c])
        path.reverse()                       # base -> survivor
        run, nxt = 0.0, 0.0
        for j, (x, y) in enumerate(path):
            if j:
                run += math.hypot(x - path[j - 1][0], y - path[j - 1][1])
            if run + 1e-9 < nxt:
                continue
            nxt += 0.5
            if math.hypot(x, y) < 2.0 or min(math.hypot(x - sx, y - sy) for sx, sy in survivors) < 1.2:
                continue
            a, b = path[max(j - 5, 0)], path[min(j + 5, len(path) - 1)]
            yaw = round(math.atan2(b[1] - a[1], b[0] - a[0]), 4)
            key = (round(x, 2), round(y, 2))
            if key not in seen:
                seen.add(key)
                points.append((x, y, yaw))

    def passes(box: Rect) -> bool:
        mask2 = mask & free_mask(grid, [box], ROBOT_INFLATE)
        reach2 = component(grid, mask2, (0.0, 0.0))
        far = np.hypot(grid.X - box.x, grid.Y - box.y) > 1.2
        if np.any(reach0 & ~reach2 & far):
            return False
        for i, s in enumerate(spec.survivors):
            lines = _shapes(tagged, f"survivor:{i}") + [box]
            if ring_hits(grid, reach2, lines, (s["x"], s["y"]), STANDOFF) < 4:
                return False
        return True

    wide, small = [], []
    for x, y, yaw in points:
        for kind, (sx, sy), bucket in (("wide", (0.3, 1.0), wide), ("small", (0.5, 0.5), small)):
            box = Rect(_r(x), _r(y), sx, sy, yaw)
            if passes(box):
                bucket.append({"x": box.x, "y": box.y, "yaw": yaw, "sx": sx, "sy": sy, "sz": 0.6, "kind": kind})
    pool = wide or small
    return rng.choice(pool) if pool else None


# ----------------------------------------------------------------------------- outputs


def to_sdf(spec: WorldSpec) -> str:
    parts = []
    for i, (x1, y1, x2, y2) in enumerate(spec.walls):
        length = math.hypot(x2 - x1, y2 - y1)
        parts.append(gw.box(f"wall_{i}", (x1 + x2) / 2, (y1 + y2) / 2, gw.H / 2, length, gw.T, gw.H,
                            math.atan2(y2 - y1, x2 - x1), WALL_RGB))
    for o in spec.obstacles:
        rgb = WALL_RGB if o.get("kind") == "pillar" else DEBRIS_RGB
        if o["shape"] == "cylinder":
            parts.append(gw.cylinder(o["name"], o["x"], o["y"], o["r"], o["h"], rgb))
        else:
            parts.append(gw.box(o["name"], o["x"], o["y"], o["sz"] / 2, o["sx"], o["sy"], o["sz"], o["yaw"], rgb))
    for lm in spec.landmarks:
        if lm["shape"] == "cylinder":
            parts.append(gw.cylinder(lm["name"], lm["x"], lm["y"], lm["r"], lm["h"], lm["rgb"]))
        else:
            parts.append(gw.box(lm["name"], lm["x"], lm["y"], lm["sz"] / 2, lm["sx"], lm["sy"], lm["sz"], lm["yaw"],
                                lm["rgb"]))
    parts.append(gw.box("rescue_base_marker", 0, 0, 0.002, 1.0, 1.0, 0.004, 0, "0.1 0.6 0.1", collide=False))
    for s in spec.survivors:
        parts.append(f"""
    <include><name>{s['name']}</name><static>true</static><pose>{s['x']} {s['y']} 0 0 0 {s['yaw']}</pose>
      <uri>{gw.PERSON_URI}</uri></include>""")
    ambient, background, diffuse = LIGHTING[spec.lighting]
    direction = " ".join(f"{v:g}" for v in spec.sun_direction)
    return gw.render_world(spec.name, parts, ambient, background, diffuse, direction, plugins=CONTACT_PLUGIN)


def to_mission_yaml(spec: WorldSpec) -> str:
    clues = ", ".join(json.dumps(c["text"]) for c in spec.clues)
    return ("# Published mission brief. No survivor, landmark or room positions.\n"
            "mission_manager:\n  ros__parameters:\n"
            f"    mission_timeout_sec: {TIME_LIMIT}\n    target_rescues: 0\n"
            "rescue_adapter:\n  ros__parameters:\n"
            f"    clues: [{clues}]\n")


def to_truth(spec: WorldSpec) -> dict:
    truth = dataclasses.asdict(spec)
    truth.update(schema=1, generator_version=GENERATOR_VERSION, base=[0, 0])
    return truth


def write_outputs(spec: WorldSpec, out_dir: str) -> Dict[str, str]:
    os.makedirs(out_dir, exist_ok=True)
    paths = {"sdf": os.path.join(out_dir, f"{spec.name}.sdf"),
             "mission": os.path.join(out_dir, f"{spec.name}.mission.yaml"),
             "truth": os.path.join(out_dir, f"{spec.name}.truth.json")}
    with open(paths["sdf"], "w") as fh:
        fh.write(to_sdf(spec))
    with open(paths["mission"], "w") as fh:
        fh.write(to_mission_yaml(spec))
    with open(paths["truth"], "w") as fh:
        fh.write(json.dumps(to_truth(spec), indent=1, sort_keys=True) + "\n")
    return paths


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--seed", type=int)
    g.add_argument("--baseline", action="store_true")
    ap.add_argument("--out", required=True)
    ap.add_argument("--lighting", choices=sorted(LIGHTING))
    a = ap.parse_args(argv)
    spec = baseline() if a.baseline else generate(a.seed, a.lighting)
    for key, path in write_outputs(spec, a.out).items():
        print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
