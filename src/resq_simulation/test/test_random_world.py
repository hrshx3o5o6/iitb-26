"""Generator and grid tests (no ROS, no simulator)."""
import dataclasses
import functools
import json
import math
import os
import random
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WORLDS = os.path.join(os.path.dirname(HERE), "worlds")
SRC = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, WORLDS)

import generate_world as gw  # noqa: E402
import grid_check as gc  # noqa: E402
import random_world as rw  # noqa: E402

SEEDS = range(1, 31)


@functools.lru_cache(maxsize=None)
def world(seed):
    return rw.generate(seed)


def outputs(spec):
    return rw.to_sdf(spec), rw.to_mission_yaml(spec), json.dumps(rw.to_truth(spec), indent=1, sort_keys=True)


def hand_world(sealed=False, survivor=(4.0, 3.5)):
    """Corridor y[-1,1], x[-1.5,8]; one room x[2,6] y[1,5] with a single 1.0 m door at x = 4."""
    walls = [[-1.5, -1, 8, -1], [-1.5, -1, -1.5, 1], [8, -1, 8, 1], [-1.5, 1, 3.5, 1], [4.5, 1, 8, 1],
             [2, 1, 2, 5], [6, 1, 6, 5], [2, 5, 6, 5]]
    rooms = [{"name": "corridor", "kind": "corridor", "x0": -1.5, "x1": 8, "y0": -1, "y1": 1, "sealed": False},
             {"name": "room", "kind": "room", "x0": 2, "x1": 6, "y0": 1, "y1": 5, "sealed": sealed}]
    doors = [{"x": 4.0, "y": 1.0, "width": 1.0, "kind": "corridor", "wall": "h", "rooms": ["room", "corridor"]}]
    survivors = [{"name": "survivor_1", "x": survivor[0], "y": survivor[1], "yaw": 0.0, "room": "room"}]
    return rw.WorldSpec(name="hand", bounds=[-1.5, -1.0, 8.0, 5.0], rooms=rooms, walls=walls, doors=doors,
                        survivors=survivors)


# 1 ---------------------------------------------------------------------------------------------------------------


def test_baseline_sdf_is_byte_identical():
    committed = open(os.path.join(WORLDS, "resq_disaster.sdf")).read()
    assert gw.world() == committed


def test_baseline_eval_world_is_the_original_plus_contact_plugin():
    committed = open(os.path.join(WORLDS, "resq_disaster.sdf")).read()
    sdf = rw.to_sdf(rw.baseline())
    assert sdf.replace('<world name="resq_disaster_eval">', '<world name="resq_disaster">').replace(
        rw.CONTACT_PLUGIN, "") == committed
    assert sdf.count("gz-sim-contact-system") == 1


# 2 ---------------------------------------------------------------------------------------------------------------


def test_same_seed_gives_identical_outputs_and_seeds_differ():
    a, b = outputs(rw.generate(1)), outputs(rw.generate(1))
    assert a == b
    assert outputs(world(2)) != a


def test_lighting_override_keeps_geometry_and_renames():
    day = rw.generate(3, "dusk")
    assert day.name == "rw_0003_dusk" and day.lighting == "dusk"
    base = world(3)
    assert day.walls == base.walls and day.survivors == base.survivors


# 3 ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("seed", SEEDS)
def test_generated_world_is_valid(seed, tmp_path):
    spec = world(seed)
    assert rw.check(spec) == []
    paths = rw.write_outputs(spec, str(tmp_path))
    truth = json.load(open(paths["truth"]))
    surv = {s["name"]: s for s in truth["survivors"]}
    lms = {lm["name"]: lm for lm in truth["landmarks"]}
    pts = list(surv.values())
    for i, a in enumerate(pts):
        for b in pts[i + 1:]:
            assert math.hypot(a["x"] - b["x"], a["y"] - b["y"]) >= 2.0
    labels = [lm["label"] for lm in truth["landmarks"]]
    assert len(set(labels)) == len(labels) and set(labels) <= set(rw.LABELS)
    for c in truth["clues"]:
        s, lm = surv[c["target"]], lms[c["landmark"]]
        dx, dy = s["x"] - lm["x"], s["y"] - lm["y"]
        d = math.hypot(dx, dy)
        rel = c["relation"]
        if rel == "NEAR":
            assert c["radius_m"] == 3.0 and d <= 2.5
        elif rel == "BESIDE":
            assert c["radius_m"] == 2.0 and d <= 1.5
        elif rel == "INSIDE":
            assert c["radius_m"] == 0.0 and s["room"] == next(
                r["name"] for r in truth["rooms"] if r["kind"] == "room"
                and r["x0"] <= lm["x"] <= r["x1"] and r["y0"] <= lm["y"] <= r["y1"])
        else:
            axis = {"NORTH_OF": (0, 1), "SOUTH_OF": (0, -1), "EAST_OF": (1, 0), "WEST_OF": (-1, 0)}[rel]
            assert d <= 2.5
            assert math.degrees(math.acos((dx * axis[0] + dy * axis[1]) / d)) <= 30.0
        assert c["landmark_type"] == lm["label"] and c["text"].startswith(f"SURVIVOR,{lm['label']},{rel},")
    root = ET.fromstring(open(paths["sdf"]).read())
    plugins = [p.get("name") for p in root.iter("plugin")]
    assert plugins.count("gz::sim::systems::Contact") == 1
    assert {inc.find("name").text for inc in root.iter("include")} == set(surv)
    assert root.find("world").get("name") == spec.name == os.path.basename(paths["sdf"])[:-4]


# 4 ---------------------------------------------------------------------------------------------------------------


def test_seeds_cover_lighting_families_orientations_and_counts():
    specs = [world(s) for s in SEEDS]
    assert {s.lighting for s in specs} == set(rw.LIGHTING)
    assert {s.family for s in specs} == {"spine", "hall"}
    assert {s.orientation_deg for s in specs} == {0, 90, 270}
    assert {len(s.survivors) for s in specs} == {2, 3, 4, 5}


# 5 ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("seed", [1, 2, 3, 4, 5])
def test_overlay_has_exactly_the_published_keys(seed):
    spec = world(seed)
    text = rw.to_mission_yaml(spec)
    doc = yaml.safe_load(text)
    assert set(doc) == {"mission_manager", "rescue_adapter"}
    assert doc["mission_manager"]["ros__parameters"] == {"mission_timeout_sec": 900.0, "target_rescues": 0}
    assert set(doc["rescue_adapter"]["ros__parameters"]) == {"clues"}
    clues = doc["rescue_adapter"]["ros__parameters"]["clues"]
    assert len(clues) == len(spec.survivors) // 2 == len(spec.clues)
    for lm in spec.landmarks:  # no coordinates of anything in the brief
        assert str(lm["x"]) not in text
    for s in spec.survivors:
        assert str(s["x"]) not in text and s["name"] not in text


def test_baseline_overlay_carries_the_published_clue():
    doc = yaml.safe_load(rw.to_mission_yaml(rw.baseline()))
    assert doc["rescue_adapter"]["ros__parameters"]["clues"] == ["SURVIVOR,RED_TANK,BESIDE,2.5"]
    assert doc["mission_manager"]["ros__parameters"]["target_rescues"] == 0


# 6 ---------------------------------------------------------------------------------------------------------------


def _gap_mask(gap):
    grid = gc.Grid(-3, -4, 3, 4, 0.05)
    walls = [gc.Rect(0, -3 - gap / 2, 0.15, 6.0, 0.0), gc.Rect(0, 3 + gap / 2, 0.15, 6.0, 0.0)]
    # walls span y in [-gap/2 - 6, -gap/2] and [gap/2, gap/2 + 6]: an opening of ``gap`` at y = 0
    mask = gc.free_mask(grid, walls, rw.ROBOT_INFLATE)
    return grid, mask


def test_half_metre_gap_blocks_and_nine_tenths_passes():
    for gap, passes in ((0.5, False), (0.9, True)):
        grid, mask = _gap_mask(gap)
        reach = gc.component(grid, mask, (-2.0, 0.0))
        assert bool(reach[grid.cell(2.0, 0.0)]) is passes


def test_geodesic_goes_around_and_component_of_blocked_point_is_empty():
    grid, mask = _gap_mask(0.9)
    dist, pred = gc.geodesic(grid, mask, (-2.0, 0.0))
    assert dist[grid.cell(-2.0, 0.0)] == 0 and abs(dist[grid.cell(2.0, 0.0)] - 4.0) < 0.2
    assert np.isinf(dist[~mask]).all()
    assert not gc.component(grid, mask, (0.0, 3.0)).any()
    assert not np.isfinite(gc.geodesic(grid, mask, (0.0, 3.0))[0]).any()


def _poly_distance(rect, px, py):
    c, s = math.cos(rect.yaw), math.sin(rect.yaw)
    corners = [(rect.x + c * dx - s * dy, rect.y + s * dx + c * dy)
               for dx, dy in ((-rect.sx / 2, -rect.sy / 2), (rect.sx / 2, -rect.sy / 2),
                              (rect.sx / 2, rect.sy / 2), (-rect.sx / 2, rect.sy / 2))]
    return min(rw._seg_dist((*a, *b), px, py) for a, b in zip(corners, corners[1:] + corners[:1]))


def test_rotated_rectangle_distance_is_exact():
    rect = gc.Rect(0.5, -0.3, 2.0, 1.0, math.radians(30))
    X, Y = np.meshgrid(np.array([3.0, -2.0, 0.9, 0.0]), np.array([0.0, 1.5, -2.5]))
    got = gc.distance_to(rect, X, Y)
    for (i, j), d in np.ndenumerate(got):
        assert abs(d - _poly_distance(rect, X[i, j], Y[i, j])) < 0.01 or d == 0.0
    assert gc.distance_to(rect, np.array([0.5]), np.array([-0.3]))[0] == 0.0
    assert abs(gc.distance_to(gc.Disc(0, 0, 0.5), np.array([2.0]), np.array([0.0]))[0] - 1.5) < 1e-9


def test_line_clear_and_ring_hits():
    grid = gc.Grid(-4, -4, 4, 4, 0.05)
    wall = gc.Rect(1.0, 0.0, 0.1, 4.0, 0.0)
    assert not gc.line_clear([wall], (0, 0), (2, 0)) and gc.line_clear([wall], (0, 0), (0, 2))
    reach = np.ones(grid.shape, dtype=bool)
    # a wall 1 m to the east hides the east-facing bearings of a ring of radius 2 around the origin
    assert gc.ring_hits(grid, reach, [wall], (0.0, 0.0), 2.0) < 16
    assert gc.ring_hits(grid, reach, [], (0.0, 0.0), 2.0) == 16


def test_hand_world_is_valid_and_sealed_room_survivor_is_a_problem():
    assert rw.check(hand_world()) == []
    problems = rw.check(hand_world(sealed=True))
    assert any("sealed" in p for p in problems)
    walled = hand_world()   # really sealed: the corridor wall has no gap
    walled.walls[3:5] = [[-1.5, 1, 8, 1]]
    assert any("approach bearings" in p for p in rw.check(walled))


# 7 ---------------------------------------------------------------------------------------------------------------

ROOMS = [{"name": "r", "kind": "room", "x0": 0, "x1": 6, "y0": 0, "y1": 4, "sealed": False},
         {"name": "s", "kind": "room", "x0": 6, "x1": 12, "y0": 0, "y1": 4, "sealed": False}]
LM = (3.0, 2.0)


@pytest.mark.parametrize("relation,radius,true_pt,false_pt", [
    ("NEAR", 3.0, (3.0, 4.0), (3.0 + 2.6, 2.0)),
    ("BESIDE", 2.0, (3.0, 3.4), (3.0, 3.8)),
    ("INSIDE", 0.0, (5.0, 1.0), (7.0, 2.0)),
    ("NORTH_OF", 3.0, (3.2, 4.2), (3.0 + 1.4, 2.0 + 1.4)),   # last: 45 degrees off axis
    ("SOUTH_OF", 3.0, (3.0, 0.0), (3.0 + 1.4, 2.0 - 1.4)),
    ("EAST_OF", 3.0, (5.0, 2.2), (3.0 + 1.4, 2.0 + 1.4)),
    ("WEST_OF", 3.0, (1.0, 1.8), (3.0 - 1.4, 2.0 + 1.4)),
])
def test_clue_true_each_relation(relation, radius, true_pt, false_pt):
    assert rw.clue_true(relation, true_pt, LM, radius, ROOMS, 0.5)
    assert not rw.clue_true(relation, false_pt, LM, radius, ROOMS, 0.5)


def test_clue_true_margin_and_sector_edges():
    assert rw.clue_true("NEAR", (3.0, 4.9), LM, 3.0, ROOMS, 0.0)
    assert not rw.clue_true("NEAR", (3.0, 4.9), LM, 3.0, ROOMS, 0.5)
    ang = math.radians(rw.SECTOR_DEG + 3)   # just outside the sector
    assert not rw.clue_true("NORTH_OF", (3.0 + 2 * math.sin(ang), 2.0 + 2 * math.cos(ang)), LM, 3.0, ROOMS)
    ang = math.radians(rw.SECTOR_DEG - 3)
    assert rw.clue_true("NORTH_OF", (3.0 + 2 * math.sin(ang), 2.0 + 2 * math.cos(ang)), LM, 3.0, ROOMS)
    assert not rw.clue_true("INSIDE", (3.0, 0.3), LM, 0.0, ROOMS, 0.5)   # inside the room but within the margin


# 8 ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("seed", [1, 2, 3, 4, 5])
def test_blockage_keeps_everything_reachable(seed):
    spec = world(seed)
    if spec.blockage is None:
        pytest.skip("no site")
    assert rw.check(spec) == []
    assert rw.check(dataclasses.replace(spec, blockage=None)) == []
    assert {"x", "y", "yaw", "sx", "sy", "sz", "kind"} == set(spec.blockage)


def test_no_wide_box_in_the_only_door():
    spec = hand_world()
    wide_near_door = 0
    for k in range(25):
        site = rw.blockage_site(spec, random.Random(k))
        if site is None:
            continue
        assert rw.check(dataclasses.replace(spec, blockage=site)) == []
        if site["kind"] == "wide" and math.hypot(site["x"] - 4.0, site["y"] - 1.0) < 0.7:
            wide_near_door += 1
    assert wide_near_door == 0


def test_blockage_site_is_none_when_every_box_traps():
    # a corridor too narrow for any box to leave a passage, survivor at its far end
    walls = [[-1.5, -0.7, 8, -0.7], [-1.5, 0.7, 8, 0.7], [-1.5, -0.7, -1.5, 0.7], [8, -0.7, 8, 0.7]]
    rooms = [{"name": "corridor", "kind": "corridor", "x0": -1.5, "x1": 8, "y0": -0.7, "y1": 0.7, "sealed": False}]
    spec = rw.WorldSpec(name="tube", bounds=[-1.5, -0.7, 8.0, 0.7], rooms=rooms, walls=walls,
                        survivors=[{"name": "survivor_1", "x": 7.0, "y": 0.0, "yaw": 0.0, "room": None}])
    assert rw.blockage_site(spec, random.Random(0)) is None


# 9 ---------------------------------------------------------------------------------------------------------------


def test_runtime_packages_never_mention_truth_or_eval_files():
    offenders = []
    for pkg in sorted(os.listdir(SRC)):
        if not pkg.startswith("resq_") or pkg == "resq_simulation":
            continue
        for dirpath, dirs, files in os.walk(os.path.join(SRC, pkg)):
            dirs[:] = [d for d in dirs if d not in ("__pycache__", "models", "build", "install")]
            for f in files:
                if not f.endswith((".py", ".yaml", ".xml", ".msg", ".srv", ".txt", ".cfg", ".md", ".rviz")):
                    continue
                path = os.path.join(dirpath, f)
                text = open(path, errors="ignore").read()
                if "truth.json" in text or "resq_eval" in text:
                    offenders.append(os.path.relpath(path, SRC))
    # resq_robot_description/urdf/resq.urdf.xacro declares the evaluation bumper topic; it is not a Python file
    assert offenders == []
