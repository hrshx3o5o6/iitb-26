"""Episodes, scorer, report and batch runner tests, on small hand-made files (no ROS, no simulator)."""
import json
import math
import os
import sys
import types

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "worlds"))
sys.path.insert(0, os.path.join(REPO, "scripts", "eval"))

import contacts  # noqa: E402
import run_batch  # noqa: E402
import score  # noqa: E402

ROBOT_CHASSIS = "resq::base_footprint::base_footprint_fixed_joint_lump__chassis_collision"
ROBOT_GUARD = "resq::base_footprint::base_footprint_fixed_joint_lump__guard_left_collision_1"


# 1 ---------------------------------------------------------------------------------------------------------------


def test_episodes_merge_by_gap_and_ignore_ground_and_both_orders():
    ep = contacts.ContactEpisodes()
    ep.add(10.0, [(ROBOT_CHASSIS, "wall_1::link::c")])
    ep.add(10.5, [("wall_1::link::c", ROBOT_GUARD)])               # robot on the second side, 0.5 s later
    ep.add(12.0, [(ROBOT_CHASSIS, "wall_1::link::c")])             # 1.5 s after the last: a new episode
    ep.add(20.0, [(ROBOT_CHASSIS, "ground::link::c")])             # ground is ignored
    ep.add(21.0, [(ROBOT_CHASSIS, ROBOT_GUARD)])                   # both sides robot: ignored
    ep.add(22.0, [("wall_1::link::c", "wall_2::link::c")])         # no robot side: ignored
    got = ep.episodes()
    assert [(e["model"], e["start"], e["end"]) for e in got] == [("wall_1", 10.0, 10.5), ("wall_1", 12.0, 12.0)]
    assert "chassis" in got[0]["robot_collision"] and "guard_left" in got[0]["robot_collision"]


def test_episodes_are_per_model_and_gap_is_inclusive():
    ep = contacts.ContactEpisodes(gap_sec=1.0)
    ep.add(0.0, [(ROBOT_CHASSIS, "a::l::c"), (ROBOT_GUARD, "b::l::c")])
    ep.add(1.0, [(ROBOT_CHASSIS, "a::l::c")])
    assert sorted((e["model"], e["end"]) for e in ep.episodes()) == [("a", 1.0), ("b", 0.0)]


def test_has_publisher_ignores_subscribers():
    only_sub = ("No publishers on topic [/resq_eval/contacts]\nSubscribers [Address, Message Type]:\n"
                "  tcp://1.2.3.4:5, gz.msgs.Contacts\n")
    both = ("Publishers [Address, Message Type]:\n  tcp://1.2.3.4:6, gz.msgs.Contacts\n"
            "Subscribers [Address, Message Type]:\n  tcp://1.2.3.4:5, gz.msgs.Contacts\n")
    assert not contacts.has_publisher(only_sub) and contacts.has_publisher(both) and not contacts.has_publisher("")


# 2 ---------------------------------------------------------------------------------------------------------------


def test_matching_distance_threshold():
    m, un = score.match_survivors([(0.9, 0.0)], [(0.0, 0.0)])
    assert len(m) == 1 and un == []
    m, un = score.match_survivors([(1.1, 0.0)], [(0.0, 0.0)])
    assert m == [] and un == [0]


def test_two_records_for_one_person_give_one_rescue_and_one_false():
    m, un = score.match_survivors([(0.2, 0.0), (0.5, 0.0)], [(0.0, 0.0), (5.0, 5.0)])
    assert len(m) == 1 and m[0][:2] == (0, 0) and un == [1]


# 3 ---------------------------------------------------------------------------------------------------------------

TRUTH = {
    "name": "t", "bounds": [-3.0, -2.0, 3.0, 2.0], "walls": [[-3, -2, 3, -2], [-3, 2, 3, 2], [-3, -2, -3, 2], [3, -2, 3, 2]],
    "rooms": [], "doors": [], "obstacles": [],
    "survivors": [{"name": f"survivor_{i}", "x": x, "y": 0.0, "yaw": 0.0, "room": None} for i, x in ((1, 1.0), (2, 2.0), (3, -1.0), (4, -2.0))],
    "landmarks": [{"name": "red_tank", "label": "RED_TANK", "x": 0.0, "y": 1.0, "shape": "cylinder", "r": 0.3, "h": 1.0}],
    "clues": [{"text": "SURVIVOR,RED_TANK,NEAR,3.0", "target": f"survivor_{i}", "landmark": "red_tank",
               "landmark_type": "RED_TANK", "relation": "NEAR", "radius_m": 3.0} for i in (1, 2, 3, 4)],
}


def memory(rescued, clues, extra_survivors=(), landmarks=()):
    """rescued: [(id, x, stamp)]"""
    return {"survivors": [{"id": i, "pose": {"x": x, "y": 0.0}, "status": "RESCUED"} for i, x, _ in rescued]
            + [{"id": f"S-9{k}", "pose": {"x": x, "y": 0.0}, "status": "RESCUED"} for k, x in enumerate(extra_survivors)],
            "mission_events": [{"event_type": "RESCUE_CONFIRMED", "entity_id": i, "stamp": t} for i, _, t in rescued],
            "landmarks": list(landmarks), "clues": clues}


def clue(cid, at, ltype="RED_TANK", rel="NEAR", status="RESOLVED"):
    return {"clue_id": cid, "landmark_type": ltype, "spatial_relation": rel, "received_at": at, "status": status,
            "reason": "r"}


def test_clue_outcome_classes():
    # truth clue 1 targets survivor_1, 2 -> survivor_2, ... Rescue order: S-1 (survivor_2) at 10, S-2 (survivor_1) at 50.
    mem = memory([("S-0001", 2.0, 10.0), ("S-0002", 1.0, 50.0)],
                 [clue("C-1", 10.0), clue("C-2", 50.0), clue("C-3", 90.0, rel="BESIDE")])
    r = score.score_run(TRUTH, {"navigation": {"failed": 0}}, mem, None, None, None, {"outcome": "completed"})
    got = [c["outcome"] for c in r["clues"]]
    # clue 1 (target survivor_1, rescued at 50, released at 10): target_rescued_after
    # clue 2 (target survivor_2, rescued at 10, released at 50): stale_at_release
    # clue 3: released clue has another relation: mismatch;  clue 4: nothing released
    assert got == ["target_rescued_after", "stale_at_release", "mismatch", "not_released"]
    mem = memory([("S-0001", 1.0, 10.0)], [clue("C-1", 10.0), clue("C-2", 20.0)])
    r = score.score_run(TRUTH, None, mem, None, None, None, {"outcome": "completed"})
    assert [c["outcome"] for c in r["clues"]][:2] == ["stale_at_release", "target_not_rescued"]
    assert r["clues"][1]["status"] == "RESOLVED" and r["rescued"] == 1 and r["false_rescues"] == 0


def test_false_rescue_and_false_landmark_counts():
    lms = [{"id": "L-1", "type": "RED_TANK", "status": "CONFIRMED", "pose": {"x": 0.5, "y": 1.0}},
           {"id": "L-2", "type": "GREEN_TANK", "status": "CONFIRMED", "pose": {"x": 0.0, "y": 1.0}},
           {"id": "L-3", "type": "RED_TANK", "status": "TENTATIVE", "pose": {"x": 9.0, "y": 9.0}}]
    mem = memory([("S-1", 1.0, 5.0)], [], extra_survivors=(0.1,), landmarks=lms)
    r = score.score_run(TRUTH, None, mem, None, None, None, {"outcome": "completed"})
    assert (r["rescued"], r["false_rescues"], r["false_landmarks"], r["survivors_detected"]) == (1, 1, 1, 2)   # survivor_2 is exactly 1.0 m from a record
    assert r["position_error_m"]["max"] == 0.0 and not r["mission_success"]


# 4 ---------------------------------------------------------------------------------------------------------------


def test_run_with_no_files_is_a_failure_with_nulls(tmp_path):
    outcome = tmp_path / "o.json"
    outcome.write_text(json.dumps({"run_id": "x", "outcome": "crashed", "variant": "ml_on", "world": "w"}))
    r = score.score_dir(str(tmp_path / "missing"), str(tmp_path / "no_truth.json"), str(outcome))
    assert r["mission_success"] is False and r["outcome"] == "crashed"
    for key in ("rescued", "false_rescues", "collisions", "map_coverage", "returned_to_base", "elapsed_sec",
                "nav_failures", "clues", "survivors_total"):
        assert r[key] is None, key


def test_missing_or_dead_contact_sensor_is_null_not_zero():
    base = dict(truth=TRUTH, summary=None, memory=None, log_text=None, coverage=None, outcome={})
    assert score.score_run(contacts=None, **base)["collisions"] is None
    assert score.score_run(contacts={"sensor_advertised": False, "episodes": []}, **base)["collisions"] is None
    ok = score.score_run(contacts={"sensor_advertised": True, "episodes": []}, **base)["collisions"]
    assert ok["episodes"] == 0
    eps = [{"model": "survivor_1", "start": 1.0, "end": 2.5, "robot_collision": "x"},
           {"model": "wall_3", "start": 9.0, "end": 9.0, "robot_collision": "y"}]
    c = score.score_run(contacts={"sensor_advertised": True, "episodes": eps}, **base)["collisions"]
    assert (c["episodes"], c["seconds"], c["survivor_contacts"], c["models"]) == (2, 1.5, 1, ["survivor_1", "wall_3"])


def test_nav_failures_is_null_without_a_summary():
    log = "[EXPLORE] frontier (1, 2) failed (status 6); blacklisted\n"
    assert score.score_run(TRUTH, None, None, None, log, None, {})["nav_failures"] is None
    assert score.score_run(TRUTH, None, None, None, None, None, {})["nav_failures"] is None


def test_nav_failures_adds_summary_and_log_lines():
    log = "[EXPLORE] frontier (1, 2) failed (status 6); blacklisted\n[EXPLORE] goal timed out\n[NAV] failed (status 6)\n"
    r = score.score_run(TRUTH, {"navigation": {"failed": 2}}, None, None, log, None, {})
    assert r["nav_failures"] == 4


def test_clue_directed_goal_field():
    mem = memory([("S-0001", 1.0, 10.0)], [clue("C-1", 10.0), clue("C-2", 20.0)])
    summ = {"revisit_evidence": {"C-1": {"revisit_goal_sent": True}, "C-2": {"revisit_goal_sent": False}},
            "state_history": [{"to": "EXPLORING"}]}
    r = score.score_run(TRUTH, summ, mem, None, None, None, {})
    assert [c["clue_directed_goal_sent"] for c in r["clues"][:2]] == [True, False]
    assert r["clue_directed_states_entered"] is False
    assert score.score_run(TRUTH, None, mem, None, None, None, {})["clues"][0]["clue_directed_goal_sent"] is None


def poses_along(points, dt=4.0):
    return [{"x": x, "y": y, "yaw": yaw, "stamp": dt * i} for i, (x, y, yaw) in enumerate(points)]


def one_survivor(x=0.0, y=0.0, yaw=0.0):
    return dict(TRUTH, survivors=[{"name": "survivor_1", "x": x, "y": y, "yaw": yaw, "room": None}])


def est(truth, points, dt=4.0):
    return score.contact_estimate(truth, poses_along(points, dt))["per_survivor"][0]


def test_estimate_plate_offset_and_side_of_the_wheel():
    # Plate (survivor frame, yaw 0): x -0.25..0.25, y -0.275..0.075. A wheel at y = -0.2 is on it, one at y = +0.14 is not.
    # Right wheel is at robot y - 0.17, so a robot at y = -0.03 puts the right wheel at -0.2 and the left at +0.14.
    e = est(one_survivor(), [(-1.0, -0.03, 0.0), (1.0, -0.03, 0.0)])
    assert e["wheel_over_plate"] and e["part"] == "wheel_right"      # a flipped offset would pick the left wheel


def test_estimate_uses_plate_yaw():
    # Survivor turned 90 degrees: the plate now spans x -0.075..0.275 and y -0.25..0.25 in the world.
    # A robot driving along x at y = 0.40 has its right wheel at y = 0.23, on the turned plate, not on an unturned one.
    e = est(one_survivor(yaw=math.pi / 2), [(-1.0, 0.40, 0.0), (1.0, 0.40, 0.0)])
    assert e["wheel_over_plate"] and e["part"] == "wheel_right"


def test_estimate_uses_robot_heading():
    # Robot turned to face +y, driving along y at x = 0.40: its left wheel is at x = 0.23, on the plate (x <= 0.25);
    # with the heading ignored both wheels would sit at x = 0.40 and miss it.
    e = est(one_survivor(), [(0.40, -1.0, math.pi / 2), (0.40, 1.0, math.pi / 2)])
    assert e["wheel_over_plate"] and e["part"] == "wheel_left"


def test_estimate_wheel_only_crossing_is_not_a_body_overlap():
    # The wheel crosses the plate while the body and guards stay clear of the person's legs.
    e = est(one_survivor(), [(-1.0, -0.03, 0.0), (1.0, -0.03, 0.0)])
    assert e["wheel_over_plate"] and e["min_disc_gap_m"] < 0


def test_estimate_body_axes_and_guards():
    # Person 0.55 m ahead of the robot (robot frame x): chassis front edge at 0.20, so the gap to the 0.30 m disc is 0.05.
    ahead = est(one_survivor(0.55, 0.0), [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)])
    assert abs(ahead["min_disc_gap_m"] - 0.05) < 0.005
    # Person 0.60 m to the left: the left guard's outer edge is at 0.232, so the gap is 0.068 (0.15 without the guards,
    # 0.10 with the axes swapped).
    left = est(one_survivor(0.0, 0.60), [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)])
    assert abs(left["min_disc_gap_m"] - 0.068) < 0.005
    # The same person with the robot turned 90 degrees to face them: the front edge is again 0.20 away.
    turned = est(one_survivor(0.0, 0.55), [(0.0, 0.0, math.pi / 2), (0.0, 0.0, math.pi / 2)])
    assert abs(turned["min_disc_gap_m"] - 0.05) < 0.005


def test_estimate_legs_are_inside_the_keep_out_disc():
    e = est(one_survivor(0.55, 0.0), [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)])
    # modelled legs reach about 0.21 m from the centre, so the gap to them is about 0.085 larger than to the disc
    assert 0.10 < e["min_legs_gap_m"] < 0.17 and e["min_legs_gap_m"] > e["min_disc_gap_m"] + 0.05
    inside = est(one_survivor(0.45, 0.0), [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)])
    assert inside["min_disc_gap_m"] < 0 < inside["min_legs_gap_m"]       # inside the keep-out zone, legs not touched


def test_legs_overlap_flag_for_drive_through_parked_on_and_clear_pass():
    person = one_survivor()
    through = score.contact_estimate(person, poses_along([(-1.0, 0.0, 0.0), (1.0, 0.0, 0.0)], 3.0))
    on_top = score.contact_estimate(person, poses_along([(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)], 3.0))
    clear = score.contact_estimate(person, poses_along([(-1.0, 1.5, 0.0), (1.0, 1.5, 0.0)], 3.0))
    for e in (through, on_top):
        assert e["legs_overlap"] is True and e["per_survivor"][0]["legs_overlap"] is True
        assert e["min_legs_gap_m"] == 0.0                      # the gap is clipped at 0: the flag is what tells overlap
    assert clear["legs_overlap"] is False and clear["min_legs_gap_m"] > 0.8


def test_legs_overlap_is_in_the_run_result_and_report():
    mem = memory([("S-0001", 1.0, 10.0)], [])
    mem["visited_poses"] = poses_along([(-1.0, 0.0, 0.0), (1.0, 0.0, 0.0)], 3.0)
    truth = one_survivor()
    r = score.score_run(truth, None, mem, None, None, None, {"run_id": "x", "variant": "ml_on"})
    assert r["legs_overlap"] is True
    assert score.score_run(truth, None, None, None, None, None, {})["legs_overlap"] is None
    assert "legs overlap: yes" in score.to_markdown([r], score.aggregate([r]))


def test_legs_gap_uses_the_survivor_yaw():
    # Person 0.55 m ahead. Turned 90 degrees, the legs' near edge is about 0.49 m away (gap about 0.29), not 0.34.
    e = est(one_survivor(0.55, 0.0, math.pi / 2), [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)])
    assert 0.25 < e["min_legs_gap_m"] < 0.33


def test_legs_gap_is_unchanged_when_the_whole_scene_is_turned():
    # Turning robot and person together by 30 degrees must not change the gap; a sign error in the robot heading
    # (or an ignored yaw) would. Heading 90 degrees alone cannot show it, the outline being symmetric.
    def gap(turn):
        c, s_ = math.cos(turn), math.sin(turn)
        px, py = 0.55 * c - 0.10 * s_, 0.55 * s_ + 0.10 * c
        return est(one_survivor(px, py, 0.3 + turn), [(0.0, 0.0, turn), (0.0, 0.0, turn)])["min_legs_gap_m"]
    base = gap(0.0)
    assert 0.05 < base < 0.2
    for turn in (math.radians(30), math.radians(-50), math.radians(115)):
        assert abs(gap(turn) - base) < 0.012, turn


def test_estimate_reports_pose_spacing_and_clearance_geometry_matches_the_xacro():
    full = score.contact_estimate(one_survivor(), [{"x": 0, "y": 0, "yaw": 0, "stamp": t} for t in (0, 3, 6, 89)])
    assert full["pose_dt_median_s"] == 3.0 and full["pose_dt_max_s"] == 83.0
    xacro = open(os.path.join(REPO, "src", "resq_robot_description", "urdf", "resq.urdf.xacro")).read()
    assert 'name="chassis_x" value="0.40"' in xacro and 'name="chassis_y" value="0.30"' in xacro
    assert 'size="0.13 0.082 0.10"' in xacro and "0.191" in xacro
    assert score.OUTLINE == ((0.0, 0.0, 0.40, 0.30), (0.0, 0.191, 0.13, 0.082), (0.0, -0.191, 0.13, 0.082))


def test_estimate_is_null_without_poses_and_is_in_the_run_result():
    assert score.contact_estimate(TRUTH, None) is None and score.contact_estimate(TRUTH, []) is None
    assert score.contact_estimate(None, poses_along([(0, 0, 0), (1, 0, 0)])) is None
    mem = memory([("S-0001", 1.0, 10.0)], [])
    mem["visited_poses"] = poses_along([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0)])
    r = score.score_run(TRUTH, None, mem, None, None, None, {})
    assert r["contact_estimate"]["wheel_plate_passes"] >= 1
    assert score.score_run(TRUTH, None, None, None, None, None, {})["contact_estimate"] is None


def test_clue_directed_states_entered():
    mem = memory([("S-0001", 1.0, 10.0)], [clue("C-1", 10.0)])
    for state, expected in (("REVISITING_LANDMARK", True), ("SEARCHING_CLUE_REGION", True), ("EXPLORING", False)):
        summ = {"state_history": [{"to": "EXPLORING"}, {"to": state}], "revisit_evidence": {}}
        assert score.score_run(TRUTH, summ, mem, None, None, None, {})["clue_directed_states_entered"] is expected
    assert score.score_run(TRUTH, None, mem, None, None, None, {})["clue_directed_states_entered"] is None


# 5 ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("kind,expected,tol", [("full", 1.0, 0.0), ("half", 0.5, 0.02), ("empty", 0.0, 0.0)])
def test_map_coverage(kind, expected, tol):
    res, origin = 0.05, (-4.0, -3.0)           # non-zero origin; the map spans x -4..4, y -3..3
    h, w = 120, 160
    pgm = np.full((h, w), 205, dtype=np.uint8)
    if kind == "full":
        pgm[:] = 254
    elif kind == "half":
        pgm[:, : w // 2] = 254                  # x < 0
    cov = score.map_coverage(TRUTH, pgm, res, origin)
    assert abs(cov - expected) <= tol + 1e-9


def test_map_coverage_row_order_asymmetric_truth():
    # A 5 x 1.5 m box fills the lower part of the room, so the floor is mostly above y = -0.5.
    truth = dict(TRUTH, obstacles=[{"name": "box", "kind": "debris", "shape": "box", "x": 0.0, "y": -1.25,
                                    "sx": 5.0, "sy": 1.5, "sz": 0.5, "yaw": 0.0}])
    res, origin = 0.05, (-4.0, -3.0)
    pgm = np.full((120, 160), 205, dtype=np.uint8)
    pgm[:60, :] = 254                           # image rows 0-59 are y > 0
    up = score.map_coverage(truth, pgm, res, origin)
    pgm[:] = 205
    pgm[60:, :] = 254                           # y < 0
    down = score.map_coverage(truth, pgm, res, origin)
    assert up > 0.7 and down < 0.3, (up, down)


def test_map_coverage_row_order_is_top_down():
    res, origin = 0.05, (-4.0, -3.0)
    pgm = np.full((120, 160), 205, dtype=np.uint8)
    pgm[:60, :] = 254                           # the top rows of the image are the largest y
    top = score.map_coverage(TRUTH, pgm, res, origin)
    pgm[:] = 205
    pgm[60:, :] = 254
    assert abs(top - 0.5) < 0.02 and abs(score.map_coverage(TRUTH, pgm, res, origin) - 0.5) < 0.02
    # a wedge only on y > 0 must count the same either way up: check by painting just the y in (0.5, 1.0) band
    pgm[:] = 205
    rows_hi = slice(int(120 - (1.0 + 3.0) / res), int(120 - (0.5 + 3.0) / res))
    pgm[rows_hi, :] = 254
    band = score.map_coverage(TRUTH, pgm, res, origin)
    assert 0.1 < band < 0.15                    # 0.5 m of a 4 m tall floor (inside the walls)


# 6 ---------------------------------------------------------------------------------------------------------------


def test_wilson():
    for k in (0, 2):
        lo, hi = score.wilson(k, 2)
        assert 0.0 <= lo <= hi <= 1.0
    lo, hi = score.wilson(5, 10)
    assert abs(lo - 0.237) < 0.002 and abs(hi - 0.763) < 0.002
    assert score.wilson(0, 0) == (0.0, 1.0)


# 7 ---------------------------------------------------------------------------------------------------------------


def result(run_id, outcome, success, variant="ml_on", seed=1, rescued=2, total=2, commit="abc", **kw):
    r = {"run_id": run_id, "world": f"rw_{seed:04d}", "variant": variant, "outcome": outcome,
         "mission_success": success, "rescued": rescued, "survivors_total": total, "false_rescues": 0,
         "returned_to_base": success, "elapsed_sec": 600.0 if outcome == "completed" else None,
         "collisions": {"episodes": 1, "seconds": 0.5, "models": ["wall_1"], "survivor_contacts": 0},
         "map_coverage": 0.9, "clues": [], "position_error_m": {"mean": 0.2, "max": 0.3, "per_match": [0.2, 0.3]},
         "commit": commit, "dirty": False, "interruptions": [], "blockage": None}
    r.update(kw)
    return r


def test_report_with_success_crash_and_timeout(tmp_path):
    results = tmp_path / "results"
    results.mkdir()
    rows = [result("ev_b_rw_0001_ml_on", "completed", True), result("ev_b_rw_0002_ml_on", "crashed", False, seed=2,
            rescued=None, total=4, collisions=None), result("ev_b_rw_0003_ml_on", "timeout", False, seed=3, rescued=1)]
    for r in rows:
        (results / f"{r['run_id']}.result.json").write_text(json.dumps(r))
    (tmp_path / "batch.json").write_text(json.dumps({"batch": "b"}))
    doc = score.write_report(str(tmp_path))
    md = (tmp_path / "report.md").read_text()
    v = doc["aggregate"]["variants"]["ml_on"]
    assert v["n_runs"] == 3
    assert (v["rescued"], v["survivors"]) == (3, 8) and v["runs_without_memory"] == 1   # 2/2 + 0/4 + 1/2
    assert "n = 3" in md
    for r in rows:
        assert r["run_id"] in md
    assert "crashed" in md and "timeout" in md and "not measured" in md
    assert json.load(open(tmp_path / "report.json"))["aggregate"]["variants"]["ml_on"]["success"][:2] == [1, 3]


def test_report_keeps_unscored_failed_generation_and_not_run_runs(tmp_path):
    results = tmp_path / "results"
    results.mkdir()
    ids = [f"ev_b_rw_000{i}_ml_on" for i in (1, 2, 3, 4)]
    (tmp_path / "batch.json").write_text(json.dumps({"batch": "b", "runs": [
        {"run_id": i, "world": f"rw_000{k}", "variant": "ml_on", "seed": k} for k, i in enumerate(ids, 1)]}))
    (results / f"{ids[0]}.result.json").write_text(json.dumps(result(ids[0], "completed", True)))
    (results / f"{ids[1]}.outcome.json").write_text(json.dumps({"run_id": ids[1], "outcome": "completed"}))   # not scored
    (results / f"{ids[2]}.failure.json").write_text(json.dumps({"status": "world_generation_failed"}))
    doc = score.write_report(str(tmp_path))                                                                   # ids[3]: not run
    md = (tmp_path / "report.md").read_text()
    assert doc["aggregate"]["variants"]["ml_on"]["n_runs"] == 3          # attempted: scored, not scored, generation failed
    assert ids[1] in md and "not_scored" in md and "world_generation_failed" in md
    assert ids[3] in md and "not run" in md
    assert score.main(["report", "--batch-dir", str(tmp_path)]) == 0     # the report itself worked; the runner decides the exit code
    assert "planned 4, attempted 3" in md


def test_unscored_run_keeps_its_survivors_in_the_pooled_denominator(tmp_path):
    (tmp_path / "results").mkdir()
    (tmp_path / "worlds").mkdir()
    (tmp_path / "worlds" / "rw_0002.truth.json").write_text(json.dumps(TRUTH))       # 4 survivors
    ids = ["ev_b_rw_0001_ml_on", "ev_b_rw_0002_ml_on"]
    (tmp_path / "batch.json").write_text(json.dumps({"batch": "b", "runs": [
        {"run_id": ids[0], "world": "rw_0001", "variant": "ml_on", "seed": 1},
        {"run_id": ids[1], "world": "rw_0002", "variant": "ml_on", "seed": 2}]}))
    (tmp_path / "results" / f"{ids[0]}.result.json").write_text(json.dumps(result(ids[0], "completed", True)))
    (tmp_path / "results" / f"{ids[1]}.outcome.json").write_text(json.dumps({"run_id": ids[1], "outcome": "completed"}))
    v = score.write_report(str(tmp_path))["aggregate"]["variants"]["ml_on"]
    assert (v["rescued"], v["survivors"]) == (2, 6)                                   # 2/2 + 0/4


def test_batch_without_a_run_list_falls_back_to_seeds_and_variants(tmp_path):
    (tmp_path / "results").mkdir()
    (tmp_path / "batch.json").write_text(json.dumps({"batch": "b", "seeds": [1, 2], "variants": ["ml_on", "ml_off"],
                                                     "baseline": True, "lighting": "dusk"}))
    rid = "ev_b_rw_0001_dusk_ml_on"
    (tmp_path / "results" / f"{rid}.result.json").write_text(json.dumps(result(rid, "completed", True)))
    (tmp_path / "results" / "ev_b_rw_0002_dusk_ml_off.outcome.json").write_text(
        json.dumps({"run_id": "ev_b_rw_0002_dusk_ml_off", "outcome": "crashed"}))
    doc = score.write_report(str(tmp_path))
    md = (tmp_path / "report.md").read_text()
    assert "ev_b_rw_0002_dusk_ml_off" in md and "not_scored" in md                    # attempted, unscored
    assert "ev_b_resq_disaster_eval_ml_on" in md and "not run" in md                  # planned, never started
    assert len(doc["aggregate"]["not_run"]) == 4 and "planned 6, attempted 2" in md


def test_report_command_prints_its_warnings(tmp_path, capsys):
    (tmp_path / "batch.json").write_text(json.dumps({"batch": "b", "seeds": [1], "variants": ["ml_on"]}))
    assert score.main(["report", "--batch-dir", str(tmp_path)]) == 0
    assert "WARNING: not run: ev_b_rw_0001_ml_on" in capsys.readouterr().out


def test_report_shows_extra_columns_and_clue_goals():
    r = result("a", "completed", True, clues=[{"outcome": "target_rescued_after", "clue_directed_goal_sent": False}],
               false_landmarks=2, survivors_detected=2, nav_failures=3,
               contact_estimate={"wheel_plate_passes": 1, "per_survivor": [{}, {}], "min_disc_gap_m": -0.1, "min_legs_gap_m": 0.02, "legs_overlap": False,
                             "pose_dt_median_s": 3.0, "pose_dt_max_s": 83.0})
    md = score.to_markdown([r], score.aggregate([r]))
    for text in ("false landmarks", "detected", "nav failures", "no goal", "1 of 2 (disc -0.100, legs 0.020, legs overlap: no; poses 3.0 s median, 83.0 s max apart)", "ESTIMATED", "nothing lower than about 6 cm"):
        assert text in md, text


def test_report_pairs_and_warnings():
    rs = [result("a", "completed", True, "ml_on", 1, commit="c1"), result("b", "completed", True, "ml_off", 1, rescued=1,
          commit="c2", dirty=True, interruptions=["ev_x.interrupted1"], collisions={"episodes": 3, "seconds": 1, "models": [], "survivor_contacts": 0})]
    agg = score.aggregate(rs)
    assert agg["pairs"]["n_pairs"] == 1 and agg["pairs"]["differences"][0]["rescued"] == 1
    assert agg["pairs"]["differences"][0]["collisions"] == -2
    assert len(agg["warnings"]) == 2 and agg["interruptions"][0]["run_id"] == "b"
    md = score.to_markdown(rs, agg)
    assert "no significance claim" in md and "1 pairs" in md


# 8 ---------------------------------------------------------------------------------------------------------------


class Fake:
    """Stands in for the subprocess module in run_batch."""

    def __init__(self, root, ps="", complete=True, interrupt=False, ps_a="", gen_fails=False, score_fails=False,
                 run_fails=False, real_scorer=False):
        self.real_scorer = real_scorer
        self.root, self.ps, self.complete, self.interrupt = root, ps, complete, interrupt
        self.ps_a, self.gen_fails, self.score_fails, self.run_fails = ps_a, gen_fails, score_fails, run_fails
        self.calls = []

    def _path(self, p):
        return os.path.join(self.root, p[len("/ws/"):]) if p.startswith("/ws/") else p

    def run(self, cmd, **kw):
        self.calls.append(list(cmd))
        out = types.SimpleNamespace(returncode=0, stdout="", stderr="")
        if cmd[:3] == ["docker", "ps", "-a"]:
            out.stdout = self.ps_a
        elif cmd[:2] == ["docker", "ps"]:
            out.stdout = self.ps
        elif cmd[:2] == ["git", "-C"] and "diff" in cmd:
            out.stdout = "diff text"
        elif cmd[:2] == ["docker", "run"] and self.run_fails:
            out.returncode, out.stderr = 125, "no such image"
        elif cmd[:2] == ["docker", "run"]:
            self.truth_present_at_start = any(
                os.path.exists(os.path.join(self.root, "runs", d, "truth.json"))
                for d in os.listdir(os.path.join(self.root, "runs")) if d.startswith("ev_"))
            if self.complete:
                run_id = cmd[cmd.index("--label") + 1].split("=", 1)[1]
                d = os.path.join(self.root, "runs", run_id)
                os.makedirs(d, exist_ok=True)
                open(os.path.join(d, "mission_summary.json"), "w").write("{}")
        elif cmd[:2] == ["docker", "inspect"]:
            if self.interrupt:
                raise KeyboardInterrupt
            out.stdout = "false"
        elif cmd[0].endswith("dev.sh") and "random_world.py" in cmd[2] and self.gen_fails:
            out.returncode, out.stderr = 1, "boom"
        elif cmd[0].endswith("dev.sh") and "score.py" in cmd[2] and self.real_scorer and not (
                self.score_fails and cmd[3] == "run"):
            argv = [self._path(a) if a.startswith("/ws/") else a for a in cmd[3:]]
            out.returncode = score.main(argv)
        elif cmd[0].endswith("dev.sh") and "score.py" in cmd[2] and cmd[3] == "run" and self.score_fails:
            out.returncode, out.stderr = 1, "score boom"
        elif cmd[0].endswith("dev.sh") and "random_world.py" in cmd[2]:
            name = cmd[cmd.index("--seed") + 1] if "--seed" in cmd else None
            world = f"rw_{int(name):04d}" if name else "resq_disaster_eval"
            if "--lighting" in cmd:
                world += "_" + cmd[cmd.index("--lighting") + 1]
            d = self._path(cmd[cmd.index("--out") + 1])
            os.makedirs(d, exist_ok=True)
            for ext, text in ((".sdf", "<sdf/>"), (".mission.yaml", "mission_manager:\n  ros__parameters: {}\n"),
                              (".truth.json", "{}")):
                open(os.path.join(d, world + ext), "w").write(text)
        elif cmd[0].endswith("dev.sh") and "score.py" in cmd[2] and cmd[3] == "run":
            open(self._path(cmd[cmd.index("--out") + 1]), "w").write("{}")
        return out

    def names(self, verb):
        return [c for c in self.calls if c[:2] == ["docker", verb]]


@pytest.fixture
def repo(tmp_path, monkeypatch):
    for m in (run_batch.YOLO, run_batch.ML):
        p = tmp_path / m
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("x")
    (tmp_path / "runs").mkdir()
    monkeypatch.setattr(run_batch, "ROOT", str(tmp_path))
    monkeypatch.setattr(run_batch.time, "sleep", lambda s: None)
    return tmp_path


def install(monkeypatch, fake):
    monkeypatch.setattr(run_batch, "subprocess", fake)


def test_seed_parser():
    assert run_batch.parse_seeds("1,2,5-8") == [1, 2, 5, 6, 7, 8]
    assert run_batch.parse_seeds("3, 3,4") == [3, 4]
    with pytest.raises(ValueError):
        run_batch.parse_seeds("5-2")


def test_dry_run_touches_nothing_and_reverses_variants_every_second_seed(repo, monkeypatch, capsys):
    fake = Fake(str(repo))
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "d", "--seeds", "1,2", "--variants", "ml_on,ml_off", "--dry-run"]) == 0
    lines = capsys.readouterr().out.splitlines()
    assert [ln.split(":")[0] for ln in lines] == ["ev_d_rw_0001_ml_on", "ev_d_rw_0001_ml_off",
                                                    "ev_d_rw_0002_ml_off", "ev_d_rw_0002_ml_on"]
    assert fake.calls == [] and not (repo / "runs" / "eval").exists()


def test_finished_runs_are_skipped(repo, monkeypatch):
    fake = Fake(str(repo))
    install(monkeypatch, fake)
    res = repo / "runs" / "eval" / "s" / "results"
    res.mkdir(parents=True)
    (res / "ev_s_rw_0001_ml_on.result.json").write_text("{}")
    assert run_batch.main(["--batch", "s", "--seeds", "1"]) == 0
    assert fake.names("run") == [] and fake.names("stop") == []


def test_full_run_writes_outcome_copies_truth_after_mission_and_cleans_up(repo, monkeypatch):
    fake = Fake(str(repo))
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "f", "--seeds", "1", "--block-at", "60"]) == 0
    assert len(fake.names("run")) == 1
    run = fake.names("run")[0]
    assert "resq_eval_f" in run and "resq.eval=ev_f_rw_0001_ml_on" in run and "60.0" in run
    assert fake.truth_present_at_start is False                       # truth is not in any run dir during a mission
    assert (repo / "runs" / "ev_f_rw_0001_ml_on" / "truth.json").exists()
    outcome = json.load(open(repo / "runs/eval/f/results/ev_f_rw_0001_ml_on.outcome.json"))
    assert outcome["outcome"] == "completed" and outcome["variant"] == "ml_on" and outcome["world"] == "rw_0001"
    assert [c[-1] for c in fake.names("stop")] == ["resq_eval_f"] and [c[-1] for c in fake.names("rm")] == ["resq_eval_f"]
    assert os.path.exists(repo / "runs" / "ev_f_rw_0001_ml_on" / "mission.log")
    # ml_off overlay carries the penalty override
    assert json.load(open(repo / "runs/eval/f/batch.json"))["block_at"] == 60.0


def test_ml_off_overlay_and_crash_outcome(repo, monkeypatch):
    fake = Fake(str(repo), complete=False)
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "c", "--seeds", "1", "--variants", "ml_off"]) == 0
    overlay = (repo / "runs/eval/c/worlds/ev_c_rw_0001_ml_off.overlay.yaml").read_text()
    assert "ml_penalty_weight: 0.0" in overlay and "mission_manager" in overlay
    outcome = json.load(open(repo / "runs/eval/c/results/ev_c_rw_0001_ml_off.outcome.json"))
    assert outcome["outcome"] == "crashed"


def test_foreign_container_gives_exit_3_and_is_never_touched(repo, monkeypatch, capsys):
    fake = Fake(str(repo), ps="someone_elses_sim\t\n")
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "x", "--seeds", "1"]) == 3
    assert "someone_elses_sim" in capsys.readouterr().err
    assert fake.names("stop") == [] and fake.names("rm") == [] and fake.names("run") == []


def test_own_leftover_container_may_be_removed_but_nothing_else(repo, monkeypatch):
    fake = Fake(str(repo), ps="resq_eval_o\tev_o_rw_0001_ml_on\n")
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "o", "--seeds", "1"]) == 0
    assert all(c[-1] == "resq_eval_o" for c in fake.names("rm"))


def test_ctrl_c_stops_only_the_named_container_and_writes_no_outcome(repo, monkeypatch):
    fake = Fake(str(repo), complete=False, interrupt=True)
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "k", "--seeds", "1"]) == 130
    assert [c[-1] for c in fake.names("stop")] == ["resq_eval_k"] and [c[-1] for c in fake.names("rm")] == ["resq_eval_k"]
    assert not list((repo / "runs/eval/k").glob("results/*.outcome.json"))


def test_resume_with_different_settings_exits_2(repo, monkeypatch):
    fake = Fake(str(repo))
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "r", "--seeds", "1"]) == 0
    assert run_batch.main(["--batch", "r", "--seeds", "2", "--wall-limit", "100"]) == 2
    assert run_batch.main(["--batch", "r", "--seeds", "1,2"]) == 0
    assert sorted(json.load(open(repo / "runs/eval/r/batch.json"))["seeds"]) == [1, 2]


def test_interrupted_run_directory_is_set_aside(repo, monkeypatch):
    stale = repo / "runs" / "ev_i_rw_0001_ml_on"
    stale.mkdir()
    (stale / "contacts.json").write_text("{}")
    fake = Fake(str(repo))
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "i", "--seeds", "1"]) == 0
    assert (repo / "runs" / "ev_i_rw_0001_ml_on.interrupted1" / "contacts.json").exists()
    outcome = json.load(open(repo / "runs/eval/i/results/ev_i_rw_0001_ml_on.outcome.json"))
    assert outcome["interruptions"] == ["ev_i_rw_0001_ml_on.interrupted1"]


def test_world_generation_failure_is_recorded_and_exits_nonzero(repo, monkeypatch):
    fake = Fake(str(repo), gen_fails=True)
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "g", "--seeds", "1,2"]) == 4
    assert fake.names("run") == []
    assert len(list((repo / "runs/eval/g/results").glob("*.failure.json"))) == 2
    batch = json.load(open(repo / "runs/eval/g/batch.json"))
    assert [r["run_id"] for r in batch["runs"]] == ["ev_g_rw_0001_ml_on", "ev_g_rw_0002_ml_on"]


def test_scoring_failure_exits_nonzero_but_keeps_the_outcome(repo, monkeypatch):
    fake = Fake(str(repo), score_fails=True)
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "sf", "--seeds", "1"]) == 4
    assert (repo / "runs/eval/sf/results/ev_sf_rw_0001_ml_on.outcome.json").exists()
    assert not (repo / "runs/eval/sf/results/ev_sf_rw_0001_ml_on.result.json").exists()


def test_container_that_never_started_is_infrastructure_failure_not_a_crash(repo, monkeypatch):
    fake = Fake(str(repo), run_fails=True)
    install(monkeypatch, fake)
    run_batch.main(["--batch", "inf", "--seeds", "1"])
    outcome = json.load(open(repo / "runs/eval/inf/results/ev_inf_rw_0001_ml_on.outcome.json"))
    assert outcome["outcome"] == "infrastructure_failure"


def test_stopped_leftover_of_this_batch_is_removed_by_exact_name_only(repo, monkeypatch):
    fake = Fake(str(repo), ps_a="resq_eval_l\tev_l_rw_0001_ml_on\n")
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "l", "--seeds", "1"]) == 0
    removed = [c for c in fake.names("rm") if "-f" in c]
    assert removed == [["docker", "rm", "-f", "resq_eval_l"]]
    assert not any("envsync" in " ".join(c) for c in fake.calls)


def test_outcome_records_a_working_tree_hash(repo, monkeypatch):
    fake = Fake(str(repo))
    install(monkeypatch, fake)
    run_batch.main(["--batch", "h", "--seeds", "1"])
    outcome = json.load(open(repo / "runs/eval/h/results/ev_h_rw_0001_ml_on.outcome.json"))
    assert len(outcome["diff_sha"]) == 16 and outcome["diff_sha"] != run_batch.hashlib.sha256(b"").hexdigest()[:16]


def test_refused_docker_run_does_not_stop_or_remove_anything(repo, monkeypatch):
    fake = Fake(str(repo), run_fails=True)
    install(monkeypatch, fake)
    run_batch.main(["--batch", "ref", "--seeds", "1"])
    assert fake.names("stop") == [] and fake.names("rm") == [] and fake.names("logs") == []


def test_leftover_with_a_foreign_label_or_similar_name_is_not_removed(repo, monkeypatch):
    fake = Fake(str(repo), ps_a="resq_eval_n\tsomeone_else\nresq_eval_n2\tev_n2_x\nenvsync-app\tev_n_x\n")
    install(monkeypatch, fake)
    run_batch.main(["--batch", "n", "--seeds", "1"])
    assert [c for c in fake.names("rm") if "-f" in c] == []
    assert not any("envsync" in " ".join(c) for c in fake.calls)


def test_exit_codes_with_the_real_scorer(repo, monkeypatch, capsys):
    # generation failure
    fake = Fake(str(repo), gen_fails=True, real_scorer=True)
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "e1", "--seeds", "1"]) == 4
    assert "report failed" not in capsys.readouterr().err
    assert "world_generation_failed" in (repo / "runs/eval/e1/report.md").read_text()
    # a batch of nothing but infrastructure failures must not exit 0
    fake = Fake(str(repo), run_fails=True, real_scorer=True)
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "e2", "--seeds", "1"]) == 4
    assert "infrastructure_failure" in (repo / "runs/eval/e2/report.md").read_text()
    # an attempted run that cannot be scored
    fake = Fake(str(repo), score_fails=True, real_scorer=True)
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "e3", "--seeds", "1"]) == 4
    assert "not_scored" in (repo / "runs/eval/e3/report.md").read_text()
    # a clean batch
    fake = Fake(str(repo), real_scorer=True)
    install(monkeypatch, fake)
    assert run_batch.main(["--batch", "e4", "--seeds", "1"]) == 0
    assert "ev_e4_rw_0001_ml_on" in (repo / "runs/eval/e4/report.md").read_text()


def test_missing_model_exits_1(repo, monkeypatch):
    os.remove(repo / run_batch.YOLO)
    install(monkeypatch, Fake(str(repo)))
    assert run_batch.main(["--batch", "m", "--seeds", "1"]) == 1
