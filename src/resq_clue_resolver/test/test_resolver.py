import math

import numpy as np

from resq_clue_resolver.resolver import (AMBIGUOUS, INVALID, PENDING_LANDMARK, REGION_READY, UNSUPPORTED,
                                         LandmarkView, ResolverConfig, enclosing_circle, rasterize_region,
                                         relation_satisfied, resolve, search_viewpoints, validate_clue)
from resq_clue_resolver.rooms import RoomMask

CFG = ResolverConfig()


def clue(relation="BESIDE", lm_type="RED_TANK", radius=0.0):
    return {"clue_id": "C-0001", "source_survivor_id": "S-0001", "target_entity_type": "SURVIVOR",
            "landmark_type": lm_type, "spatial_relation": relation, "search_radius_m": radius}


def lm(id_, x, y, conf=0.9, status="CONFIRMED", lm_type="RED_TANK", seen=10.0, rev=5, observer=None):
    return LandmarkView(id_, lm_type, x, y, conf, status, 1.0, seen, rev, observer)


def test_validation_rejects_free_text_and_unknown_vocab():
    bad = clue(relation="somewhere behind the tank", lm_type="DRAGON")
    errors = validate_clue(bad, CFG)
    assert any("spatial_relation" in e for e in errors)
    assert any("landmark_type" in e for e in errors)
    assert resolve(bad, [], 0, CFG).status == INVALID


def test_validation_rejects_negative_radius():
    assert validate_clue(clue(radius=-1), CFG)


def test_zero_candidates_pending():
    r = resolve(clue(), [], 20.0, CFG)
    assert r.status == PENDING_LANDMARK


def test_tentative_landmark_is_not_used():
    r = resolve(clue(), [lm("L-0001", 4, 2, status="TENTATIVE")], 20.0, CFG)
    assert r.status == PENDING_LANDMARK
    assert r.candidate_ids == ["L-0001"]


def test_low_confidence_and_stale_filtered():
    assert resolve(clue(), [lm("L-0001", 4, 2, conf=0.5)], 20.0, CFG).status == PENDING_LANDMARK
    assert resolve(clue(), [lm("L-0001", 4, 2, seen=0.0)], 10_000.0, CFG).status == PENDING_LANDMARK


def test_one_candidate_region_ready_with_memory_reference():
    r = resolve(clue(), [lm("L-0001", 4, 2, rev=7), lm("L-0002", 0, 0, lm_type="BLUE_CONTAINER")], 20.0, CFG)
    assert r.status == REGION_READY
    assert r.candidate_ids == ["L-0001"]
    assert r.target == (4, 2)
    assert r.radius_m == CFG.default_beside_radius_m
    assert r.memory_reference_revision == 7
    assert r.landmark_first_seen == 1.0


def test_explicit_radius_overrides_default():
    r = resolve(clue("NEAR", radius=3.0), [lm("L-0001", 4, 2)], 20.0, CFG)
    assert r.radius_m == 3.0


def test_two_distinct_candidates_ambiguous_not_silently_chosen():
    r = resolve(clue(), [lm("L-0001", 0, 0, conf=0.8), lm("L-0002", 8, 0, conf=0.95)], 20.0, CFG)
    assert r.status == AMBIGUOUS
    assert r.target is None
    assert r.candidate_ids == ["L-0002", "L-0001"]


def test_near_duplicate_records_merged():
    r = resolve(clue(), [lm("L-0001", 4, 2, conf=0.8), lm("L-0002", 4.2, 2.1, conf=0.95)], 20.0, CFG)
    assert r.status == REGION_READY
    assert r.candidate_ids == ["L-0002"]


def test_inside_without_room_uses_bounded_fallback():
    r = resolve(clue("INSIDE"), [lm("L-0001", 4, 2)], 20.0, CFG)
    assert r.status == REGION_READY and r.radius_m == 2.5
    assert "room not separable" in r.basis


def room_mask(x0, x1, y0, y1, res=0.1):
    w, h = int(round((x1 - x0) / res)), int(round((y1 - y0) / res))
    return RoomMask(res, x0, y0, np.ones((h, w), dtype=bool), (x1 - x0) * (y1 - y0))


def test_inside_with_room():
    room = room_mask(3, 7, 0, 4)
    finder = lambda x, y: (room, "ok")  # noqa: E731
    r = resolve(clue("INSIDE"), [lm("L-0001", 4, 2)], 20.0, CFG, finder)
    assert r.status == REGION_READY and r.room == room
    assert relation_satisfied("INSIDE", r.target, (6, 3), r.radius_m, room)
    assert not relation_satisfied("INSIDE", r.target, (8, 3), r.radius_m, room)
    assert r.radius_m >= 2.0


def test_relation_distance():
    assert relation_satisfied("BESIDE", (0, 0), (1.0, 1.0), 1.5)
    assert not relation_satisfied("BESIDE", (0, 0), (1.5, 1.5), 1.5)


def test_viewpoints_face_centre_sorted_and_filtered():
    vps = search_viewpoints((0, 0), (5, 0), CFG, is_free=lambda x, y: y >= -0.01)
    assert vps[0][0] > 1.0  # nearest to robot first
    assert all(y >= -0.01 for _, y, _ in vps)
    for x, y, yaw in vps:
        diff = math.atan2(math.sin(math.atan2(-y, -x) - yaw), math.cos(math.atan2(-y, -x) - yaw))
        assert abs(diff) < 1e-9


def test_compass_relations_accept_axis_and_50_degrees_reject_70_and_opposite():
    axes = {"NORTH_OF": 90, "SOUTH_OF": -90, "EAST_OF": 0, "WEST_OF": 180}
    for rel, deg in axes.items():
        r = resolve(clue(rel), [lm("L-0001", 4, 2)], 20.0, CFG)
        assert r.status == REGION_READY and r.radius_m == 3.0

        def at(offset, dist=2.0):
            a = math.radians(deg + offset)
            return (4 + dist * math.cos(a), 2 + dist * math.sin(a))
        sat = lambda pt: relation_satisfied(rel, r.target, pt, r.radius_m, heading_rad=r.heading_rad)  # noqa: E731
        assert sat(at(0)) and sat(at(50)) and sat(at(-50))
        assert not sat(at(70)) and not sat(at(-70)) and not sat(at(180))
        assert not sat(at(0, dist=3.5))


def test_north_offset_turns_north_into_minus_x():
    cfg = ResolverConfig(north_offset_deg=90.0)
    r = resolve(clue("NORTH_OF"), [lm("L-0001", 4, 2)], 20.0, cfg)
    assert relation_satisfied("NORTH_OF", r.target, (2.0, 2.0), r.radius_m, heading_rad=r.heading_rad)
    assert not relation_satisfied("NORTH_OF", r.target, (4.0, 4.0), r.radius_m, heading_rad=r.heading_rad)


def test_behind_uses_first_observer_and_is_unsupported_without_one():
    r = resolve(clue("BEHIND"), [lm("L-0001", 4, 0, observer=(0.0, 0.0))], 20.0, CFG)
    assert r.status == REGION_READY
    sat = lambda pt: relation_satisfied("BEHIND", r.target, pt, r.radius_m, heading_rad=r.heading_rad)  # noqa: E731
    assert sat((5.5, 0.0)) and not sat((2.5, 0.0))
    r = resolve(clue("BEHIND"), [lm("L-0001", 4, 0)], 20.0, CFG)
    assert r.status == UNSUPPORTED and "viewpoint" in r.reason


def test_viewpoints_put_relevant_side_first_and_blocked_last():
    vps = search_viewpoints((0, 0), (5, 0), CFG, in_region=lambda x, y: x < 0)
    assert vps[0][0] < 0 and len(vps) <= CFG.max_search_viewpoints
    for i, a in enumerate(vps):
        assert all(math.hypot(a[0] - b[0], a[1] - b[1]) >= CFG.viewpoint_min_separation_m for b in vps[:i])
    blocked = search_viewpoints((0, 0), (5, 0), CFG, is_blocked=lambda x, y: x > 0)
    assert blocked[0][0] <= 0 and blocked[-1][0] > 0


def test_every_raster_cell_satisfies_the_relation_and_circle_encloses_it():
    for rel, offset in (("NORTH_OF", None), ("NEAR", None), ("BEHIND", (0.0, 0.0))):
        c = clue(rel)
        r = resolve(c, [lm("L-0001", 4, 1, observer=offset)], 20.0, CFG)
        cells, ox, oy = rasterize_region(c, r, CFG)
        assert cells.any()
        rows, cols = np.nonzero(cells)
        for row, col in zip(rows[::7], cols[::7]):
            pt = (ox + (col + 0.5) * 0.1, oy + (row + 0.5) * 0.1)
            assert relation_satisfied(rel, r.target, pt, r.radius_m, heading_rad=r.heading_rad)
        fx, fy, fr = enclosing_circle(cells, ox, oy, 0.1, r)
        if rel == "NEAR":
            assert (fx, fy, fr) == (4, 1, 2.5)
        else:
            far = max(math.hypot(ox + (c_ + 0.5) * 0.1 - fx, oy + (r_ + 0.5) * 0.1 - fy) for r_, c_ in zip(rows, cols))
            assert far <= fr


def test_infinite_or_absurd_radius_is_invalid():
    for r in (float("inf"), 1e9):
        assert validate_clue(clue(radius=r), CFG)
        assert resolve(clue(radius=r), [lm("L-0001", 4, 2)], 20.0, CFG).status == INVALID
