import math

from resq_clue_resolver.resolver import (AMBIGUOUS, INVALID, PENDING_LANDMARK, REGION_READY, UNSUPPORTED,
                                         LandmarkView, ResolverConfig, Room, relation_satisfied, resolve,
                                         search_viewpoints, validate_clue)

CFG = ResolverConfig()


def clue(relation="BESIDE", lm_type="RED_TANK", radius=0.0):
    return {"clue_id": "C-0001", "source_survivor_id": "S-0001", "target_entity_type": "SURVIVOR",
            "landmark_type": lm_type, "spatial_relation": relation, "search_radius_m": radius}


def lm(id_, x, y, conf=0.9, status="CONFIRMED", lm_type="RED_TANK", seen=10.0, rev=5):
    return LandmarkView(id_, lm_type, x, y, conf, status, 1.0, seen, rev)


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


def test_inside_without_rooms_unsupported():
    assert resolve(clue("INSIDE"), [lm("L-0001", 4, 2)], 20.0, CFG).status == UNSUPPORTED


def test_inside_with_room():
    room = Room("room_b", 3, 0, 7, 4)
    r = resolve(clue("INSIDE"), [lm("L-0001", 4, 2)], 20.0, CFG, [room])
    assert r.status == REGION_READY and r.room == room
    assert relation_satisfied("INSIDE", r.target, (6, 3), r.radius_m, room)
    assert not relation_satisfied("INSIDE", r.target, (8, 3), r.radius_m, room)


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
