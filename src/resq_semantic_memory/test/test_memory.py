import json
import os

import pytest

from resq_semantic_memory.memory import (CONFIRMED, LOCATED, RESCUED, STALE, TENTATIVE, UNVERIFIED,
                                         MemoryConfig, Observation, Pose2D, SemanticMemory,
                                         StatusTransitionError, write_atomic)


def person(x, y, t, conf=0.9):
    return Observation("PERSON", x, y, conf, t, 0.4)


def tank(x, y, t, conf=0.9):
    return Observation("RED_TANK", x, y, conf, t, 0.3)


@pytest.fixture
def mem():
    return SemanticMemory("test", MemoryConfig())


def test_repeated_frames_update_one_survivor(mem):
    for i in range(50):
        mem.associate_survivor(person(3.0 + 0.05 * (i % 3), 6.0, float(i)))
    assert len(mem.survivors) == 1
    rec = mem.survivors[0]
    assert rec.observation_count == 50
    assert rec.status == LOCATED
    assert rec.uncertainty_m < 0.4
    assert rec.first_seen == 0.0 and rec.last_seen == 49.0


def test_survivor_needs_min_observations_before_located(mem):
    mem.associate_survivor(person(1, 1, 0))
    assert mem.survivors[0].status == UNVERIFIED
    mem.associate_survivor(person(1, 1, 1))
    assert mem.survivors[0].status == UNVERIFIED
    mem.associate_survivor(person(1, 1, 2))
    assert mem.survivors[0].status == LOCATED


def test_far_detection_creates_new_survivor(mem):
    mem.associate_survivor(person(0, 0, 0))
    r = mem.associate_survivor(person(5, 5, 1))
    assert r.outcome == "NEW"
    assert [s.id for s in mem.survivors] == ["S-0001", "S-0002"]


def test_ambiguous_detection_does_not_merge(mem):
    mem.associate_survivor(person(0.0, 0.0, 0))
    mem.associate_survivor(person(1.2, 0.0, 0))
    r = mem.associate_survivor(person(0.6, 0.0, 1))
    assert r.outcome == "AMBIGUOUS"
    assert set(r.candidate_ids) == {"S-0001", "S-0002"}
    assert all(s.observation_count == 1 for s in mem.survivors)
    assert mem.mission_events[-1]["event_type"] == "SURVIVOR_ASSOCIATION_AMBIGUOUS"


def test_rescued_never_reverts(mem):
    for i in range(3):
        mem.associate_survivor(person(2, 2, i))
    mem.update_survivor_status("S-0001", RESCUED, 3.0, "LOCAL-SIM-CONF-0001")
    r = mem.associate_survivor(person(2.1, 2.0, 10))
    assert r.outcome == "MATCHED_RESCUED"
    assert mem.survivors[0].status == RESCUED
    assert len(mem.survivors) == 1
    with pytest.raises(StatusTransitionError):
        mem.update_survivor_status("S-0001", LOCATED, 11.0)


def test_rescued_requires_confirmation_id(mem):
    mem.associate_survivor(person(2, 2, 0))
    with pytest.raises(StatusTransitionError):
        mem.update_survivor_status("S-0001", RESCUED, 1.0)
    assert mem.survivors[0].status == UNVERIFIED


def test_landmark_single_frame_is_tentative(mem):
    lm = mem.add_or_update_landmark(tank(4, 2, 0, conf=0.99))
    assert lm.status == TENTATIVE
    assert lm.confidence < 0.65


def test_landmark_aggregation_confirms(mem):
    for i in range(4):
        lm = mem.add_or_update_landmark(tank(4.0 + 0.1 * i, 2.0, float(i)))
    assert len(mem.landmarks) == 1
    assert lm.status == CONFIRMED
    assert lm.observation_count == 4
    assert 4.0 < lm.pose.x < 4.3
    assert lm.created_revision < lm.updated_revision


def test_landmark_types_kept_separate(mem):
    mem.add_or_update_landmark(tank(1, 1, 0))
    mem.add_or_update_landmark(Observation("BLUE_CONTAINER", 1.1, 1.0, 0.9, 1))
    assert len(mem.landmarks) == 2
    assert len(mem.get_landmarks("RED_TANK")) == 1


def test_mark_stale(mem):
    mem.associate_survivor(person(1, 1, 0))
    assert mem.mark_stale(200.0) == ["S-0001"]
    assert mem.survivors[0].status == STALE


def test_save_and_reload_roundtrip(mem, tmp_path):
    for i in range(3):
        mem.add_or_update_landmark(tank(4, 2, i))
        mem.associate_survivor(person(1, 1, i))
    mem.update_survivor_status("S-0001", RESCUED, 5.0, "LOCAL-SIM-CONF-0001")
    mem.add_clue({"clue_id": "C-0001", "landmark_type": "RED_TANK"})
    mem.update_clue_status("C-0001", "RESOLVED", reason="ok")
    mem.record_visited_pose(Pose2D(0, 0), 1.0)
    mem.record_route_attempt(Pose2D(0, 0), Pose2D(1, 1), "SUCCEEDED", 2.0, "EXPLORE")
    mem.record_blocked_region(2, 2, 0.5, 3.0, "nav failure")
    path = tmp_path / "run" / "semantic_memory.json"
    mem.save_atomic(str(path))
    assert not [p for p in os.listdir(path.parent) if p.endswith(".tmp")]
    loaded = SemanticMemory.load(str(path))
    assert loaded.to_dict() == mem.to_dict()
    assert json.loads(path.read_text())["schema_version"] == 1


def test_load_rejects_unknown_schema(tmp_path):
    p = tmp_path / "m.json"
    p.write_text(json.dumps({"schema_version": 99}))
    with pytest.raises(ValueError):
        SemanticMemory.load(str(p))


def test_visited_pose_spacing(mem):
    assert mem.record_visited_pose(Pose2D(0, 0), 0)
    assert not mem.record_visited_pose(Pose2D(0.1, 0), 1)
    assert mem.record_visited_pose(Pose2D(1, 0), 2)
    assert len(mem.visited_poses) == 2


def test_stale_survivor_seen_again_becomes_unverified(mem):
    mem.associate_survivor(person(1, 1, 0))
    mem.mark_stale(200.0)
    r = mem.associate_survivor(person(1.1, 1.0, 210.0))
    assert r.record.status == UNVERIFIED and r.record.observation_count == 2


def test_write_atomic_replaces_and_leaves_no_temp(tmp_path):
    target = tmp_path / "map.yaml"
    target.write_text("old")
    write_atomic(str(target), b"new")
    assert target.read_bytes() == b"new"
    assert sorted(p.name for p in tmp_path.iterdir()) == ["map.yaml"]
