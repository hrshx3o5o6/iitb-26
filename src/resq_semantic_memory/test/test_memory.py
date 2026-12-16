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


def test_first_observer_is_kept_and_later_observations_do_not_change_it(mem):
    mem.add_or_update_landmark(Observation("RED_TANK", 4, 2, 0.9, 0.0, 0.3, observer=(1.0, 0.5)))
    for i in range(1, 5):
        mem.add_or_update_landmark(Observation("RED_TANK", 4, 2, 0.9, float(i), 0.3, observer=(3.0, 1.0)))
    lm = mem.landmarks[0]
    assert (lm.observer_x, lm.observer_y) == (1.0, 0.5) and lm.observation_count == 5


def test_observer_roundtrips_and_old_records_load_without_it(mem, tmp_path):
    mem.add_or_update_landmark(Observation("RED_TANK", 4, 2, 0.9, 0.0, 0.3, observer=(1.0, 0.5)))
    mem.add_or_update_landmark(Observation("BLUE_CONTAINER", 8, 2, 0.9, 0.0, 0.3))
    path = tmp_path / "m.json"
    mem.save_atomic(str(path))
    loaded = SemanticMemory.load(str(path))
    assert (loaded.landmarks[0].observer_x, loaded.landmarks[0].observer_y) == (1.0, 0.5)
    assert loaded.landmarks[1].observer_x is None
    data = json.loads(path.read_text())
    for lm in data["landmarks"]:
        lm.pop("observer_x"), lm.pop("observer_y")
    path.write_text(json.dumps(data))
    old = SemanticMemory.load(str(path))
    assert all(lm.observer_x is None and lm.observer_y is None for lm in old.landmarks)


def test_blocked_regions_expire_and_clear_but_are_never_deleted(mem):
    mem.record_blocked_region(2.0, 2.0, 0.5, 10.0, "nav failure")
    mem.record_blocked_region(8.0, 8.0, 0.5, 10.0, "nav failure")
    assert len(mem.active_blocked_regions(50.0)) == 2
    assert mem.clear_blocked_regions(2.2, 2.0, 60.0) == 1  # a goal succeeded inside the first region
    active = mem.active_blocked_regions(60.0)
    assert [(b["x"], b["y"]) for b in active] == [(8.0, 8.0)]
    assert mem.active_blocked_regions(131.0) == []          # expired after 120 s
    assert len(mem.blocked_regions) == 2 and mem.blocked_regions[0]["status"] == "cleared"
    assert mem.blocked_regions[1]["status"] == "temporarily_blocked"


# ---------------- person evidence ----------------
def seen(x, y, t, obs_xy, conf=0.9, label="PERSON"):
    return Observation(label, x, y, conf, t, 0.4, obs_xy)


def test_s0005_sequence_gives_no_close_evidence_and_reaches_the_contrary_limit(mem):
    # a tank at (6.0, 0.0), falsely seen as a person from far away, then correctly as a tank from closer in
    for i in range(23):
        r = 5.0 - i * 0.05            # 5.0 m down to 3.9 m, always beyond the close range
        mem.associate_survivor(seen(6.0, 0.0, 100.0 + i, (6.0 - r, 0.0)))
    s = mem.survivors[0]
    assert s.last_close_seen == 0.0
    # tanks seen at 3.10, 2.64 and 1.99 m: only the 1.99 m frame lies within the contrary range
    assert mem.note_contrary(seen(6.0, 0.45, 130.0, (6.0 - 3.1, 0.0), 0.98, "YELLOW_TANK")) is None
    assert mem.note_contrary(seen(6.0, 0.45, 131.0, (6.0 - 2.64, 0.0), 0.98, "YELLOW_TANK")) is None
    assert mem.note_contrary(seen(6.0, 0.45, 132.0, (6.0 - 1.99, 0.0), 0.98, "YELLOW_TANK")) is s
    assert s.contrary_count == 1
    for i in range(10):   # 2 Hz below 2.5 m
        mem.note_contrary(seen(6.0, 0.45, 140.0 + i * 0.5, (4.5, 0.0), 0.98, "YELLOW_TANK"))
    assert s.last_close_seen == 0.0 and s.contrary_count == 6 > 3


def test_real_person_beside_a_tank_keeps_count_low(mem):
    for i in range(30):
        t = 200.0 + i * 0.5
        if i % 5 != 4:                                                        # person missed in one frame in five
            mem.associate_survivor(seen(6.0, 0.0, t, (4.2, 0.0)))             # 1.8 m
        mem.note_contrary(seen(6.0, 0.6, t, (4.2, 0.0), 0.98, "RED_TANK"))   # same frame stamp as the person
    s = mem.survivors[0]
    assert s.contrary_count < 3 and s.last_close_seen > 0


def test_person_seen_only_between_1_2_and_2_4_m_sets_close_evidence_and_keeps_it(mem):
    mem.associate_survivor(seen(5.0, 0.0, 10.0, (0.0, 0.0)))                  # 5 m, far
    assert mem.survivors[0].last_close_seen == 0.0
    mem.associate_survivor(seen(5.0, 0.0, 11.0, (3.8, 0.0)))                  # 1.2 m
    mem.associate_survivor(seen(5.0, 0.0, 12.0, (2.6, 0.0)))                  # 2.4 m
    mem.associate_survivor(seen(5.0, 0.0, 13.0, (0.0, 0.0)))                  # far again
    assert mem.survivors[0].last_close_seen == 12.0


def test_person_hidden_by_a_tank_then_visible_lowers_the_count(mem):
    mem.associate_survivor(seen(6.0, 0.0, 1.0, (0.0, 0.0)))
    for k in range(4):
        mem.note_contrary(seen(6.0, 0.3, 2.0 + k, (4.0, 0.0), 0.9, "RED_TANK"))
    s = mem.survivors[0]
    assert s.contrary_count == 4
    mem.associate_survivor(seen(6.0, 0.0, 10.0, (4.0, 0.0)))
    mem.associate_survivor(seen(6.0, 0.0, 10.5, (4.0, 0.0)))
    assert s.contrary_count == 2


def test_contrary_rules_range_confidence_radius_and_cap(mem):
    mem.associate_survivor(seen(6.0, 0.0, 1.0, (0.0, 0.0)))
    assert mem.note_contrary(seen(6.0, 0.3, 2.0, (5.3, 0.0), 0.9, "RED_TANK")) is None   # 0.7 m: too close
    assert mem.note_contrary(seen(6.0, 0.3, 2.0, (2.0, 0.0), 0.9, "RED_TANK")) is None   # 4 m: not close
    assert mem.note_contrary(seen(6.0, 0.3, 2.0, (4.5, 0.0), 0.7, "RED_TANK")) is None   # low confidence
    assert mem.note_contrary(seen(6.0, 0.9, 2.0, (4.5, 0.0), 0.9, "RED_TANK")) is None   # 0.9 m off the record
    for k in range(10):
        mem.note_contrary(seen(6.0, 0.3, 3.0 + k, (4.5, 0.0), 0.9, "RED_TANK"))
    assert mem.survivors[0].contrary_count == 6


def test_rescued_record_is_not_changed_by_contrary_evidence(mem):
    mem.associate_survivor(seen(6.0, 0.0, 1.0, (4.5, 0.0)))
    mem.update_survivor_status("S-0001", RESCUED, 2.0, "CONF-1")
    assert mem.note_contrary(seen(6.0, 0.3, 3.0, (4.5, 0.0), 0.9, "RED_TANK")) is None
    assert mem.survivors[0].contrary_count == 0


def test_guard_old_file_without_the_fields_loads(mem, tmp_path):
    mem.associate_survivor(seen(6.0, 0.0, 1.0, (4.5, 0.0)))
    path = str(tmp_path / "m.json")
    mem.save_atomic(path)
    data = json.load(open(path))
    for s in data["survivors"]:
        s.pop("last_close_seen"), s.pop("contrary_count")
    json.dump(data, open(path, "w"))
    loaded = SemanticMemory.load(path)
    assert loaded.survivors[0].last_close_seen == 0.0 and loaded.survivors[0].contrary_count == 0
