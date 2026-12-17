import numpy as np

from resq_mission_manager.fsm import Action, MissionConfig, MissionLogic, State
from resq_mission_manager.region import RegionMask

ROBOT = (0.0, 0.0)


def kinds(actions):
    return [a.kind for a in actions if a.kind != "EVENT"]


def find(actions, kind):
    return next(a for a in actions if a.kind == kind)


def events(actions, etype):
    return [a for a in actions if a.kind == "EVENT" and a.data["type"] == etype]


def survivor(sid="S-0001", x=3.0, y=0.0, status="LOCATED", last_seen=0.0, last_close_seen=None, contrary_count=0):
    """last_close_seen defaults to last_seen: the detection was made from close up (keeps older tests' meaning)."""
    return {"id": sid, "x": x, "y": y, "status": status, "last_seen": last_seen,
            "last_close_seen": last_seen if last_close_seen is None else last_close_seen,
            "contrary_count": contrary_count}


def clue(cid="C-0001"):
    return {"clue_id": cid, "source_survivor_id": "S-0001", "target_entity_type": "SURVIVOR",
            "landmark_type": "RED_TANK", "spatial_relation": "BESIDE", "search_radius_m": 2.0}


def disc(cx, cy, r, res=0.1, half=6.0):
    n = int(2 * half / res)
    ys, xs = np.mgrid[0:n, 0:n]
    x, y = cx - half + (xs + 0.5) * res, cy - half + (ys + 0.5) * res
    return RegionMask(res, cx - half, cy - half, (x - cx) ** 2 + (y - cy) ** 2 <= r * r)


def ready(first_seen=5.0, region=None, focus=(6.0, 4.0, 2.0), basis="within 2.0 m of L-0001"):
    return {"status": "REGION_READY", "candidate_ids": ["L-0001"], "target": (6.0, 4.0), "radius": 2.0,
            "search_goals": [(5.0, 4.0, 0.0), (7.0, 4.0, 3.14)], "reason": "ok",
            "memory_reference_revision": 12, "landmark_first_seen": first_seen,
            "region": region or disc(6.0, 4.0, 2.0), "basis": basis, "focus": focus}


def nav_ok(m, now, robot=ROBOT, ok=True):
    return m.on_nav_result(m.nav_token, ok, now, robot)


def rescue(m, sid, now):
    acts = m.on_survivor(survivor(sid), now, ROBOT)
    assert m.state == State.APPROACHING_SURVIVOR
    nav_ok(m, now + 1, robot=(2.3, 0.0))
    assert m.state == State.VERIFYING_SURVIVOR
    acts = m.on_survivor(survivor(sid, last_seen=now + 2), now + 2, (2.3, 0.0))
    assert m.state == State.REQUESTING_RESCUE_CONFIRMATION
    assert find(acts, "REQUEST_CONFIRMATION").data["id"] == sid
    return m.on_confirmation(sid, True, f"LOCAL-SIM-CONF-{sid}", "ok", now + 3, (2.3, 0.0))


def started(**kw):
    m = MissionLogic(MissionConfig(**kw))
    assert kinds(m.start(0.0)) == ["START_EXPLORATION"]
    return m


def test_survivor_interrupts_exploration_and_approaches_standoff_pose():
    m = started()
    acts = m.on_survivor(survivor(), 10.0, ROBOT)
    assert kinds(acts)[:2] == ["STOP_EXPLORATION", "SET_SURVIVOR_STATUS"]
    nav = find(acts, "NAVIGATE").data
    assert nav["purpose"] == "APPROACH"
    assert abs(nav["x"] - 2.3) < 1e-9 and abs(nav["y"]) < 1e-9


def test_single_sighting_candidate_is_investigated_not_rescued():
    m = started()
    acts = m.on_survivor(survivor(status="UNVERIFIED"), 1.0, ROBOT)
    assert m.state == State.APPROACHING_SURVIVOR
    assert "investigating survivor candidate" in events(acts, "STATE_TRANSITION")[0].data["detail"]
    assert "REQUEST_CONFIRMATION" not in kinds(acts)
    nav_ok(m, 5.0, robot=(2.3, 0.0))
    assert m.state == State.VERIFYING_SURVIVOR


def test_stale_update_drops_queued_survivor():
    m = started()
    m.on_survivor(survivor("S-0001"), 1.0, ROBOT)
    m.on_survivor(survivor("S-0002", x=8.0), 2.0, ROBOT)
    assert "S-0002" in m.pending
    m.on_survivor(survivor("S-0002", x=8.0, status="STALE"), 3.0, ROBOT)
    assert "S-0002" not in m.pending


def test_retry_budget_resets_for_each_viewpoint():
    m = started(max_nav_retries=1)
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    m.on_clue_resolution(ready(), 6.0, ROBOT)
    assert "CLEAR_COSTMAPS" in kinds(nav_ok(m, 10.0, ok=False))
    nav_ok(m, 12.0)
    acts = nav_ok(m, 14.0)
    assert find(acts, "NAVIGATE").data["x"] == 7.0
    acts = nav_ok(m, 16.0, ok=False)
    assert "CLEAR_COSTMAPS" in kinds(acts) and not events(acts, "ROUTE_BLOCKED")


def test_unresolved_reason_distinguishes_reached_viewpoints():
    m = started(max_nav_retries=0)
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    m.on_clue_resolution(ready(), 6.0, ROBOT)
    nav_ok(m, 10.0)
    nav_ok(m, 12.0)
    nav_ok(m, 14.0, ok=False)
    acts = m.on_focus_exhausted(20.0, ROBOT)
    status = find(acts, "SET_CLUE_STATUS").data
    assert status["status"] == "UNRESOLVED" and "viewpoints reached" in status["reason"]


def focused(m):
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    m.on_clue_resolution(ready(), 6.0, ROBOT)
    for t in (10.0, 12.0, 20.0, 22.0):
        nav_ok(m, t)
    assert m.state == State.SEARCHING_CLUE_REGION and m.clue_focus is not None


def test_clue_region_focus_times_out():
    m = started(clue_focus_timeout_sec=60.0)
    focused(m)
    assert m.tick(50.0, ROBOT) == []
    acts = m.tick(90.0, ROBOT)
    status = find(acts, "SET_CLUE_STATUS").data
    assert status["status"] == "UNRESOLVED" and status["reason"].startswith("clue region search timed out")


def test_survivor_found_in_clue_region_resolves_clue_and_clears_focus():
    m = started()
    focused(m)
    acts = m.on_survivor(survivor("S-0002", x=6.5, y=4.5), 30.0, ROBOT)
    assert "STOP_EXPLORATION" in kinds(acts) and m.state == State.APPROACHING_SURVIVOR
    nav_ok(m, 31.0, robot=(6.0, 4.0))
    m.on_survivor(survivor("S-0002", x=6.5, y=4.5, last_seen=32.0), 32.0, (6.0, 4.0))
    acts = m.on_confirmation("S-0002", True, "C2", "ok", 33.0, (6.0, 4.0))
    status = find(acts, "SET_CLUE_STATUS").data
    assert status["status"] == "RESOLVED"
    assert find(acts, "SET_EXPLORATION_FOCUS").data == {}
    assert m.clue_focus is None and m.state == State.RETURNING_TO_BASE


def test_unrelated_rescue_resumes_clue_region_focus():
    m = started(target_rescues=3)
    focused(m)
    m.on_survivor(survivor("S-0003", x=-5.0, y=0.0), 30.0, ROBOT)
    nav_ok(m, 31.0, robot=(-4.3, 0.0))
    m.on_survivor(survivor("S-0003", x=-5.0, y=0.0, last_seen=32.0), 32.0, (-4.3, 0.0))
    acts = m.on_confirmation("S-0003", True, "C3", "ok", 33.0, (-4.3, 0.0))
    assert m.state == State.SEARCHING_CLUE_REGION and "START_EXPLORATION" in kinds(acts)
    assert not any(a.kind == "SET_CLUE_STATUS" for a in acts)


def test_full_rescue_then_clue_led_revisit_and_second_rescue():
    m = started()
    acts = rescue(m, "S-0001", 10.0)
    assert m.rescued == ["S-0001"]
    assert m.state == State.EXPLORING and "START_EXPLORATION" in kinds(acts)

    acts = m.on_clue(clue(), 14.0)
    assert m.state == State.PROCESSING_CLUE
    assert "RESOLVE_CLUE" in kinds(acts)
    acts = m.on_clue_resolution(ready(first_seen=5.0), 15.0, ROBOT)
    assert m.state == State.REVISITING_LANDMARK
    assert find(acts, "NAVIGATE").data["purpose"] == "REVISIT"
    ev = m.revisit_evidence["C-0001"]
    assert ev["landmark_predates_clue"] and ev["memory_reference_revision"] == 12

    acts = nav_ok(m, 30.0)
    assert m.state == State.SEARCHING_CLUE_REGION and "SPIN" in kinds(acts)
    assert ev["revisit_reached"]

    acts = m.on_survivor(survivor("S-0002", x=6.5, y=4.5), 32.0, (5.0, 4.0))
    assert m.state == State.APPROACHING_SURVIVOR
    nav_ok(m, 40.0, (6.0, 4.0))
    m.on_survivor(survivor("S-0002", x=6.5, y=4.5, last_seen=41.0), 41.0, (6.0, 4.0))
    acts = m.on_confirmation("S-0002", True, "LOCAL-SIM-CONF-0002", "ok", 42.0, (6.0, 4.0))
    assert any(a.kind == "SET_CLUE_STATUS" and a.data["status"] == "RESOLVED" for a in acts)
    assert m.state == State.RETURNING_TO_BASE
    assert find(acts, "NAVIGATE").data["purpose"] == "RETURN"
    acts = nav_ok(m, 60.0)
    assert m.state == State.MISSION_COMPLETE
    assert {"SAVE", "SUMMARY"} <= set(kinds(acts))


def test_failed_confirmation_keeps_unrescued_and_bounded():
    m = started(max_confirmation_attempts=2)
    m.on_survivor(survivor(), 1.0, ROBOT)
    nav_ok(m, 2.0, (2.3, 0))
    m.on_survivor(survivor(last_seen=3.0), 3.0, (2.3, 0))
    acts = m.on_confirmation("S-0001", False, "", "too far", 4.0, (2.3, 0))
    assert m.state == State.APPROACHING_SURVIVOR
    assert find(acts, "NAVIGATE").data["purpose"] == "APPROACH"
    nav_ok(m, 5.0, (2.6, 0))
    m.on_survivor(survivor(last_seen=6.0), 6.0, (2.6, 0))
    acts = m.on_confirmation("S-0001", False, "", "too far", 7.0, (2.6, 0))
    assert m.rescued == []
    assert any(a.kind == "SET_SURVIVOR_STATUS" and a.data["status"] == "LOCATED" for a in acts)
    assert m.state == State.EXPLORING


def test_confirmation_for_wrong_survivor_ignored():
    m = started()
    acts = m.on_confirmation("S-0009", True, "X", "ok", 1.0, ROBOT)
    assert m.rescued == [] and events(acts, "CONFIRMATION_IGNORED")


def test_verify_timeout_does_local_search_then_stale():
    m = started(verify_timeout_sec=5.0, max_local_searches=1)
    m.on_survivor(survivor(), 1.0, ROBOT)
    nav_ok(m, 2.0, (2.3, 0))
    acts = m.tick(8.0, (2.3, 0))
    assert "SPIN" in kinds(acts) and m.state == State.VERIFYING_SURVIVOR
    m.on_nav_result(m.nav_token, True, 12.0, (2.3, 0))
    acts = m.tick(18.0, (2.3, 0))
    assert any(a.kind == "SET_SURVIVOR_STATUS" and a.data["status"] == "STALE" for a in acts)
    assert m.state == State.EXPLORING


def test_clue_pending_landmark_explores_then_retries_on_landmark_update():
    m = started()
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    acts = m.on_clue_resolution({"status": "PENDING_LANDMARK", "reason": "none yet"}, 6.0, ROBOT)
    assert m.state == State.WAITING_FOR_LANDMARK and "START_EXPLORATION" in kinds(acts)
    acts = m.on_landmark_update(20.0)
    assert m.state == State.PROCESSING_CLUE and "RESOLVE_CLUE" in kinds(acts)


def test_ambiguous_clue_is_not_silently_resolved():
    m = started()
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    acts = m.on_clue_resolution({"status": "AMBIGUOUS", "reason": "2 tanks"}, 6.0, ROBOT)
    assert m.state == State.CLUE_AMBIGUOUS
    assert "NAVIGATE" not in kinds(acts)
    assert find(acts, "SET_CLUE_STATUS").data["status"] == "AMBIGUOUS"


def test_blocked_revisit_retries_then_tries_alternate_viewpoint():
    m = started(max_nav_retries=1)
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    m.on_clue_resolution(ready(), 6.0, ROBOT)
    acts = nav_ok(m, 10.0, ok=False)
    assert "CLEAR_COSTMAPS" in kinds(acts)
    assert find(acts, "NAVIGATE").data["x"] == 5.0
    acts = nav_ok(m, 20.0, ok=False)
    assert events(acts, "ROUTE_BLOCKED")
    assert find(acts, "NAVIGATE").data["x"] == 7.0
    nav_ok(m, 30.0, ok=False)
    acts = nav_ok(m, 40.0, ok=False)
    assert m.state == State.SEARCHING_CLUE_REGION
    assert find(acts, "SET_EXPLORATION_FOCUS").data["radius"] == 3.5
    acts = m.on_focus_exhausted(50.0, ROBOT)
    status = find(acts, "SET_CLUE_STATUS").data
    assert status["status"] == "UNRESOLVED" and "viewpoints unreachable" in status["reason"]
    assert m.active_clue is None and m.clue_focus is None


def test_search_exhausted_marks_unresolved():
    m = started()
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    m.on_clue_resolution(ready(), 6.0, ROBOT)
    nav_ok(m, 10.0)
    nav_ok(m, 12.0)
    nav_ok(m, 20.0)
    acts = nav_ok(m, 22.0)
    assert not any(a.kind == "SET_CLUE_STATUS" for a in acts)
    assert kinds(acts)[-2:] == ["SET_EXPLORATION_FOCUS", "START_EXPLORATION"]
    focus = find(acts, "SET_EXPLORATION_FOCUS").data
    assert (focus["x"], focus["y"]) == (6.0, 4.0)
    acts = m.on_focus_exhausted(30.0, ROBOT)
    assert kinds(acts)[:3] == ["STOP_EXPLORATION", "SET_CLUE_STATUS", "SET_EXPLORATION_FOCUS"]
    assert find(acts, "SET_EXPLORATION_FOCUS").data == {}


def test_timeout_triggers_return_with_buffer():
    m = started(mission_timeout_sec=100, return_buffer_sec=30)
    assert m.tick(69.0, ROBOT) == []
    acts = m.tick(70.0, ROBOT)
    assert m.state == State.RETURNING_TO_BASE
    assert find(acts, "NAVIGATE").data["purpose"] == "RETURN"
    assert m.tick(80.0, ROBOT) == []


def test_return_failure_retries_then_safe_stop():
    m = started(mission_timeout_sec=10, return_buffer_sec=5, max_nav_retries=1)
    m.tick(6.0, ROBOT)
    nav_ok(m, 7.0, ok=False)
    acts = nav_ok(m, 8.0, ok=False)
    assert m.state == State.SAFE_STOP and "SAVE" in kinds(acts)


def test_stale_nav_results_ignored():
    m = started()
    m.on_survivor(survivor(), 1.0, ROBOT)
    old = m.nav_token
    m.on_survivor(survivor(x=5.0), 2.0, ROBOT)  # estimate moved -> replan, new token
    assert m.nav_token == old + 1
    assert m.on_nav_result(old, True, 3.0, ROBOT) == []
    assert m.state == State.APPROACHING_SURVIVOR


def test_exploration_complete_without_tasks_returns_home():
    m = started()
    m.on_exploration_complete(50.0, ROBOT)
    assert m.state == State.RETURNING_TO_BASE


def test_abort_saves():
    m = started()
    assert {"CANCEL_NAVIGATION", "SAVE", "SUMMARY"} <= set(kinds(m.abort("operator", 3.0)))
    assert m.state == State.MISSION_ABORTED
    assert m.abort("again", 4.0) == []


def test_action_is_plain_data():
    assert Action("X").data == {}


def test_detection_during_approach_counts_as_verification():
    m = started()
    m.on_survivor(survivor(last_seen=0.5), 1.0, ROBOT)
    m.on_survivor(survivor(last_seen=3.0), 3.0, (1.0, 0.0))  # re-detected while driving
    acts = nav_ok(m, 5.0, (2.3, 0.0))
    assert m.state == State.REQUESTING_RESCUE_CONFIRMATION
    assert find(acts, "REQUEST_CONFIRMATION").data["id"] == "S-0001"


def test_verify_failure_allows_bounded_requeue():
    m = started(verify_timeout_sec=1.0, max_local_searches=0, max_approach_cycles=2)
    m.on_survivor(survivor(), 1.0, ROBOT)
    nav_ok(m, 2.0, (2.3, 0))
    m.tick(4.0, (2.3, 0))
    assert m.state == State.EXPLORING
    m.on_survivor(survivor(last_seen=10.0, last_close_seen=0.0), 10.0, ROBOT)  # perception re-locates it from far away
    assert m.state == State.APPROACHING_SURVIVOR
    nav_ok(m, 11.0, (2.3, 0))
    m.tick(13.0, (2.3, 0))
    assert m.state == State.EXPLORING
    assert m.on_survivor(survivor(last_seen=20.0), 20.0, ROBOT) == []  # cycles exhausted


def test_confirmation_without_reply_counts_as_rejection_and_late_reply_is_ignored():
    m = started(service_reply_timeout_sec=15.0)
    m.on_survivor(survivor(), 1.0, ROBOT)
    nav_ok(m, 2.0, robot=(2.3, 0.0))
    m.on_survivor(survivor(last_seen=3.0), 3.0, (2.3, 0.0))
    assert m.state == State.REQUESTING_RESCUE_CONFIRMATION
    assert m.tick(10.0, (2.3, 0.0)) == []
    acts = m.tick(19.0, (2.3, 0.0))
    assert "no reply within 15s" in events(acts, "RESCUE_REJECTED")[0].data["detail"]
    assert m.state == State.APPROACHING_SURVIVOR and m.rescued == []
    assert events(m.on_confirmation("S-0001", True, "LOCAL-SIM-CONF-0001", "late", 20.0, ROBOT),
                  "CONFIRMATION_IGNORED")
    assert m.rescued == []


def test_clue_resolution_without_reply_defers_clue():
    m = started(service_reply_timeout_sec=15.0)
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    assert m.state == State.PROCESSING_CLUE
    acts = m.tick(21.0, ROBOT)
    assert m.state == State.WAITING_FOR_LANDMARK
    assert find(acts, "SET_CLUE_STATUS").data["status"] == "PENDING_LANDMARK"
    assert "START_EXPLORATION" in kinds(acts)
    assert m.on_clue_resolution(ready(), 22.0, ROBOT) == []


def test_survivor_seen_while_returning_with_no_tasks_is_approached():
    m = started()
    m.on_exploration_complete(10.0, ROBOT)
    assert m.state == State.RETURNING_TO_BASE
    acts = m.on_survivor(survivor("S-0002", status="LOCATED"), 12.0, ROBOT)
    assert m.state == State.APPROACHING_SURVIVOR
    assert find(acts, "NAVIGATE").data["purpose"] == "APPROACH"


def test_survivor_seen_while_returning_on_time_budget_is_ignored():
    m = started(mission_timeout_sec=100.0, return_buffer_sec=20.0)
    m.tick(81.0, ROBOT)
    assert m.state == State.RETURNING_TO_BASE
    assert m.on_survivor(survivor("S-0002"), 82.0, ROBOT) == []
    assert m.state == State.RETURNING_TO_BASE


def test_confirmation_arriving_after_time_budget_return_is_recorded():
    m = started(mission_timeout_sec=100.0, return_buffer_sec=20.0)
    m.on_survivor(survivor(), 70.0, ROBOT)
    nav_ok(m, 72.0, robot=(2.3, 0.0))
    m.on_survivor(survivor(last_seen=73.0), 73.0, (2.3, 0.0))
    assert m.state == State.REQUESTING_RESCUE_CONFIRMATION
    m.tick(81.0, (2.3, 0.0))
    assert m.state == State.RETURNING_TO_BASE
    acts = m.on_confirmation("S-0001", True, "LOCAL-SIM-CONF-0001", "ok", 82.0, (2.3, 0.0))
    assert events(acts, "RESCUE_CONFIRMED") and m.rescued == ["S-0001"]
    assert m.state == State.RETURNING_TO_BASE
    assert events(m.on_confirmation("S-0001", True, "LOCAL-SIM-CONF-0001", "dup", 83.0, ROBOT), "CONFIRMATION_IGNORED")
    assert m.rescued == ["S-0001"]


def test_unrequested_confirmation_while_returning_is_ignored():
    m = started(mission_timeout_sec=100.0, return_buffer_sec=20.0)
    m.tick(81.0, ROBOT)
    assert events(m.on_confirmation("S-0009", True, "X", "ok", 82.0, ROBOT), "CONFIRMATION_IGNORED")
    assert m.rescued == []


# ---------------- unknown survivor count and interruptible return ----------------
def test_unknown_target_keeps_exploring_after_rescues():
    m = started(target_rescues=0)
    rescue(m, "S-0001", 1.0)
    assert m.state == State.EXPLORING
    rescue(m, "S-0002", 10.0)
    assert m.state == State.EXPLORING
    rescue(m, "S-0003", 20.0)
    assert m.state == State.EXPLORING and len(m.rescued) == 3


def test_unknown_target_returns_when_exploration_complete_and_resumes_on_survivor():
    m = started(target_rescues=0)
    acts = m.on_exploration_complete(50.0, ROBOT)
    assert m.state == State.RETURNING_TO_BASE and m.return_interruptible
    assert "no reachable frontiers" in m.return_reason
    acts = m.on_survivor(survivor("S-0002"), 52.0, ROBOT)
    assert m.state == State.APPROACHING_SURVIVOR and find(acts, "NAVIGATE").data["purpose"] == "APPROACH"
    nav_ok(m, 53.0, robot=(2.3, 0.0))
    m.on_survivor(survivor("S-0002", last_seen=54.0), 54.0, (2.3, 0.0))
    acts = m.on_confirmation("S-0002", True, "C2", "ok", 55.0, (2.3, 0.0))
    assert m.state == State.EXPLORING and "START_EXPLORATION" in kinds(acts)
    assert not m.exploration_complete


def test_survivor_seen_on_way_home_after_target_met_is_approached_then_returns_again():
    m = started(target_rescues=2)
    rescue(m, "S-0001", 1.0)
    rescue(m, "S-0002", 10.0)
    assert m.state == State.RETURNING_TO_BASE and m.return_interruptible
    assert "all objectives complete" in m.return_reason
    m.on_survivor(survivor("S-0003", x=4.0), 20.0, ROBOT)
    assert m.state == State.APPROACHING_SURVIVOR
    nav_ok(m, 21.0, robot=(3.3, 0.0))
    m.on_survivor(survivor("S-0003", x=4.0, last_seen=22.0), 22.0, (3.3, 0.0))
    acts = m.on_confirmation("S-0003", True, "C3", "ok", 23.0, (3.3, 0.0))
    assert m.state == State.RETURNING_TO_BASE and find(acts, "NAVIGATE").data["purpose"] == "RETURN"
    assert len(m.rescued) == 3


def test_clue_arriving_after_target_met_is_closed_unresolved_while_returning():
    m = started(target_rescues=2)
    rescue(m, "S-0001", 1.0)
    rescue(m, "S-0002", 10.0)
    acts = m.on_clue(clue(), 20.0)
    status = find(acts, "SET_CLUE_STATUS").data
    assert status["status"] == "UNRESOLVED" and status["reason"].startswith("mission returning:")
    assert m.state == State.RETURNING_TO_BASE and "RESOLVE_CLUE" not in kinds(acts)


def test_clue_arriving_during_no_frontier_return_is_processed():
    m = started(target_rescues=0)
    m.on_exploration_complete(50.0, ROBOT)
    old = m.nav_token
    acts = m.on_clue(clue(), 55.0)
    assert m.state == State.PROCESSING_CLUE and "RESOLVE_CLUE" in kinds(acts)
    assert m.nav_token > old
    assert m.on_nav_result(old, False, 56.0, ROBOT) == []  # the cancelled return goal is stale
    assert m.state == State.PROCESSING_CLUE


def test_return_reserve_depends_on_distance_to_base():
    m = started(mission_timeout_sec=900.0, return_buffer_sec=120.0, return_speed_mps=0.14)
    assert m.tick(699.0, (28.0, 0.0)) == []
    acts = m.tick(700.0, (28.0, 0.0))
    assert m.state == State.RETURNING_TO_BASE and not m.return_interruptible
    assert "reserving 200s" in m.return_reason
    m2 = started(mission_timeout_sec=900.0, return_buffer_sec=120.0, return_speed_mps=0.14)
    assert m2.tick(779.0, ROBOT) == []
    m2.tick(780.0, ROBOT)
    assert m2.state == State.RETURNING_TO_BASE
    m3 = started(mission_timeout_sec=900.0, return_buffer_sec=120.0)
    assert m3.deadline((float("nan"), float("nan"))) == 780.0


# ---------------- camera coverage ----------------
def coverage_view(seen_cells, unseen_cells):
    import numpy as np
    from resq_mission_manager.region import CoverageView
    g = np.full((20, 20), -1, dtype=np.int8)
    g[8, 8:8 + seen_cells] = 100       # rows 8-9 are y = 4.0-5.0, inside the clue region
    g[9, 8:8 + unseen_cells] = 0
    return CoverageView(g, 0.5, 0.0, 0.0)


def test_unresolved_reason_states_camera_coverage():
    m = started()
    focused(m)
    m.coverage = coverage_view(8, 2)
    acts = m.on_focus_exhausted(30.0, ROBOT)
    reason = find(acts, "SET_CLUE_STATUS").data["reason"]
    assert "camera saw 80%" in reason and "0.5 m2 unseen" in reason

    m = started()
    focused(m)
    reason = find(m.on_focus_exhausted(30.0, ROBOT), "SET_CLUE_STATUS").data["reason"]
    assert "camera coverage unknown" in reason and "clue region search finished" in reason


def test_one_spin_viewpoint_leads_straight_to_focus():
    m = started(clue_spin_viewpoints=1)
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    m.on_clue_resolution(ready(), 6.0, ROBOT)
    nav_ok(m, 10.0)
    acts = nav_ok(m, 12.0)
    assert m.state == State.SEARCHING_CLUE_REGION and m.clue_focus is not None
    focus = find(acts, "SET_EXPLORATION_FOCUS").data
    assert focus["radius"] == 3.5 and focus["view_radius"] == 2.0


def test_deadline_returns_robot_while_focus_is_running():
    m = started(mission_timeout_sec=100.0, return_buffer_sec=20.0)
    focused(m)
    acts = m.tick(85.0, ROBOT)
    assert m.state == State.RETURNING_TO_BASE and m.clue_focus is None
    assert find(acts, "SET_CLUE_STATUS").data["status"] == "UNRESOLVED"
    assert find(acts, "SET_EXPLORATION_FOCUS").data == {}


# ---------------- satisfaction and clues about people already rescued ----------------
def clue_after_rescue(m, region=None, relation="BESIDE", coverage=None, **kw):
    """S-0001 (the clue's source) is rescued far away; the clue arrives and resolves."""
    rescue(m, "S-0001", 1.0)
    c = clue()
    c["spatial_relation"] = relation
    m.on_clue(c, 5.0)
    m.coverage = coverage
    return m.on_clue_resolution(ready(region=region, **kw), 6.0, ROBOT)


def rescue_at(m, sid, x, y, t, coverage_after=None):
    m.on_survivor(survivor(sid, x=x, y=y), t, ROBOT)
    nav_ok(m, t + 1, robot=(x - 0.7, y))
    m.on_survivor(survivor(sid, x=x, y=y, last_seen=t + 2), t + 2, (x - 0.7, y))
    return m.on_confirmation(sid, True, f"C-{sid}", "ok", t + 3, (x - 0.7, y))


def covered(open_cells):
    """Coverage over the clue region with `open_cells` 0.25 m2 cells open."""
    g = np.full((20, 20), -1, dtype=np.int8)
    g[8:10, 8:16] = 100
    g[9, 8:8 + open_cells] = 0
    from resq_mission_manager.region import CoverageView
    return CoverageView(g, 0.5, 0.0, 0.0)


def statuses(acts):
    return [a.data["status"] for a in acts if a.kind == "SET_CLUE_STATUS"]


def test_region_rejects_rescue_on_the_wrong_side_of_a_directional_clue():
    m = started(target_rescues=3)
    east = disc(6.0, 4.0, 2.0)
    east.cells[:, : east.cells.shape[1] // 2] = False  # only the east half of the disc holds
    clue_after_rescue(m, region=east, relation="EAST_OF")
    nav_ok(m, 10.0)
    acts = rescue_at(m, "S-0002", 5.0, 4.0, 20.0)  # inside the radius but west
    assert statuses(acts) == [] and m.active_clue is not None
    acts = rescue_at(m, "S-0003", 7.0, 4.0, 40.0)
    assert statuses(acts) == ["RESOLVED"]


def test_already_rescued_and_viewed_region_closes_without_viewpoint_navigation():
    m = started(target_rescues=3)
    rescue_at(m, "S-0002", 6.0, 4.0, 0.5)  # before the clue arrives
    rescue(m, "S-0001", 10.0)
    m.on_survivor({**survivor("S-0002", x=6.0, y=4.0), "status": "RESCUED"}, 11.0, ROBOT)
    m.on_clue(clue(), 20.0)
    m.coverage = covered(0)
    acts = m.on_clue_resolution(ready(), 21.0, ROBOT)
    resolved = [a for a in acts if a.kind == "SET_CLUE_STATUS" and a.data["status"] == "RESOLVED"]
    assert resolved and "S-0002 was already rescued" in resolved[0].data["reason"]
    assert "no other person seen" in resolved[0].data["reason"]
    assert not any(a.kind == "NAVIGATE" and a.data["purpose"] == "REVISIT" for a in acts)
    assert m.active_clue is None and m.credited["S-0002"] == "C-0001"


def prior_rescue_then_clue(m, coverage):
    rescue_at(m, "S-0002", 6.0, 4.0, 0.5)
    m.on_survivor({**survivor("S-0002", x=6.0, y=4.0), "status": "RESCUED"}, 4.0, ROBOT)
    m.on_clue(clue(), 20.0)
    m.coverage = coverage
    return m.on_clue_resolution(ready(), 21.0, ROBOT)


def test_already_rescued_but_region_not_viewed_searches_then_closes_when_coverage_improves():
    m = started(target_rescues=3)
    acts = prior_rescue_then_clue(m, covered(8))  # 2 m2 open
    assert m.active_clue is not None and find(acts, "NAVIGATE").data["purpose"] == "REVISIT"
    m.coverage = covered(0)
    nav_ok(m, 30.0)
    acts = nav_ok(m, 40.0)  # the spin ends
    assert "RESOLVED" in statuses(acts) and m.active_clue is None


def test_already_rescued_region_never_viewed_is_unresolved_and_says_so():
    m = started(target_rescues=3, clue_spin_viewpoints=1)
    prior_rescue_then_clue(m, covered(8))
    nav_ok(m, 30.0)
    nav_ok(m, 40.0)
    assert m.state == State.SEARCHING_CLUE_REGION
    acts = m.on_focus_exhausted(50.0, ROBOT)
    reason = find(acts, "SET_CLUE_STATUS").data["reason"]
    assert find(acts, "SET_CLUE_STATUS").data["status"] == "UNRESOLVED"
    assert "S-0002, rescued before this clue" in reason and "another person cannot be ruled out" in reason


def test_unknown_coverage_never_closes_early():
    m = started(target_rescues=3)
    acts = prior_rescue_then_clue(m, None)
    assert "RESOLVED" not in statuses(acts) and m.active_clue is not None


def test_source_survivor_and_credited_survivor_do_not_satisfy_a_clue():
    m = started(target_rescues=3)
    rescue_at(m, "S-0001", 6.0, 4.0, 0.5)  # the clue's own source, inside the region
    m.on_clue(clue(), 20.0)
    m.coverage = covered(0)
    acts = m.on_clue_resolution(ready(), 21.0, ROBOT)
    assert "RESOLVED" not in statuses(acts) and find(acts, "NAVIGATE").data["purpose"] == "REVISIT"

    m = started(target_rescues=3)
    rescue_at(m, "S-0002", 6.0, 4.0, 0.5)
    m.credited["S-0002"] = "C-0000"
    m.on_clue(clue(), 20.0)
    m.coverage = covered(0)
    acts = m.on_clue_resolution(ready(), 21.0, ROBOT)
    assert "RESOLVED" not in statuses(acts) and find(acts, "NAVIGATE").data["purpose"] == "REVISIT"


def test_unreachable_survivor_in_region_prevents_early_closing():
    m = started(target_rescues=3)
    rescue_at(m, "S-0002", 6.0, 4.0, 0.5)
    m.on_survivor({**survivor("S-0002", x=6.0, y=4.0), "status": "RESCUED"}, 4.0, ROBOT)
    m.on_survivor(survivor("S-0009", x=6.5, y=4.5, status="UNREACHABLE"), 5.0, ROBOT)
    m.on_clue(clue(), 20.0)
    m.coverage = covered(0)
    acts = m.on_clue_resolution(ready(), 21.0, ROBOT)
    assert "RESOLVED" not in statuses(acts) and m.active_clue is not None


def test_inside_clue_refreshes_region_after_rescue_and_keeps_old_one_on_timeout():
    m = started(target_rescues=4, service_reply_timeout_sec=15.0)
    clue_after_rescue(m, relation="INSIDE")
    nav_ok(m, 10.0)
    acts = rescue_at(m, "S-0002", 6.0, 8.5, 20.0)  # outside the old disc (6, 4, r=2)
    assert "RESOLVE_CLUE" in kinds(acts) and m.refreshing and m.state == State.PROCESSING_CLUE
    new = {**ready(region=disc(6.0, 7.0, 3.0), focus=(6.0, 7.0, 3.0), basis="inside the room around L-0001")}
    acts = m.on_clue_resolution(new, 24.0, ROBOT)
    assert "RESOLVED" in statuses(acts) and not m.refreshing

    m = started(target_rescues=4, service_reply_timeout_sec=15.0)
    clue_after_rescue(m, relation="INSIDE")
    nav_ok(m, 10.0)
    old_region = m.resolution["region"]
    rescue_at(m, "S-0002", 6.0, 8.5, 20.0)
    m.tick(40.0, ROBOT)
    assert not m.refreshing and m.resolution["region"] is old_region and m.active_clue is not None
    assert m.state in (State.REVISITING_LANDMARK, State.SEARCHING_CLUE_REGION)


def test_landmark_of_another_type_does_not_trigger_re_resolution():
    m = started()
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    m.on_clue_resolution({"status": "AMBIGUOUS", "reason": "2 tanks", "candidate_ids": ["L-0001", "L-0002"]}, 6.0, ROBOT)
    assert m.on_landmark_update(10.0, "BLUE_CONTAINER", "L-0003") == []
    assert m.on_landmark_update(11.0, "RED_TANK", "L-0002") == []  # already a known candidate
    assert "RESOLVE_CLUE" in kinds(m.on_landmark_update(12.0, "RED_TANK", "L-0003"))


def test_giving_up_on_a_survivor_approach_raises_route_blocked():
    m = started(max_nav_retries=0)
    m.on_survivor(survivor(), 1.0, ROBOT)
    acts = nav_ok(m, 5.0, ok=False)
    blocked = events(acts, "ROUTE_BLOCKED")
    assert blocked and '"radius_m": 0.5' in blocked[0].data["detail"]
    assert any(a.kind == "SET_SURVIVOR_STATUS" and a.data["status"] == "UNREACHABLE" for a in acts)


# ---------------- review round 1 ----------------
def fine_view(build):
    """A 0.05 m coverage grid over x, y in [0, 12): build(g) fills it. The clue region is the disc (6, 4, r=2)."""
    from resq_mission_manager.region import CoverageView
    g = np.full((240, 240), -1, dtype=np.int8)
    build(g)
    return CoverageView(g, 0.05, 0.0, 0.0)


def resolve_with(coverage, target=3):
    m = started(target_rescues=target)
    rescue_at(m, "S-0002", 6.0, 4.0, 0.5)
    m.on_survivor({**survivor("S-0002", x=6.0, y=4.0), "status": "RESCUED"}, 4.0, ROBOT)
    m.on_clue(clue(), 20.0)
    m.coverage = coverage
    return m, m.on_clue_resolution(ready(), 21.0, ROBOT)


def test_half_unmapped_region_with_a_thin_frontier_is_not_viewed():
    def build(g):
        g[40:160, 40:120] = 100   # x 2-6 seen
        g[40:160, 120:200] = 3    # x 6-10 unmapped
        g[40:160, 119] = 50       # one-cell-wide frontier line
    m, acts = resolve_with(fine_view(build))
    assert "RESOLVED" not in statuses(acts) and m.active_clue is not None
    assert "100%" not in m._coverage_text(m.resolution["region"])


def test_entirely_unmapped_or_unreachable_region_is_not_viewed():
    for fill in (3, -1):
        m, acts = resolve_with(fine_view(lambda g: g.__setitem__((slice(40, 160), slice(40, 200)), fill)))
        assert "RESOLVED" not in statuses(acts), fill


def test_region_beside_walls_and_partly_unmapped_still_closes_when_mostly_seen():
    def build(g):
        g[40:160, 40:200] = 100
        g[40:160, 110:114] = -1    # a wall strip inside the region
        g[40:160, 150:160] = 3     # a thin unmapped edge of the region
    m, acts = resolve_with(fine_view(build))
    assert "RESOLVED" in statuses(acts)


def test_mostly_unmapped_region_without_frontier_is_not_viewed():
    def build(g):
        g[40:160, 40:90] = 100
        g[40:160, 90:200] = 3
    m, acts = resolve_with(fine_view(build))
    assert "RESOLVED" not in statuses(acts)


def test_deferred_clue_is_re_resolved_after_landmark_seen_in_another_state():
    m = started(target_rescues=3)
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    m.on_clue_resolution({"status": "PENDING_LANDMARK", "reason": "none yet", "candidate_ids": []}, 6.0, ROBOT)
    m.on_survivor(survivor("S-0002", x=3.0, y=3.0), 10.0, ROBOT)
    assert m.state == State.APPROACHING_SURVIVOR
    assert m.on_landmark_update(11.0, "RED_TANK", "L-0005") == []  # cannot act now
    nav_ok(m, 12.0, robot=(2.5, 3.0))
    m.on_survivor(survivor("S-0002", x=3.0, y=3.0, last_seen=13.0), 13.0, (2.5, 3.0))
    acts = m.on_confirmation("S-0002", True, "X", "ok", 14.0, (2.5, 3.0))
    assert m.state == State.PROCESSING_CLUE and "RESOLVE_CLUE" in kinds(acts)


def test_flagged_deferred_clue_is_re_resolved_before_exploration_complete_closes_it():
    m = started(target_rescues=3)
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    m.on_clue_resolution({"status": "PENDING_LANDMARK", "reason": "none yet", "candidate_ids": []}, 6.0, ROBOT)
    m.on_survivor(survivor("S-0002", x=3.0, y=3.0), 10.0, ROBOT)
    m.on_landmark_update(11.0, "RED_TANK", "L-0005")
    m.state = State.EXPLORING
    m.pending.clear()
    m.current = None
    acts = m.on_exploration_complete(100.0, ROBOT)
    assert "RESOLVE_CLUE" in kinds(acts) and not statuses(acts)


def test_pending_clue_is_not_re_resolved_in_a_loop_by_the_same_landmark():
    m = started(target_rescues=3)
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    pend = {"status": "PENDING_LANDMARK", "reason": "low confidence", "candidate_ids": ["L-0005"]}
    m.on_clue_resolution(pend, 6.0, ROBOT)
    n = 0
    for t in range(10, 40, 1):
        acts = m.on_landmark_update(float(t), "RED_TANK", "L-0005")
        if "RESOLVE_CLUE" in kinds(acts):
            n += 1
            m.on_clue_resolution(pend, t + 0.5, ROBOT)
    assert 1 <= n <= 4


def test_inside_clue_satisfied_after_refresh_is_resolved_even_if_target_is_met():
    m = started(target_rescues=2)
    clue_after_rescue(m, relation="INSIDE")
    nav_ok(m, 10.0)
    rescue_at(m, "S-0002", 6.0, 8.5, 20.0)
    assert m.refreshing
    new = ready(region=disc(6.0, 7.0, 3.0), focus=(6.0, 7.0, 3.0), basis="inside the room around L-0001")
    acts = m.on_clue_resolution(new, 24.0, ROBOT)
    assert statuses(acts) == ["RESOLVED"] and m.state == State.RETURNING_TO_BASE


def test_late_resolver_reply_for_an_earlier_clue_is_ignored():
    m = started(target_rescues=0)
    rescue(m, "S-0001", 1.0)
    rescue(m, "S-0002", 10.0)
    first = find(m.on_clue(clue("C-A"), 20.0), "RESOLVE_CLUE").data
    m.tick(36.0, ROBOT)  # no reply: deferred
    second = find(m.on_clue(clue("C-B"), 36.5), "RESOLVE_CLUE").data
    assert second["token"] != first["token"]
    assert m.on_clue_resolution({**ready(), "token": first["token"]}, 37.0, ROBOT) == []
    assert m.active_clue["clue_id"] == "C-B" and m.state == State.PROCESSING_CLUE
    assert m.on_clue_resolution({**ready(), "token": second["token"]}, 38.0, ROBOT)


def test_stale_confirmation_token_is_ignored():
    m = started(service_reply_timeout_sec=15.0)
    m.on_survivor(survivor(), 1.0, ROBOT)
    nav_ok(m, 2.0, robot=(2.3, 0.0))
    first = find(m.on_survivor(survivor(last_seen=3.0), 3.0, (2.3, 0.0)), "REQUEST_CONFIRMATION").data["token"]
    m.tick(19.0, (2.3, 0.0))
    second = find(nav_ok(m, 20.0, robot=(2.3, 0.0)), "REQUEST_CONFIRMATION").data["token"]
    assert first != second
    acts = m.on_confirmation("S-0001", True, "OLD", "late", 22.0, (2.3, 0.0), token=first)
    assert events(acts, "CONFIRMATION_IGNORED") and m.rescued == []


def test_clue_without_received_stamp_gets_one():
    m = started()
    c = clue()
    c["received_at"] = 0.0
    m.on_clue(c, 20.0)
    assert m.active_clue["received_at"] == 20.0


def test_focus_reason_does_not_claim_no_survivor_when_a_person_is_recorded():
    m = started(target_rescues=3)
    focused(m)
    m.on_survivor(survivor("S-0009", x=6.5, y=4.5, status="UNREACHABLE"), 25.0, ROBOT)
    reason = find(m.on_focus_exhausted(30.0, ROBOT), "SET_CLUE_STATUS").data["reason"]
    assert "no survivor detected" not in reason and "recorded" in reason


def test_revisit_goal_sent_flag_is_true_in_the_resolution_event():
    m = started()
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    acts = m.on_clue_resolution(ready(), 6.0, ROBOT)
    assert '"revisit_goal_sent": true' in events(acts, "CLUE_RESOLVED_TO_LANDMARK")[0].data["detail"]


def test_overall_coverage_text_ignores_the_unmapped_outside():
    import numpy as np
    from resq_mission_manager.region import CoverageView
    g = np.full((20, 20), 3, dtype=np.int8)
    g[0, :10] = 100
    g[1, :1] = 0
    m = started()
    m.coverage = CoverageView(g, 0.5, 0.0, 0.0)
    text = m._coverage_text(None)
    assert "unmapped" not in text and "91%" in text


def test_summary_coverage_uses_the_same_definition_as_the_log_text():
    import numpy as np
    from resq_mission_manager.region import CoverageView
    g = np.full((20, 20), 3, dtype=np.int8)     # mostly unmapped outside of the building
    g[0, :10] = 100
    g[1, :1] = 0
    m = started()
    m.coverage = CoverageView(g, 0.5, 0.0, 0.0)
    s = m.coverage_summary()
    assert "91%" in m._coverage_text(None)
    assert s["seen_fraction"] == 0.909 and s["unseen_m2"] == 0.2
    assert s["unmapped_m2"] == 97.2 and "outside" in s["unmapped_note"]
    m.coverage = None
    assert m.coverage_summary() is None


def test_every_deferred_clue_is_re_resolved_once_before_exploration_closes_it():
    # Memory confirmed the landmark at a lower threshold than the resolver needs, so no update ever flagged the clue.
    m = started(target_rescues=3)
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    pend = {"status": "PENDING_LANDMARK", "reason": "low confidence", "candidate_ids": ["L-0005"]}
    m.on_clue_resolution(pend, 6.0, ROBOT)
    acts = m.on_exploration_complete(100.0, ROBOT)
    assert "RESOLVE_CLUE" in kinds(acts) and not statuses(acts)
    acts = m.on_clue_resolution(pend, 101.0, ROBOT)          # still unresolved
    assert "START_EXPLORATION" in kinds(acts) and "UNRESOLVED" not in statuses(acts)
    acts = m.on_exploration_complete(110.0, ROBOT)           # the explorer reports completion again
    assert "RESOLVE_CLUE" not in kinds(acts)
    assert statuses(acts) == ["UNRESOLVED"]


def test_final_re_resolve_can_still_resolve_the_clue():
    m = started(target_rescues=3)
    rescue(m, "S-0001", 1.0)
    m.on_clue(clue(), 5.0)
    m.on_clue_resolution({"status": "PENDING_LANDMARK", "reason": "x", "candidate_ids": []}, 6.0, ROBOT)
    m.on_exploration_complete(100.0, ROBOT)
    acts = m.on_clue_resolution(ready(first_seen=1.0), 101.0, ROBOT)
    assert "NAVIGATE" in kinds(acts) and m.active_clue is not None


def test_focus_reason_names_the_clues_own_source_when_it_was_rescued_in_the_region():
    m = started(target_rescues=3)
    focused(m)
    m.rescued_at["S-0001"] = {"xy": (6.0, 4.2), "t": 1.0}   # the clue's own source, rescued beside the landmark
    reason = find(m.on_focus_exhausted(30.0, ROBOT), "SET_CLUE_STATUS").data["reason"]
    assert "no survivor detected" not in reason and "S-0001" in reason and "own source" in reason


# ---------------- person evidence (false rescue of a tank) ----------------
def approach_with(m, rec_first, rec_later=None, t0=600.0, arrive=617.0):
    m.on_survivor(rec_first, t0, ROBOT)
    assert m.state == State.APPROACHING_SURVIVOR
    if rec_later is not None:
        m.on_survivor(rec_later, rec_later["last_seen"], ROBOT)
    return nav_ok(m, arrive, robot=(2.3, 0.0))


def run_verify_out(m, t):
    """Let VERIFYING time out, run the local search, time out again."""
    m.tick(t + 7.0, (2.3, 0.0))
    nav_ok(m, t + 8.0, robot=(2.3, 0.0))
    return m.tick(t + 15.0, (2.3, 0.0))


def test_far_only_sighting_15s_before_arrival_is_not_confirmed_and_ends_stale():
    # S-0005: last seen as a person 15 s before arrival from 3.84 m, never from close up.
    m = started(mission_timeout_sec=5000.0)
    acts = approach_with(m, survivor(last_seen=600.0, last_close_seen=0.0),
                         survivor(last_seen=602.0, last_close_seen=0.0))
    assert "REQUEST_CONFIRMATION" not in kinds(acts)
    assert m.state == State.VERIFYING_SURVIVOR
    acts = run_verify_out(m, 617.0)
    assert any(a.kind == "SET_SURVIVOR_STATUS" and a.data["status"] == "STALE" for a in acts)
    assert "never" in events(acts, "VERIFY_FAILED")[0].data["detail"]
    assert m.rescued == []


def test_close_evidence_is_measured_from_approach_start_not_from_arrival():
    # Changed meaning (was: at most 10 s old at arrival). Evidence from before the approach began must be within
    # 10 s of the start; evidence made during the approach is accepted however long the drive took.
    m = started(mission_timeout_sec=5000.0)
    acts = approach_with(m, survivor(last_seen=589.0), arrive=620.0)    # 11 s before approach start (600)
    assert "REQUEST_CONFIRMATION" not in kinds(acts)
    m = started(mission_timeout_sec=5000.0)
    acts = approach_with(m, survivor(last_seen=591.0), arrive=620.0)    # 9 s before approach start
    assert "REQUEST_CONFIRMATION" in kinds(acts)


def test_close_sighting_during_approach_is_accepted_late_and_very_late():
    for arrive in (610.1, 640.0):   # seen once at 600.5; arrival 10.1 s and 40 s after the approach start
        m = started(mission_timeout_sec=5000.0)
        acts = approach_with(m, survivor(last_seen=599.0), survivor(last_seen=600.5), arrive=arrive)
        assert "REQUEST_CONFIRMATION" in kinds(acts), arrive


def test_s0005_tank_sequence_never_closer_than_3_84_m_is_still_refused_late():
    m = started(mission_timeout_sec=5000.0)
    acts = approach_with(m, survivor(last_seen=600.0, last_close_seen=0.0),
                         survivor(last_seen=602.0, last_close_seen=0.0), arrive=605.0)
    assert "REQUEST_CONFIRMATION" not in kinds(acts)


def test_contrary_three_refuses_even_with_close_evidence_during_approach():
    m = started(mission_timeout_sec=5000.0)
    acts = approach_with(m, survivor(last_seen=599.0), survivor(last_seen=600.5, contrary_count=3), arrive=603.0)
    assert "REQUEST_CONFIRMATION" not in kinds(acts)


def test_reopened_stale_record_measures_from_the_new_approach_start():
    m = started(mission_timeout_sec=5000.0, max_approach_cycles=3)
    approach_with(m, survivor(last_seen=600.0, last_close_seen=0.0), arrive=603.0)
    run_verify_out(m, 603.0)          # ends STALE
    assert m.state == State.EXPLORING
    m.on_survivor(survivor(last_seen=699.0), 700.0, ROBOT)   # re-seen from close up; new approach starts at 700
    assert m.state == State.APPROACHING_SURVIVOR and m.approach_started == 700.0
    acts = nav_ok(m, 730.0, robot=(2.3, 0.0))
    assert "REQUEST_CONFIRMATION" in kinds(acts)


def test_contrary_count_three_refuses_two_accepts():
    m = started(mission_timeout_sec=5000.0)
    acts = approach_with(m, survivor(last_seen=600.0), survivor(last_seen=612.0, contrary_count=3), arrive=614.0)
    assert "REQUEST_CONFIRMATION" not in kinds(acts)
    assert m.state == State.VERIFYING_SURVIVOR
    m = started(mission_timeout_sec=5000.0)
    acts = approach_with(m, survivor(last_seen=600.0), survivor(last_seen=612.0, contrary_count=2), arrive=614.0)
    assert "REQUEST_CONFIRMATION" in kinds(acts)


def test_contrary_count_refuses_a_fresh_close_detection_while_verifying():
    m = started(mission_timeout_sec=5000.0)
    approach_with(m, survivor(last_seen=600.0, last_close_seen=0.0))
    acts = m.on_survivor(survivor(last_seen=618.0, contrary_count=3), 618.0, (2.3, 0.0))
    assert "REQUEST_CONFIRMATION" not in kinds(acts) and m.state == State.VERIFYING_SURVIVOR


def test_far_detection_while_verifying_does_not_confirm_close_one_does():
    m = started(mission_timeout_sec=5000.0)
    approach_with(m, survivor(last_seen=600.0, last_close_seen=0.0))
    acts = m.on_survivor(survivor(last_seen=619.0, last_close_seen=0.0), 619.0, (2.3, 0.0))
    assert "REQUEST_CONFIRMATION" not in kinds(acts) and m.state == State.VERIFYING_SURVIVOR
    acts = m.on_survivor(survivor(last_seen=620.0, last_close_seen=620.0), 620.0, (2.3, 0.0))
    assert "REQUEST_CONFIRMATION" in kinds(acts)
    reason = events(acts, "STATE_TRANSITION")[0].data["detail"]
    assert "last close person detection" in reason


def test_guard_person_first_seen_at_061m_07s_before_arrival_is_accepted():
    m = started(mission_timeout_sec=5000.0)
    acts = approach_with(m, survivor(last_seen=600.0, last_close_seen=600.0),
                         survivor(last_seen=616.3, last_close_seen=616.3), arrive=617.0)
    assert "REQUEST_CONFIRMATION" in kinds(acts)


def test_guard_second_try_after_distance_refusal_needs_no_new_close_evidence():
    m = started(max_confirmation_attempts=2, mission_timeout_sec=5000.0)
    approach_with(m, survivor(last_seen=600.0), survivor(last_seen=605.0), arrive=606.0)
    m.on_confirmation("S-0001", False, "", "too far", 607.0, (2.3, 0.0))
    assert m.state == State.APPROACHING_SURVIVOR
    acts = nav_ok(m, 640.0, robot=(2.6, 0.0))   # the last close detection is now 35 s old
    assert "REQUEST_CONFIRMATION" in kinds(acts)


def test_second_try_is_still_refused_when_contrary_evidence_built_up():
    m = started(max_confirmation_attempts=2, mission_timeout_sec=5000.0)
    approach_with(m, survivor(last_seen=600.0), survivor(last_seen=605.0), arrive=606.0)
    m.on_confirmation("S-0001", False, "", "too far", 607.0, (2.3, 0.0))
    m.on_survivor(survivor(last_seen=605.0, contrary_count=3), 620.0, (2.4, 0.0))
    acts = nav_ok(m, 640.0, robot=(2.6, 0.0))
    assert "REQUEST_CONFIRMATION" not in kinds(acts)


def test_record_without_the_new_fields_is_not_accepted():
    m = started(mission_timeout_sec=5000.0)
    old = {"id": "S-0001", "x": 3.0, "y": 0.0, "status": "LOCATED", "last_seen": 602.0}
    m.on_survivor(old, 600.0, ROBOT)
    acts = nav_ok(m, 603.0, robot=(2.3, 0.0))
    assert "REQUEST_CONFIRMATION" not in kinds(acts) and m.state == State.VERIFYING_SURVIVOR
    acts = m.on_survivor({**old, "last_seen": 604.0}, 604.0, (2.3, 0.0))
    assert "REQUEST_CONFIRMATION" not in kinds(acts)
