from resq_mission_manager.fsm import Action, MissionConfig, MissionLogic, State

ROBOT = (0.0, 0.0)


def kinds(actions):
    return [a.kind for a in actions if a.kind != "EVENT"]


def find(actions, kind):
    return next(a for a in actions if a.kind == kind)


def events(actions, etype):
    return [a for a in actions if a.kind == "EVENT" and a.data["type"] == etype]


def survivor(sid="S-0001", x=3.0, y=0.0, status="LOCATED", last_seen=0.0):
    return {"id": sid, "x": x, "y": y, "status": status, "last_seen": last_seen}


def clue(cid="C-0001"):
    return {"clue_id": cid, "source_survivor_id": "S-0001", "target_entity_type": "SURVIVOR",
            "landmark_type": "RED_TANK", "spatial_relation": "BESIDE", "search_radius_m": 2.0}


def ready(first_seen=5.0):
    return {"status": "REGION_READY", "candidate_ids": ["L-0001"], "target": (6.0, 4.0), "radius": 2.0,
            "search_goals": [(5.0, 4.0, 0.0), (7.0, 4.0, 3.14)], "reason": "ok",
            "memory_reference_revision": 12, "landmark_first_seen": first_seen}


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
    m.on_survivor(survivor(last_seen=10.0), 10.0, ROBOT)  # perception re-locates it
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
