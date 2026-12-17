import numpy as np

from sim.geometry import point_rect_distance
from sim.world import ROBOT_RADIUS_M, _cell, generate, make_spec, reachable_mask


def test_generation_is_deterministic():
    a, b = generate(1000, smoky=True), generate(1000, smoky=True)
    assert [(p.id, p.x, p.y) for p in a.people] == [(p.id, p.x, p.y) for p in b.people]
    assert [c.text for c in a.clues] == [c.text for c in b.clues]


def test_survivors_are_reachable_and_spaced():
    for seed in (1000, 1001, 1002):
        w = generate(seed, smoky=True)
        sp = w.spec
        reach = reachable_mask(w.rects, sp.half_x, sp.half_y)
        for s in w.survivors():
            assert reach[_cell(s.x, s.y, 0.5, sp.half_x, sp.half_y)], f"{s.id} unreachable in seed {seed}"
        surv = w.survivors()
        for a in range(len(surv)):
            for b in range(a + 1, len(surv)):
                assert np.hypot(surv[a].x - surv[b].x, surv[a].y - surv[b].y) >= 7.0


def test_people_stay_clear_of_solid_geometry():
    w = generate(1003, smoky=True)
    for p in w.people:
        assert min(point_rect_distance(p.x, p.y, r) for r in w.rects) > ROBOT_RADIUS_M
        assert abs(p.x) < w.spec.half_x and abs(p.y) < w.spec.half_y


def test_clue_targets_are_hidden_and_released_by_someone_else():
    w = generate(1000, smoky=True)
    sp = w.spec
    for c in w.clues:
        assert c.released_by != c.survivor_id
        t = next(p for p in w.people if p.id == c.survivor_id)
        off_x = all(abs(t.x - s) >= 4.5 for s in (-sp.sx, 0.0, sp.sx))
        off_y = all(abs(t.y - s) >= 4.5 for s in (-sp.sy, 0.0, sp.sy))
        assert off_x or off_y


def test_sizes_difficulty_and_lighting_follow_the_spec():
    small = make_spec("small", "normal", "day")
    assert (small.survivors, small.time_limit_s, small.heat_sources) == (5, 900.0, 0)
    hard_large = make_spec("large", "hard", "smoky")
    assert (hard_large.survivors, hard_large.time_limit_s, hard_large.heat_sources) == (10, 1800.0, 14)
    assert make_spec("medium", "easy", "day").survivors == 6


def test_aftershocks_wait_until_their_time_and_do_not_drop_on_the_rover():
    w = generate(1001, size="small", difficulty="hard", lighting="smoky")
    assert w.aftershocks, "hard worlds have aftershocks"
    t_due, rect = w.aftershocks[0]
    n_before = len(w.rects)
    assert w.tick(t_due - 1.0) == []
    assert len(w.rects) == n_before
    # rover standing on the rubble position: it is deferred, not applied
    cx, cy = (rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2
    assert w.tick(t_due, robot_xy=(cx, cy)) == []
    assert w.aftershocks[0][0] == t_due + 10.0
