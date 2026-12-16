import numpy as np

from resq_exploration.frontier import (Blacklist, FrontierConfig, GridInfo, cell_to_world, cluster_cells,
                                       find_frontiers, frontier_mask, has_clearance, world_to_cell)

INFO = GridInfo(resolution=0.1, origin_x=-2.0, origin_y=-1.0, width=40, height=30)
CFG = FrontierConfig(min_frontier_size=3, clearance_m=0.2, min_goal_distance_m=0.2)


def known_left_half():
    g = np.full((30, 40), -1, dtype=np.int16)
    g[:, :20] = 0
    return g


def test_cell_world_roundtrip_respects_origin_and_resolution():
    x, y = cell_to_world(INFO, row=3, col=5)
    assert (round(x, 6), round(y, 6)) == (-1.45, -0.65)
    assert world_to_cell(INFO, x, y) == (3, 5)
    assert world_to_cell(INFO, -2.05, 0.0) is None
    assert world_to_cell(INFO, 0.0, 2.0) is None


def test_frontier_mask_is_free_cells_next_to_unknown():
    m = frontier_mask(known_left_half(), CFG)
    assert m[:, 19].all()
    assert not m[:, :19].any() and not m[:, 20:].any()


def test_occupied_cells_are_not_frontiers():
    g = known_left_half()
    g[:, 19] = 100
    assert not frontier_mask(g, CFG)[:, 19].any()


def test_clusters_are_8_connected():
    m = np.zeros((5, 5), dtype=bool)
    m[0, 0] = m[1, 1] = True
    m[4, 4] = True
    assert sorted(len(c) for c in cluster_cells(m)) == [1, 2]


def test_find_frontiers_picks_goal_in_map_frame():
    fs = find_frontiers(known_left_half(), INFO, robot_xy=(-1.5, 0.5), cfg=CFG)
    assert len(fs) == 1
    gx, gy = fs[0].goal_xy
    assert abs(gx - (-0.05)) < 1e-6
    assert -1.0 < gy < 2.0


def test_goal_rejected_when_no_clearance():
    g = known_left_half()
    g[:, 18] = 100
    assert find_frontiers(g, INFO, (-1.5, 0.5), CFG) == []
    assert not has_clearance(g, 10, 19, 2, 65)


def test_small_frontiers_ignored():
    g = np.zeros((30, 40), dtype=np.int16)
    g[10, 10] = -1
    assert find_frontiers(g, INFO, (0, 0), FrontierConfig(min_frontier_size=5)) == []


def test_blacklist_suppresses_then_expires():
    bl = Blacklist(separation_m=0.8, duration_sec=30)
    fs = find_frontiers(known_left_half(), INFO, (-1.5, 0.5), CFG)
    bl.add(*fs[0].goal_xy, now=0.0)
    assert find_frontiers(known_left_half(), INFO, (-1.5, 0.5), CFG, bl, now=10.0) == []
    assert len(find_frontiers(known_left_half(), INFO, (-1.5, 0.5), CFG, bl, now=31.0)) == 1


def test_utility_prefers_larger_and_closer_and_applies_penalty():
    g = np.full((30, 40), -1, dtype=np.int16)
    g[0:15, 0:10] = 0    # small known patch, bottom-left
    g[0:30, 25:40] = 0   # large known patch, right side
    fs = find_frontiers(g, INFO, (1.0, 0.5), CFG)
    assert len(fs) == 2
    assert fs[0].goal_xy[0] > 0
    penalised = find_frontiers(g, INFO, (1.0, 0.5), CFG,
                               direction_penalty=lambda x, y: (100.0, "ML veto") if x > 0 else (0.0, ""))
    assert penalised[0].goal_xy[0] < 0
    assert "ML veto" in penalised[1].notes


def test_focus_keeps_only_frontiers_inside_circle():
    g = known_left_half()
    goal = find_frontiers(g, INFO, robot_xy=(-1.5, 0.5), cfg=CFG)[0].goal_xy
    inside = find_frontiers(g, INFO, robot_xy=(-1.5, 0.5), cfg=CFG, focus=(goal[0], goal[1], 0.3))
    assert [f.goal_xy for f in inside] == [goal]
    assert find_frontiers(g, INFO, robot_xy=(-1.5, 0.5), cfg=CFG, focus=(-1.5, 0.5, 0.5)) == []


def test_focus_clips_long_frontier_to_region():
    g = known_left_half()
    full = find_frontiers(g, INFO, robot_xy=(-1.5, 0.5), cfg=CFG)[0]
    ys = sorted(cell_to_world(INFO, r, c)[1] for r, c in full.cells)
    centre = (full.goal_xy[0], ys[0] + 0.3)
    clipped = find_frontiers(g, INFO, robot_xy=(-1.5, 0.5), cfg=CFG, focus=(centre[0], centre[1], 0.5))
    assert len(clipped) == 1
    gx, gy = clipped[0].goal_xy
    assert abs(full.goal_xy[1] - centre[1]) > 0.5 and abs(gy - centre[1]) <= 0.5


def test_blacklist_backs_off_exponentially_and_counts_failures():
    b = Blacklist(0.8, 30.0)
    b.add(1.0, 1.0, 0.0)
    assert b.blocked(1.0, 1.0, 29.0) and not b.blocked(1.0, 1.0, 31.0)
    b.add(1.1, 1.0, 100.0)
    assert b.blocked(1.0, 1.0, 159.0) and not b.blocked(1.0, 1.0, 161.0)
    assert b.failures(1.0, 1.0) == 2 and b.failures(5.0, 5.0) == 0
    for i in range(10):
        b.add(1.0, 1.0, 1000.0)
    assert not b.blocked(1.0, 1.0, 1241.0)


def test_second_arrival_at_same_frontier_counts_as_failure():
    b = Blacklist(0.8, 30.0)
    assert not b.reached(2.0, 2.0, 0.0) and not b.blocked(2.0, 2.0, 1.0)
    assert b.reached(2.2, 2.0, 50.0)
    assert b.blocked(2.0, 2.0, 51.0) and b.failures(2.0, 2.0) == 1


def test_blocked_frontier_sorts_after_smaller_unblocked_one_and_is_not_removed():
    g = np.full((30, 40), -1, dtype=np.int16)
    g[2:28, 0:10] = 0          # large known strip: a long frontier on its right edge
    g[10:14, 25:30] = 0        # small known patch far away: a short frontier
    robot = (-1.5, 0.5)
    base = find_frontiers(g, INFO, robot, CFG)
    big = max(base, key=lambda f: f.size)
    assert len(base) >= 2 and base[0] is big and not big.blocked
    blocked = [(big.goal_xy[0], big.goal_xy[1], 0.5)]
    again = find_frontiers(g, INFO, robot, CFG, blocked=blocked)
    assert len(again) == len(base)
    assert again[-1].goal_xy == big.goal_xy and again[-1].blocked and "recently blocked" in again[-1].notes
    assert not any(f.blocked for f in again[:-1])
    assert find_frontiers(g, INFO, robot, CFG)[0].goal_xy == big.goal_xy


# ---------------- residual frontiers ----------------
FINE = GridInfo(0.05, 0.0, 0.0, 200, 160)
CFG5 = FrontierConfig(min_frontier_size=5, clearance_m=0.2, min_goal_distance_m=0.2)


def hall():
    """A walled hall, 6 x 6 m of free space, mapped; everything else unknown."""
    g = np.full((160, 200), -1, dtype=np.int8)
    g[10:150, 10:150] = 100
    g[13:147, 13:147] = 0
    return g


def test_doorway_into_an_unexplored_room_is_never_dropped():
    g = hall()
    g[70:90, 144:147] = 0          # 1.0 m door through the east wall (3 cells thick)
    g[70:90, 147:150] = 0
    fs = find_frontiers(g, FINE, (3.0, 3.5), CFG5)
    assert any(f.goal_xy[0] > 6.5 for f in fs)


def test_sliver_of_unknown_behind_a_frontier_is_skipped_and_counted():
    g = hall()
    g[50:56, 80:86] = -1           # a 0.3 x 0.3 m unknown speck inside the hall: 0.09 m2
    skipped = {}
    assert find_frontiers(g, FINE, (3.0, 3.5), CFG5, skipped=skipped) == []
    assert skipped["tiny"] >= 1


def test_far_leftovers_are_swept_nearest_first():
    g = hall()
    for col in (30, 70, 110):
        g[20:40, col:col + 12] = -1   # three 1.0 x 0.6 m unknown notches
    cfg = FrontierConfig(min_frontier_size=5, clearance_m=0.2, min_goal_distance_m=0.2, distance_weight=1.0)
    fs = find_frontiers(g, FINE, (7.0, 6.5), cfg)
    neg = [f for f in fs if f.utility < 0]
    assert len(fs) == 3 and len(neg) >= 2
    assert fs[-len(neg):] == neg and [f.dist for f in neg] == sorted(f.dist for f in neg)
    assert all(f.utility >= 0 for f in fs[:len(fs) - len(neg)])


def test_goal_moves_along_the_frontier_after_a_failure_at_the_first_goal():
    g = np.full((60, 200), -1, dtype=np.int8)
    g[10:50, 10:100] = 0                                   # one long frontier along column 99 (2 m)
    info = GridInfo(0.05, 0.0, 0.0, 200, 60)
    cfg = FrontierConfig(min_frontier_size=5)
    f0 = find_frontiers(g, info, (1.0, 1.0), cfg)[0]
    bl = Blacklist(0.8, 30.0)
    bl.add(*f0.goal_xy, 0.0)
    again = find_frontiers(g, info, (1.0, 1.0), cfg, avoid=bl)
    assert len(again) == 1 and bl.failures(*again[0].goal_xy) == 0
    assert np.hypot(*(np.subtract(again[0].goal_xy, f0.goal_xy))) >= 0.8
    short = find_frontiers(g, info, (1.0, 1.0), cfg, avoid=Blacklist(0.8, 30.0))
    assert short[0].goal_xy == f0.goal_xy
