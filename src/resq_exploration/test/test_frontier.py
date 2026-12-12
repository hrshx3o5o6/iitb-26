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
