import math

import numpy as np

from resq_exploration.coverage import CameraCoverage, CoverageConfig
from resq_exploration.frontier import FrontierConfig, GridInfo, find_frontiers


def make(x0, x1, y0, y1, res=0.05, fill=-1):
    info = GridInfo(res, x0, y0, int(round((x1 - x0) / res)), int(round((y1 - y0) / res)))
    return np.full((info.height, info.width), fill, dtype=np.int8), info


def rect(grid, info, x0, x1, y0, y1, val):
    c0, c1 = int(round((x0 - info.origin_x) / info.resolution)), int(round((x1 - info.origin_x) / info.resolution))
    r0, r1 = int(round((y0 - info.origin_y) / info.resolution)), int(round((y1 - info.origin_y) / info.resolution))
    grid[max(r0, 0):r1, max(c0, 0):c1] = val


def value(out, info, x, y):
    return int(out[int(math.floor((y - info.origin_y) / info.resolution)),
                   int(math.floor((x - info.origin_x) / info.resolution))])


def open_room():
    g, info = make(-8, 8, -8, 8, fill=0)
    return g, info


def test_open_room_view_marks_cone_only():
    g, info = open_room()
    cov = CameraCoverage()
    cov.add_view(0.0, 0.0, 0.0, 1.0, g, info)
    assert cov.seen_at(3.0, 0.0)
    assert not cov.seen_at(-3.0, 0.0)
    assert not cov.seen_at(6.0, 0.0)
    assert not cov.seen_at(3.0, 3.0)  # 45 degrees off axis


def test_wall_and_unknown_band_block_but_one_cell_streak_does_not():
    for kind, expected in (("wall", False), ("band", False), ("streak", True)):
        g, info = open_room()
        if kind == "wall":
            rect(g, info, 2.0, 2.15, -8, 8, 100)
        elif kind == "band":
            rect(g, info, 2.0, 2.3, -8, 8, -1)
        else:
            rect(g, info, 2.0, 2.05, -8, 8, -1)
        cov = CameraCoverage()
        cov.add_view(0.0, 0.0, 0.0, 1.0, g, info)
        assert cov.seen_at(1.5, 0.0)
        assert cov.seen_at(3.5, 0.0) == expected, kind


def test_view_before_mapping_is_recast_only_while_recent():
    unmapped, info = make(-8, 8, -8, 8)
    mapped, _ = open_room()
    cov = CameraCoverage()
    cov.add_view(0.0, 0.0, 0.0, 100.0, unmapped, info)
    assert not cov.seen_at(3.0, 0.0)
    cov.on_map(mapped, info, 103.0)
    assert cov.seen_at(3.0, 0.0)
    late = CameraCoverage()
    late.add_view(0.0, 0.0, 0.0, 100.0, unmapped, info)
    late.on_map(mapped, info, 110.0)
    assert not late.seen_at(3.0, 0.0)


def test_map_origin_shift_keeps_world_cells_seen():
    a, ia = make(-6, 6, -6, 6, fill=0)
    b, ib = make(-6 - 1.37, 6 - 1.37, -6 - 0.62, 6 - 0.62, fill=0)
    cov = CameraCoverage()
    cov.add_view(0.0, 0.0, 0.0, 1.0, a, ia)
    oa, _ = cov.classify(a, ia, (0.0, 0.0), [])
    ob, _ = cov.classify(b, ib, (0.0, 0.0), [])
    for p in ((3.0, 0.0), (-3.0, 0.0), (1.0, 0.5)):
        assert value(oa, ia, *p) == value(ob, ib, *p)
    assert value(ob, ib, 3.0, 0.0) == 100


def unsee(cov, x0, x1, y0, y1):
    xs = np.arange(x0, x1, 0.05) + 0.025
    ys = np.arange(y0, y1, 0.05) + 0.025
    gx, gy = np.meshgrid(xs, ys)
    r, c, ok = cov._lat(gx.ravel(), gy.ravel())
    cov.seen[r[ok], c[ok]] = False


def test_slivers_and_patches():
    g, info = make(-4, 4, -4, 4, fill=0)
    cov = CameraCoverage()
    cov.seen[:] = True
    unsee(cov, -3.0, 3.0, 1.0, 1.2)       # 0.2 m strip
    unsee(cov, -1.0, 0.0, -2.0, -1.0)     # 1 x 1 m patch
    out, _ = cov.classify(g, info, (0.0, 0.0), [])
    assert value(out, info, 0.0, 1.1) == 1
    assert value(out, info, -0.5, -1.5) == 0
    seen, unseen, open_ = cov.stats()
    assert open_ >= 0.9 and unseen > open_


def test_unreachable_free_space_is_ignored():
    g, info = make(-6, 6, -4, 4, fill=100)
    rect(g, info, -5, -1, -3, 3, 0)    # robot room
    rect(g, info, 1, 5, -3, 3, 0)      # closed room
    cov = CameraCoverage()
    out, _ = cov.classify(g, info, (-3.0, 0.0), [])
    assert value(out, info, 3.0, 0.0) == -1
    assert value(out, info, -3.0, 0.0) in (0, 1)


def room_with_patch():
    g, info = make(-4, 4, -4, 4, fill=0)
    cov = CameraCoverage()
    cov.seen[:] = True
    unsee(cov, 1.0, 2.0, 1.0, 2.0)
    return g, info, cov


def test_attempts_give_up_cells_and_end_planning():
    g, info, cov = room_with_patch()
    cov.classify(g, info, (-2.0, -2.0), [])
    goal = cov.plan_view(g, info, (-2.0, -2.0))
    assert goal is not None and goal.gain_m2 >= 0.3
    for _ in range(3):
        cov.record_attempt(goal)
    out, _ = cov.classify(g, info, (-2.0, -2.0), [])
    assert value(out, info, 1.5, 1.5) == 2
    for _ in range(10):  # any residual cells outside that view also run out
        goal = cov.plan_view(g, info, (-2.0, -2.0))
        if goal is None:
            break
        for _ in range(3):
            cov.record_attempt(goal)
    assert cov.plan_view(g, info, (-2.0, -2.0)) is None


def test_scope_limits_planning():
    g, info, cov = room_with_patch()
    assert cov.plan_view(g, info, (-2.0, -2.0), scope=(-2.5, -2.5, 1.0)) is None
    assert cov.plan_view(g, info, (-2.0, -2.0), scope=(1.5, 1.5, 1.0)) is not None


# ---------------- dusk reproduction ----------------
def dusk_map():
    g, info = make(-1.65, 12.65, -5.15, 1.15)
    rect(g, info, -1.65, 12.65, -5.15, 1.15, 100)
    rect(g, info, -1.5, 12.5, -1.0, 1.0, 0)          # corridor
    rect(g, info, 3.0, 12.5, -5.0, -1.15, 0)         # room C
    rect(g, info, 6.0, 6.9, -1.15, -1.0, 0)          # door through the wall
    ys, xs = np.mgrid[0:info.height, 0:info.width]
    wx, wy = info.origin_x + (xs + 0.5) * info.resolution, info.origin_y + (ys + 0.5) * info.resolution
    g[(wx - 5.0) ** 2 + (wy + 2.6) ** 2 <= 0.15 ** 2] = 100
    return g, info


DUSK_SPINS = [(3.35, 0.44), (2.96, -0.48), (5.18, 0.44), (5.56, -0.48)]
DUSK_VIEWS = [(5.69, -0.45, -0.31), (6.22, -0.65, -0.74), (6.48, -1.18, -1.41), (6.43, -1.83, -1.74),
              (6.30, -2.47, -1.81), (5.69, -2.31, 2.52), (5.44, -2.82, -1.90)]


def test_dusk_reproduction_lidar_clears_room_but_camera_has_not_looked():
    g, info = dusk_map()
    cov = CameraCoverage()
    t = 0.0
    for x, y in DUSK_SPINS:
        for k in range(int(2 * math.pi / 0.3) + 1):
            t += 0.1
            cov.add_view(x, y, -math.pi + 0.3 * k, t, g, info)
    for x, y, yaw in DUSK_VIEWS:
        t += 1.0
        cov.add_view(x, y, yaw, t, g, info)
    robot, scope = (5.44, -2.82), (4.26, -0.48, 2.5)
    assert find_frontiers(g, info, robot, FrontierConfig(), focus=scope) == []
    cov.classify(g, info, robot, [])
    assert not cov.seen_at(4.7, -2.6)
    assert cov.stats(scope)[2] >= 0.5
    goals = 0
    while True:
        goal = cov.plan_view(g, info, robot, scope=scope)
        if goal is None:
            break
        goals += 1
        assert goals <= 12
        robot = (goal.x, goal.y)
        t += 1.0
        cov.add_view(goal.x, goal.y, goal.yaw, t, g, info)
        cov.record_attempt(goal)
        cov.classify(g, info, robot, [])
    assert cov.seen_at(4.7, -2.6)


def test_unmapped_cells_get_their_own_value():
    g, info = make(-2, 2, -2, 2, fill=-1)
    rect(g, info, -1, 1, -1, 1, 0)
    cov = CameraCoverage()
    out, _ = cov.classify(g, info, (0.0, 0.0), [])
    assert value(out, info, 1.5, 1.5) == 3 and value(out, info, 0.0, 0.0) in (0, 1, 100)


def test_thin_diagonal_walls_do_not_leak_rays():
    g, info = make(-10, 10, -10, 10, fill=0)
    for r in range(info.height):
        c = 440 - r
        if 0 <= c < info.width:
            g[r, c] = 100          # one cell thick, 45 degrees: x + y = 2
    cov = CameraCoverage()
    cov.add_view(0.0, 0.0, math.pi / 4, 1.0, g, info)
    rr, cc = np.nonzero(cov.seen)
    x, y = cov._ox + (cc + 0.5) * 0.1, cov._oy + (rr + 0.5) * 0.1
    assert int((x + y > 2.45).sum()) == 0 and len(rr) > 50


def test_coverage_summary_is_unknown_when_nothing_is_reachable():
    g, info = make(-4, 4, -4, 4, fill=100)
    rect(g, info, 2.0, 3.0, 2.0, 3.0, 0)   # free space the robot is not in
    cov = CameraCoverage()
    cov.views = 1
    text, known = cov.summarize(g, info, (-3.0, -3.0), None)
    assert not known and "unknown" in text


def test_frontiers_beyond_debris_or_walls_are_unreachable():
    from resq_exploration.frontier import Frontier
    g, info = make(-5, 5, -5, 5, fill=-1)
    rect(g, info, -4, 4, -4, 4, 100)
    rect(g, info, -3.8, 3.8, -3.8, 3.8, 0)
    rect(g, info, 1.0, 1.15, -3.8, 3.8, 100)      # debris line splitting the room
    cov = CameraCoverage()

    def front(x, y):
        r, c = int((y + 5) / 0.05), int((x + 5) / 0.05)
        return Frontier([(r, c)], (r, c), (x, y), 1)
    near, behind = front(-2.0, 0.0), front(2.5, 0.0)
    kept, dropped = cov.reachable_goals(g, info, (-3.0, 0.0), [near, behind])
    assert kept == [near] and dropped == [behind]
    kept, dropped = cov.reachable_goals(g, info, (-4.6, -4.6), [near, behind])   # robot off navigable space
    assert kept == [near, behind] and dropped == []


def test_focus_region_without_reachable_space_reports_exhausted_not_unknown():
    g, info = make(-6, 6, -6, 6, fill=100)
    rect(g, info, -5, 0, -5, 0, 0)                       # the robot's room
    cov = CameraCoverage()
    cov.views = 1
    text, known = cov.summarize(g, info, (-2.5, -2.5), (4.0, 4.0, 1.0))   # focus on solid wall elsewhere
    assert known and "no reachable space" in text
    text, known = cov.summarize(g, info, (3.0, 3.0), (4.0, 4.0, 1.0))     # robot itself off navigable space
    assert not known
