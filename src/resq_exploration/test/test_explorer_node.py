"""Node-level tests of the explorer's frontier filtering and give-up logic, with ROS stubbed out.

ExplorerNode is built with ``__new__`` (no rclpy node), driven through ``step`` and ``on_result`` against a
hand-made map, with the clock and the Nav2 client replaced.
"""
import random
import sys
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, patch

import numpy as np

_NAMES = ("rclpy", "rclpy.action", "rclpy.node", "rclpy.qos", "action_msgs", "action_msgs.msg", "builtin_interfaces",
          "builtin_interfaces.msg", "geometry_msgs", "geometry_msgs.msg", "nav2_msgs", "nav2_msgs.action",
          "nav2_msgs.srv", "nav_msgs", "nav_msgs.msg", "std_msgs", "std_msgs.msg", "std_srvs", "std_srvs.srv",
          "tf2_ros", "resq_interfaces", "resq_interfaces.msg", "resq_interfaces.srv", "visualization_msgs",
          "visualization_msgs.msg")


class _Node:
    pass


_stubs = {n: MagicMock() for n in _NAMES}
_stubs["rclpy.node"].Node = _Node
with patch.dict(sys.modules, _stubs):
    import resq_exploration.explorer_node as en
from resq_exploration.coverage import CameraCoverage, CoverageConfig
from resq_exploration.frontier import Blacklist, FrontierConfig, GridInfo

RES = 0.05
OK, FAIL = 4, 6
en.GoalStatus = NS(STATUS_SUCCEEDED=OK)


def two_rooms(gap="grazing", far="unknown"):
    """Room 1 (cols 5-54) and a door in its right wall (rows 20-44) into room 2 (cols 63-98, unknown).
    gap: 'grazing' leaves a stretch of half-observed cells (value 50, neither free nor occupied nor unknown) between
    the room and a free strip inside the door, as a door seen at a grazing angle does,
    'open' maps the threshold, 'band' also maps room 2 so the unknown is a thin band between two mapped rooms."""
    g = np.full((70, 100), -1, np.int8)
    g[5:61, 5:55] = 0
    g[4, 4:56] = g[61, 4:56] = 100
    g[4:62, 4] = 100
    g[4:20, 55] = g[46:62, 55] = 100
    g[19, 55:100] = g[45, 55:100] = 100
    g[20:45, 99] = 100
    if gap == "open":
        g[20:45, 55:63] = 0
    else:
        g[20:45, 55:66] = 50
        g[20:45, 66:73] = 0
    if far == "mapped":
        g[20:45, 64:99] = 0
    return g


class Harness:
    def __init__(self, grid, fail=None, robot=(0.75, 0.75), min_unknown_area=0.5):
        self.t = 0.0
        self.events = []
        self.goals = []
        self.fail = fail or (lambda t, xy: False)
        n = self.n = en.ExplorerNode.__new__(en.ExplorerNode)
        n.cfg = FrontierConfig(min_frontier_size=5, min_unknown_area_m2=min_unknown_area)
        n.goal_timeout, n.empty_checks_to_finish, n.enabled = 90.0, 3, True
        n.max_frontier_failures, n.view_wait_sec = 3, 3.0
        n.max_retry_rounds, n.retry_rounds_done, n.retry_delay_sec, n.retry_due = 1, 0, 45.0, None
        n.coverage = CameraCoverage(CoverageConfig())
        n.blacklist = Blacklist(0.8, 30.0)
        n.view_blacklist = Blacklist(0.8, 30.0)
        n.map = None
        n.goal_kind = n.view_goal = n.view_arrived = None
        n.coverage_dirty = False
        n.goal_handle = n.goal_xy = None
        n.goal_sent_at, n.pending, n.empty_checks, n.complete_reported = 0.0, False, 0, False
        n.focus = n.view_focus = None
        n.blocked, n.skipped, n.focus_reported = [], {}, False
        n.grid, n.ginfo = grid.copy(), GridInfo(RES, 0.0, 0.0, grid.shape[1], grid.shape[0])
        n.now = lambda: self.t
        n.nav = MagicMock()
        self.robot = robot
        n.robot_pose = lambda: (self.robot[0], self.robot[1], 0.0)
        n.get_logger = lambda: MagicMock()
        n.get_clock = lambda: MagicMock()
        n.publish_markers = lambda f: None
        n.ml_penalty = lambda r: None
        n.event = lambda a, b, c: self.events.append((self.t, a, c))
        n.send = self.send

    def send(self, xy, robot, yaw=None):
        n = self.n
        n.goal_xy, n.goal_sent_at, n.pending = xy, self.t, False
        n.goal_handle = MagicMock()
        self.goals.append((self.t, xy))

    def run(self, tmax, on_success=None):
        n = self.n
        while self.t < tmax and not n.complete_reported:
            self.t += 1.0
            n.step()
            if n.goal_handle is not None:
                xy = n.goal_xy
                ok = not self.fail(self.t, xy)
                n.on_result(NS(result=lambda: NS(status=OK if ok else FAIL)), xy)
                if ok and on_success:
                    on_success(n.grid, xy)
        return self

    @property
    def complete(self):
        return [e for e in self.events if e[1] == "EXPLORATION_COMPLETE"]


def explore_all(grid, xy):
    """A successful goal maps the unknown space inside the door and room 2 (what arriving would do)."""
    grid[20:45, 55:99][grid[20:45, 55:99] == -1] = 0


def strip_goals(h):
    return [g for g in h.goals if g[1][0] > 3.0]


def test_grazing_angle_door_frontier_is_kept():
    h = Harness(two_rooms("grazing"))
    fs = h.n.usable_frontiers((0.75, 0.75, 0.0), True)
    assert any(f.goal_xy[0] > 3.0 for f in fs), "the free strip inside the door was dropped as unreachable"
    assert h.n.skipped.get("unreachable", 0) == 0


def test_door_blocked_then_cleared_is_explored_before_completion():
    # Nav2 cannot get through the door until t=200: the first three tries (given up at about t=95) and the first
    # tries of the retry round (from about t=140) fail, a later one succeeds.
    h = Harness(two_rooms("grazing"), fail=lambda t, xy: t < 200 and xy[0] > 3.0)
    h.run(3000, on_success=explore_all)
    assert h.complete, "exploration never finished"
    cleared = [g for g in strip_goals(h) if g[0] >= 200]
    assert cleared, "the door was never tried again after it cleared"
    assert h.complete[0][0] > cleared[0][0], "completion was reported while the door was still unexplored"
    assert (h.n.grid[20:45, 55:99] == -1).sum() == 0


def test_random_goal_failures_never_drop_a_door():
    for seed in range(8):
        rng = random.Random(seed)
        h = Harness(two_rooms("grazing"), fail=lambda t, xy, rng=rng: rng.random() < 0.6)
        h.run(6000, on_success=explore_all)
        assert h.complete, seed
        assert (h.n.grid[20:45, 55:99] == -1).sum() == 0 or "given up" in h.complete[0][2], seed


def test_door_that_never_clears_ends_and_says_given_up():
    h = Harness(two_rooms("grazing"), fail=lambda t, xy: xy[0] > 3.0)
    h.run(6000)
    assert h.complete, "exploration must still terminate"
    assert "given up" in h.complete[0][2]
    assert h.n.retry_rounds_done == 1


def test_closed_pocket_is_still_skipped():
    g = two_rooms("open", "mapped")
    # A pocket of mapped floor with unknown inside, sealed by occupied cells, in the middle of room 1.
    g[25:55, 15:45] = 100
    g[27:53, 17:43] = 0
    g[35:46, 19:41] = -1
    h = Harness(g)
    fs = h.n.usable_frontiers((0.75, 0.75, 0.0), True)
    assert not any(25 <= f.goal_rc[0] < 55 and 15 <= f.goal_rc[1] < 45 for f in fs)
    assert h.n.skipped.get("unreachable", 0) >= 1


def test_slivers_are_still_skipped():
    g = two_rooms("open", "mapped")
    g[30:34, 20:24] = -1      # 0.04 m2 hole in the middle of mapped floor
    h = Harness(g)
    fs = h.n.usable_frontiers((0.75, 0.75, 0.0), True)
    assert not any(28 <= f.goal_rc[0] < 36 and 18 <= f.goal_rc[1] < 26 for f in fs)
    assert h.n.skipped.get("tiny", 0) >= 1


def test_thin_unknown_band_between_two_mapped_rooms_is_not_tiny():
    g = two_rooms("open", "mapped")
    g[20:45, 55:64] = 0
    g[20:45, 59:61] = -1      # two columns of unknown across the doorway; rooms on both sides are mapped
    h = Harness(g)
    fs = h.n.usable_frontiers((0.75, 0.75, 0.0), True)
    assert any(f.goal_xy[0] > 2.6 for f in fs), "the band to the mapped far room was skipped as tiny"


def test_given_up_frontiers_count_in_completion_text():
    h = Harness(two_rooms("grazing"), fail=lambda t, xy: xy[0] > 3.0)
    h.n.max_retry_rounds = 0
    h.run(6000)
    assert "given up" in h.complete[0][2]


def test_open_frontiers_include_goals_that_are_not_usable_right_now():
    h = Harness(two_rooms("grazing"))
    n, robot = h.n, (0.75, 0.75, 0.0)
    door = [f for f in n.open_frontiers(robot) if f.goal_xy[0] > 3.0]
    assert door
    for _ in range(3):
        n.blacklist.add(*door[0].goal_xy, 0.0)          # given up and on cooldown
    assert not [f for f in n.usable_frontiers(robot, True) if f.goal_xy[0] > 3.0]
    assert [f for f in n.open_frontiers(robot) if f.goal_xy[0] > 3.0], "the coverage grid would lose the frontier"
    # robot standing right at the frontier
    here = (door[0].goal_xy[0], door[0].goal_xy[1], 0.0)
    assert [f for f in n.open_frontiers(here) if f.goal_xy[0] > 3.0]


def test_view_goal_failures_do_not_count_against_frontiers():
    h = Harness(two_rooms("grazing"))
    n = h.n
    n.goal_kind, n.view_goal = "VIEW", NS(x=3.5, y=1.6, yaw=0.0, cells=None)
    n.coverage.record_attempt = lambda g: None
    for _ in range(3):
        n.view_done(failed=True)
        n.goal_kind, n.view_goal = "VIEW", NS(x=3.5, y=1.6, yaw=0.0, cells=None)
    assert n.blacklist.failures(3.5, 1.6) == 0 and n.view_blacklist.failures(3.5, 1.6) == 3


def wide_frontier_map():
    """One long frontier (4.5 m) along the bottom of a mapped hall, unknown space below it."""
    g = np.full((70, 100), -1, np.int8)
    g[10:30, 5:95] = 0
    g[9, 4:96] = 100
    g[9:30, 4] = 100
    g[9:30, 95] = 100
    return g


def test_publish_coverage_hands_open_frontiers_not_usable_ones_to_classify():
    # A frontier that is given up and on cooldown is not a usable goal, but the coverage grid must still see it.
    h = Harness(two_rooms("grazing"))
    n, robot = h.n, (0.75, 0.75, 0.0)
    door = [f for f in n.open_frontiers(robot) if f.goal_xy[0] > 3.0]
    assert door
    for _ in range(n.max_frontier_failures):
        n.blacklist.add(*door[0].goal_xy, 0.0)
    assert not [f for f in n.usable_frontiers(robot, True) if f.goal_xy[0] > 3.0], "setup: the door is given up"
    n.coverage_dirty, n.map, n.map_frame, n.pub_coverage = True, NS(info=None), "map", MagicMock()
    seen = {}

    def classify(grid, info, robot_xy, frontiers):
        seen["frontiers"] = list(frontiers)
        return np.zeros(grid.shape, np.int8), None
    n.coverage.classify = classify
    n.publish_coverage()
    assert [f for f in seen["frontiers"] if f.goal_xy[0] > 3.0], \
        "publish_coverage must use open_frontiers (usable_frontiers drops the given-up door)"
    n.pub_coverage.publish.assert_called_once()


def test_failed_goal_moves_along_the_frontier_in_both_modes():
    # find_frontiers must receive ``avoid``: after a failure the same frontier offers a different goal cell.
    for honour_cooldown in (True, False):
        h = Harness(wide_frontier_map(), robot=(1.0, 0.8))
        n, robot = h.n, (1.0, 0.8, 0.0)
        h.t = 1.0
        first = n.usable_frontiers(robot, honour_cooldown)
        assert len(first) == 1
        g1 = first[0].goal_xy
        n.blacklist.add(*g1, h.t)                                   # one failure: below the give-up count
        second = n.usable_frontiers(robot, honour_cooldown)
        assert len(second) == 1, f"the frontier vanished after one failure (honour_cooldown={honour_cooldown})"
        g2 = second[0].goal_xy
        assert np.hypot(g2[0] - g1[0], g2[1] - g1[1]) >= n.blacklist.separation_m, (honour_cooldown, g1, g2)


# ---------------- goal re-check and no-progress limit ----------------
def first_goal(h):
    h.t += 1.0
    h.n.step()
    assert h.n.goal_xy is not None, "no goal was sent"
    return h.n.goal_xy


def goal_cell(h):
    xy = h.n.goal_xy
    return int(xy[1] / RES), int(xy[0] / RES)


def test_wall_appearing_02m_from_the_active_goal_drops_it_without_a_failure():
    h = Harness(two_rooms("open"))
    xy = first_goal(h)
    r, c = goal_cell(h)
    h.n.grid[r - 12:r + 13, c + 4] = 100          # a wall 0.2 m east of the goal cell
    h.t += 1.0
    h.n.step()
    assert h.n.goal_xy is None and h.n.goal_handle is None, "the goal was kept"
    assert h.n.blacklist.failures(*xy) == 0, "the first drop must not count as a failure"


def test_goal_in_a_09m_door_keeps_its_goal():
    h = Harness(two_rooms("open"))
    xy = first_goal(h)
    r, c = goal_cell(h)
    h.n.grid[r - 9, c - 12:c + 13] = 100          # walls 0.45 m either side of the goal: a 0.9 m wide passage
    h.n.grid[r + 9, c - 12:c + 13] = 100
    h.t += 1.0
    h.n.step()
    assert h.n.goal_xy == xy and h.n.goal_handle is not None


def hang(h, until, move=None):
    """Step once a second with the goal never answered; move(t) -> new robot position or None."""
    while h.t < until and h.n.goal_xy is not None:
        h.t += 1.0
        if move:
            h.robot = move(h.t)
        h.n.step()


def test_motionless_robot_goal_ends_after_40_s_as_a_failure():
    h = Harness(two_rooms("open"))
    xy = first_goal(h)
    t0 = h.n.goal_sent_at
    hang(h, 200)
    assert h.n.goal_xy is None
    assert 40.0 < h.t - t0 <= 43.0, h.t - t0
    assert h.n.blacklist.failures(*xy) == 1


def test_slow_but_moving_robot_is_not_stopped_before_90_s():
    h = Harness(two_rooms("open"))
    first_goal(h)
    t0 = h.n.goal_sent_at
    hang(h, t0 + 89.0, move=lambda t: (0.75 + 0.02 * (t - t0), 0.75))   # 0.8 m per 40 s
    assert h.n.goal_xy is not None, "stopped while the robot was still making progress"
    hang(h, t0 + 100.0, move=lambda t: (0.75 + 0.02 * (t - t0), 0.75))
    assert h.n.goal_xy is None and h.t - t0 <= 92.0


def test_guard_exploration_ends_even_if_every_goal_hangs_without_moving():
    h = Harness(two_rooms("grazing"))
    n = h.n
    while h.t < 20000 and not n.complete_reported:
        h.t += 1.0
        n.step()
    assert n.complete_reported, "exploration never ended"
