import numpy as np

from sim.geometry import line_of_sight, ray_circles, ray_rects


def test_ray_hits_rectangle_at_expected_distance():
    rects = np.array([[5.0, -1.0, 6.0, 1.0]])
    d = ray_rects(np.array([0.0]), np.array([0.0]), np.array([1.0]), np.array([0.0]), rects, 20.0)
    assert abs(d[0] - 5.0) < 1e-9


def test_ray_misses_and_clips_to_max_range():
    rects = np.array([[5.0, 3.0, 6.0, 4.0]])
    d = ray_rects(np.array([0.0]), np.array([0.0]), np.array([1.0]), np.array([0.0]), rects, 12.0)
    assert d[0] == 12.0


def test_ray_hits_circle():
    circles = np.array([[4.0, 0.0, 0.5]])
    d = ray_circles(np.array([0.0]), np.array([0.0]), np.array([1.0]), np.array([0.0]), circles, 12.0)
    assert abs(d[0] - 3.5) < 1e-9


def test_line_of_sight_blocked_by_wall():
    rects = np.array([[-1.0, -10.0, 1.0, 10.0]])
    assert not line_of_sight((-5.0, 0.0), (5.0, 0.0), rects)
    assert line_of_sight((-5.0, 0.0), (-5.0, 15.0), rects)          # clear path beside the wall
