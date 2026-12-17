"""Vectorised ray casting used by the simulator's sensor physics.

Only the simulator imports this module. Team code never sees ground-truth geometry.
"""
import numpy as np


def ray_rects(ox, oy, dx, dy, rects, max_r):
    """Distance from each ray origin along its (unit) direction to the nearest rectangle.

    ox, oy, dx, dy: (N,) arrays. rects: (M, 4) array of x0, y0, x1, y1.
    Returns (N,) distances, clipped to max_r where nothing is hit.
    Rays that start inside a rectangle are treated as not hitting it.
    """
    ox = np.asarray(ox, dtype=float)[:, None]
    oy = np.asarray(oy, dtype=float)[:, None]
    dx = np.asarray(dx, dtype=float)
    dy = np.asarray(dy, dtype=float)
    if len(rects) == 0:
        return np.full(len(dx), float(max_r))
    with np.errstate(divide="ignore", invalid="ignore"):
        ix = np.where(np.abs(dx) < 1e-12, 1e12, 1.0 / np.where(dx == 0, 1.0, dx))[:, None]
        iy = np.where(np.abs(dy) < 1e-12, 1e12, 1.0 / np.where(dy == 0, 1.0, dy))[:, None]
    x0, y0, x1, y1 = np.asarray(rects, dtype=float).T
    tx1, tx2 = (x0 - ox) * ix, (x1 - ox) * ix
    ty1, ty2 = (y0 - oy) * iy, (y1 - oy) * iy
    tmin = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
    tmax = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
    hit = (tmax >= tmin) & (tmin > 0)
    t = np.where(hit, tmin, np.inf)
    return np.minimum(t.min(axis=1), max_r)


def ray_circles(ox, oy, dx, dy, circles, max_r):
    """Same as ray_rects but against circles given as (K, 3) rows of cx, cy, r."""
    ox = np.asarray(ox, dtype=float)[:, None]
    oy = np.asarray(oy, dtype=float)[:, None]
    dx = np.asarray(dx, dtype=float)[:, None]
    dy = np.asarray(dy, dtype=float)[:, None]
    if len(circles) == 0:
        return np.full(dx.shape[0], float(max_r))
    cx, cy, r = np.asarray(circles, dtype=float).T
    ex, ey = ox - cx, oy - cy
    b = ex * dx + ey * dy
    c = ex * ex + ey * ey - r * r
    disc = b * b - c
    t = -b - np.sqrt(np.maximum(disc, 0.0))
    hit = (disc >= 0) & (t > 0)
    t = np.where(hit, t, np.inf)
    return np.minimum(t.min(axis=1), max_r)


def ray_scene(ox, oy, dx, dy, rects, circles, max_r):
    """Nearest hit against both rectangles (walls, buildings) and circles (people, posts)."""
    return np.minimum(ray_rects(ox, oy, dx, dy, rects, max_r),
                      ray_circles(ox, oy, dx, dy, circles, max_r))


def line_of_sight(a, b, rects):
    """True when no rectangle blocks the straight segment from point a to point b."""
    ax, ay = a
    bx, by = b
    d = float(np.hypot(bx - ax, by - ay))
    if d < 1e-9:
        return True
    dx, dy = (bx - ax) / d, (by - ay) / d
    t = ray_rects(np.array([ax]), np.array([ay]), np.array([dx]), np.array([dy]), rects, d + 1.0)[0]
    return t >= d - 0.05


def point_rect_distance(px, py, rect):
    x0, y0, x1, y1 = rect
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return float(np.hypot(dx, dy))
