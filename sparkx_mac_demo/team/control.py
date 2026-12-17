"""Path following (team code). Pure pursuit on a list of map-frame points, with rotate-in-place for large heading errors."""
import math

from .params import PARAMS


def _closest_index(pose, path):
    return min(range(len(path)), key=lambda k: math.hypot(path[k][0] - pose.x, path[k][1] - pose.y))


def pure_pursuit(pose, path, lookahead=None):
    """Return (v, w, arrived). path: list of (x, y) map points, last one is the goal."""
    L = PARAMS["lookahead_m"] if lookahead is None else lookahead
    gx, gy = path[-1]
    if math.hypot(gx - pose.x, gy - pose.y) < 0.35:
        return 0.0, 0.0, True
    i = _closest_index(pose, path)
    target = path[-1]
    for k in range(i, len(path)):
        if math.hypot(path[k][0] - pose.x, path[k][1] - pose.y) >= L:
            target = path[k]
            break
    dx, dy = target[0] - pose.x, target[1] - pose.y
    # target in the robot frame: x forward, y left
    lx = math.cos(pose.th) * dx + math.sin(pose.th) * dy
    ly = -math.sin(pose.th) * dx + math.cos(pose.th) * dy
    alpha = math.atan2(ly, lx)
    if abs(alpha) > 1.0:                                 # large heading error: turn first
        w = max(-PARAMS["max_yaw_rps"], min(PARAMS["max_yaw_rps"], 2.0 * alpha))
        return 0.0, w, False
    dist = math.hypot(lx, ly)
    curvature = 2.0 * ly / max(dist * dist, 1e-6)
    v = PARAMS["cruise_speed_mps"]
    w = max(-PARAMS["max_yaw_rps"], min(PARAMS["max_yaw_rps"], v * curvature))
    return v, w, False
