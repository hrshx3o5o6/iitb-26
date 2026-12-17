"""Kinematic model of the rover, with wheel-odometry bias. Simulator only.

The true pose is what the physics uses. The odometry the team gets is integrated from the commanded
motion with a small constant bias, so it drifts the way wheel odometry does. There is no SLAM here,
so the drift is never corrected. That is the largest known gap in this demo.
"""
import numpy as np

from .geometry import point_rect_distance
from .world import ROBOT_RADIUS_M

V_MAX, W_MAX = 1.0, 1.5


class Robot:
    def __init__(self, rng, lin_bias=0.002, yaw_bias=0.001, gyro_bias=0.0001, x=0.0, y=0.0, th=0.0):
        self.rng = rng
        self.gyro_bias = gyro_bias * (1 + rng.uniform(-0.5, 0.5))   # rad/s, after the usual start-up calibration
        self.gyro_rate = 0.0
        self.x, self.y, self.th = float(x), float(y), float(th)
        self.v = 0.0
        self.w = 0.0
        self.odom = [float(x), float(y), float(th)]      # drift-prone estimate, starts at the origin
        self.lin_bias = lin_bias * (1 + rng.uniform(-0.5, 0.5))
        self.yaw_bias = yaw_bias * (1 + rng.uniform(-0.5, 0.5))
        self.in_contact_with = None                       # kind of obstacle currently touched

    def pose(self):
        return self.x, self.y, self.th

    def _blocked_by(self, px, py, world):
        for r in world.rects:
            if point_rect_distance(px, py, r) < ROBOT_RADIUS_M:
                return "wall"
        for p in world.people:
            if np.hypot(px - p.x, py - p.y) < ROBOT_RADIUS_M + 0.3:
                return p.kind                              # "survivor" or "mannequin"
        for d in world.decoys:
            if np.hypot(px - d.x, py - d.y) < ROBOT_RADIUS_M + 0.3:
                return "decoy"
        for m in world.markers:
            if np.hypot(px - m.x, py - m.y) < ROBOT_RADIUS_M + 0.15:
                return "marker"
        return None

    def step(self, v_cmd, w_cmd, dt, world):
        """Apply a command for dt seconds. Returns the obstacle kind the robot ran into, or None."""
        v = float(np.clip(v_cmd, -V_MAX, V_MAX))
        w = float(np.clip(w_cmd, -W_MAX, W_MAX))
        nx = self.x + v * np.cos(self.th) * dt
        ny = self.y + v * np.sin(self.th) * dt
        hit = self._blocked_by(nx, ny, world)
        if hit is None:
            self.x, self.y = nx, ny
            self.v = v
        else:
            self.v = 0.0                                   # stop at contact; turning on the spot is still allowed
        self.th = float((self.th + w * dt + np.pi) % (2 * np.pi) - np.pi)
        self.w = w
        self.gyro_rate = w + self.gyro_bias + self.rng.normal(0.0, 0.002)   # IMU yaw rate, 10 Hz sample here
        # Wheels measure what actually happened: a blocked rover integrates zero forward motion.
        self.odom[0] += self.v * (1 + self.lin_bias) * np.cos(self.odom[2]) * dt
        self.odom[1] += self.v * (1 + self.lin_bias) * np.sin(self.odom[2]) * dt
        self.odom[2] = float((self.odom[2] + w * (1 + self.yaw_bias) * dt + np.pi) % (2 * np.pi) - np.pi)
        return hit

    def odometry(self):
        return tuple(self.odom)
