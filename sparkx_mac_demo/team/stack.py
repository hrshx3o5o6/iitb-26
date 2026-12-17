"""Wires the team's nodes together: localisation, perception -> memory, lidar -> grid, mission -> motion.

The simulation loop only calls on_odometry / on_scan / on_frame / step. The team keeps its own pose estimate:
wheel odometry predicts the motion, and lidar scan matching against the grid corrects the drift.
"""
import math

from .interfaces import Pose
from .memory import SemanticMemory
from .mission import Mission
from .perception import Perception
from . import planner
from .planner import OccupancyGrid


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class TeamStack:
    def __init__(self, api, info, model=None):
        planner.configure(info["map_half_m"])          # the mission's own map size
        self.perception = Perception(model)
        self.memory = SemanticMemory()
        self.grid = OccupancyGrid()
        self.mission = Mission(api, info, self.memory, self.grid)
        self.est = Pose(0.0, 0.0, 0.0)   # map frame: start pose, x forward at start
        self._odom_prev = None
        self._scans = 0
        self.detections_log = []         # (t, kind, x, y, score, source) for the run log
        self.loc_log = []                # (t, est_x, est_y, est_th) at every scan, for the error report

    # ------------------------------------------------------------------ sensors in
    def on_odometry(self, t, odom, gyro_rate):
        """Dead reckoning: travelled distance from the wheels, heading from the gyro (wheel yaw drifts badly)."""
        if self._odom_prev is None:
            self._odom_prev, self._t_prev = odom, t
            return
        p = self._odom_prev
        dx, dy = odom.x - p.x, odom.y - p.y
        dist = math.cos(p.th) * dx + math.sin(p.th) * dy          # signed distance along the wheel heading
        dt = t - self._t_prev
        dth = gyro_rate * dt
        e = self.est
        mid = e.th + dth / 2
        self.est = Pose(e.x + dist * math.cos(mid), e.y + dist * math.sin(mid), _wrap(e.th + dth))
        self._odom_prev, self._t_prev = odom, t

    def on_scan(self, t, scan):
        if self._scans > 0:
            self.est = self.grid.match(self.est, scan)     # correct the drift against the map so far
        self._scans += 1
        self.grid.update(self.est, scan)
        self.loc_log.append((t, self.est.x, self.est.y, self.est.th))

    def on_frame(self, frame):
        self.grid.mark_view(self.est)
        dets = self.perception.process(frame, self.est)
        self.memory.ingest(dets, frame.t)
        for d in dets:
            self.detections_log.append((frame.t, d.kind, d.x, d.y, round(d.score, 3), d.source))

    # ------------------------------------------------------------------ decisions out
    def step(self, t):
        return self.mission.step(t, self.est)
