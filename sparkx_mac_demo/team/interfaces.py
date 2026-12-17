"""Data types that cross the boundary between the simulator and the team stack.

The simulator builds these; the team only reads them. They mirror what the real rover publishes:
a 2D lidar scan, a camera bundle (thermal, colour, depth) and the team's own detections.
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class Pose:
    """Rover pose in the map frame (x forward at start, y left, th counter-clockwise)."""
    x: float
    y: float
    th: float


@dataclass
class LidarScan:
    t: float
    angles: np.ndarray           # beam angles relative to the rover heading, radians
    ranges: np.ndarray           # metres; np.inf where the beam returned nothing


@dataclass
class CameraFrame:
    t: float
    thermal_k: np.ndarray        # float32 kelvin, same geometry as the colour and depth images
    rgb: np.ndarray              # uint8 (H, W, 3)
    depth_m: np.ndarray          # float32 metres
    focal_px: float              # camera calibration (fx = fy)
    cam_height_m: float


@dataclass
class Detection:
    kind: str                    # "survivor" | "fire" | "marker"
    x: float                     # map frame
    y: float
    score: float
    source: str                  # e.g. "thermal+rgb" or "aruco"
    extra: dict = field(default_factory=dict)


@dataclass(frozen=True)
class Hint:
    """A clue as the referee publishes it. It never carries coordinates."""
    hint_id: str
    text: str
    marker_id: int
    bearing_deg: float           # compass bearing marker -> person (0 = north, 90 = east)
    distance_m: float
