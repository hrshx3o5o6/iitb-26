"""Sensor models: 2D lidar and a forward camera (thermal + colour + depth), rendered from ground truth.

Simplifications, stated up front:
  * the lidar is 2D (one plane) and the camera has no pitch and no lens distortion;
  * one image geometry is shared by thermal, colour and depth (the real rover has three sensors);
  * people are drawn as flat boxes with a head, not as meshes.
Everything the team receives is derived from these renders. The team never reads World directly.
"""
import cv2
import numpy as np

from team.interfaces import CameraFrame, LidarScan

from .geometry import ray_rects, ray_scene

LIDAR_BEAMS = 360
LIDAR_MAX_M = 12.0
LIDAR_MIN_M = 0.15
LIDAR_SIGMA_M = 0.01

IMG_W, IMG_H = 320, 256
CAM_FOV = np.deg2rad(87.0)
CAM_F = (IMG_W / 2) / np.tan(CAM_FOV / 2)     # focal length in pixels
CAM_H = 0.55                                  # camera height above ground, metres
CAM_RANGE_M = 12.0
AMBIENT_K = 298.0
FIRE_K = 653.0                                # the thermal camera saturates here
THERMAL_SIGMA_K = 0.3
TAG_M = 0.825
SKIN = (224, 172, 140)
PANTS = (50, 50, 70)

_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
_tag_cache = {}


def _tag_image(marker_id):
    if marker_id not in _tag_cache:
        _tag_cache[marker_id] = cv2.aruco.generateImageMarker(_DICT, int(marker_id), 64)
    return _tag_cache[marker_id]


def lidar_scan(world, x, y, th, rng, t):
    rel = np.linspace(-np.pi, np.pi, LIDAR_BEAMS, endpoint=False)
    ang = th + rel
    n = LIDAR_BEAMS
    d = ray_scene(np.full(n, x), np.full(n, y), np.cos(ang), np.sin(ang),
                  world.rects, world.solid_circles(), LIDAR_MAX_M)
    hit = d < LIDAR_MAX_M
    ranges = np.full(n, np.inf)
    ranges[hit] = np.maximum(d[hit] + rng.normal(0.0, LIDAR_SIGMA_M, hit.sum()), LIDAR_MIN_M)
    return LidarScan(t=t, angles=rel, ranges=ranges)


def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class _Ent:
    """One drawable box in the world: centre, half width, z range, appearance."""
    __slots__ = ("x", "y", "half_w", "z0", "z1", "kind", "temp_k", "shirt", "posture", "tag_id")

    def __init__(self, x, y, half_w, z0, z1, kind, temp_k=AMBIENT_K, shirt=(0, 0, 0), posture="standing", tag_id=-1):
        self.x, self.y, self.half_w, self.z0, self.z1 = x, y, half_w, z0, z1
        self.kind, self.temp_k, self.shirt, self.posture, self.tag_id = kind, temp_k, shirt, posture, tag_id


def _entities(world):
    out = []
    for p in world.people:
        w, h = p.size
        kind = "person" if p.kind == "survivor" else "mannequin"
        out.append(_Ent(p.x, p.y, w / 2, 0.0, h, kind, p.temp_k, p.shirt, p.posture))
    for d in world.decoys:
        w, h, _ = HEAT_DECOY_SIZE[d.kind]
        out.append(_Ent(d.x, d.y, w / 2, 0.0, h, d.kind, d.temp_k))
    for f in world.fires:
        out.append(_Ent(f.x, f.y, f.radius, 0.0, 3.0, "fire", FIRE_K))
    for m in world.markers:
        out.append(_Ent(m.x, m.y, 0.06, 0.0, 1.2, "post"))
        out.append(_Ent(m.x, m.y, TAG_M / 2, 1.2, 1.2 + TAG_M, "tag", tag_id=m.id))
    return out


HEAT_DECOY_SIZE = {"drum": (0.6, 0.9, (120, 120, 125)), "locker": (0.5, 1.8, (150, 150, 160))}


def _pattern(e, uu, vv, rng):
    """RGB and thermal values for each pixel of an entity's patch. uu, vv in [0, 1]; vv = 0 at the top."""
    h, w = uu.shape
    rgb = np.zeros((h, w, 3), np.uint8)
    k = np.full((h, w), e.temp_k, np.float32)
    if e.kind == "person":
        rgb[:] = e.shirt
        rgb[vv >= 0.6] = PANTS
        if e.posture == "lying":
            head = uu < 0.18
        else:
            head = (vv < 0.12) & (uu > 0.25) & (uu < 0.75)
        rgb[head] = SKIN
    elif e.kind == "mannequin":
        rgb[:] = (235, 235, 235)
    elif e.kind == "drum":
        rgb[:] = HEAT_DECOY_SIZE["drum"][2]
    elif e.kind == "locker":
        rgb[:] = HEAT_DECOY_SIZE["locker"][2]
    elif e.kind == "fire":
        noise = rng.integers(0, 90, (h, w))
        rgb[..., 0] = 230
        rgb[..., 1] = (60 + noise).astype(np.uint8)
        rgb[..., 2] = 20
    elif e.kind == "post":
        rgb[:] = (70, 70, 70)
        k[:] = AMBIENT_K
    elif e.kind == "tag":
        rgb[:] = 255
        side = max(1, int(min(h, w) * 0.8))
        tag = cv2.resize(_tag_image(e.tag_id), (side, side), interpolation=cv2.INTER_NEAREST)
        y0, x0 = (h - side) // 2, (w - side) // 2
        rgb[y0:y0 + side, x0:x0 + side] = cv2.cvtColor(tag, cv2.COLOR_GRAY2RGB)
        k[:] = AMBIENT_K
    return rgb, k


def _row(z, d):
    return int(round(IMG_H / 2 - CAM_F * (z - CAM_H) / d))


def _draw(e, x, y, th, rgb, thermal, depth, rng):
    dx, dy = e.x - x, e.y - y
    d = float(np.hypot(dx, dy))
    if d < 0.5 or d > CAM_RANGE_M:
        return
    rel = float(_wrap(np.arctan2(dy, dx) - th))
    half_ang = float(np.arctan(e.half_w / d))
    if abs(rel) - half_ang > CAM_FOV / 2:
        return
    cW = (IMG_W - 1) / 2
    ca = cW - CAM_F * np.tan(rel + half_ang)
    cb = cW - CAM_F * np.tan(rel - half_ang)
    c0, c1 = max(int(np.floor(min(ca, cb))), 0), min(int(np.ceil(max(ca, cb))), IMG_W - 1)
    r0, r1 = max(_row(e.z1, d), 0), min(_row(e.z0, d), IMG_H - 1)
    if c1 < c0 or r1 < r0:
        return
    hh, ww = r1 - r0 + 1, c1 - c0 + 1
    uu, vv = np.meshgrid((np.arange(ww) + 0.5) / ww, (np.arange(hh) + 0.5) / hh)
    patch_rgb, patch_k = _pattern(e, uu, vv, rng)
    rgb_v = rgb[r0:r1 + 1, c0:c1 + 1]
    th_v = thermal[r0:r1 + 1, c0:c1 + 1]
    dep_v = depth[r0:r1 + 1, c0:c1 + 1]
    m = d < dep_v                              # z-test: only where this box is the nearest surface
    rgb_v[m] = patch_rgb[m]
    th_v[m] = patch_k[m]
    dep_v[m] = d


def camera_frame(world, x, y, th, rng, t):
    H, W = IMG_H, IMG_W
    cW = (W - 1) / 2
    cols = np.arange(W)
    rel_c = np.arctan((cW - cols) / CAM_F)           # positive = left of the optical axis
    wall_d = ray_rects(np.full(W, x), np.full(W, y), np.cos(th + rel_c), np.sin(th + rel_c),
                       world.rects, CAM_RANGE_M)
    depth = np.tile(wall_d.astype(np.float32), (H, 1))
    thermal = np.full((H, W), AMBIENT_K, np.float32)
    rgb = np.zeros((H, W, 3), np.uint8)
    rgb[: H // 2] = (175, 195, 215)
    rgb[H // 2:] = (110, 110, 108)
    for c in range(W):
        d = wall_d[c]
        if d < CAM_RANGE_M:
            top, bot = max(_row(6.0, d), 0), min(_row(0.0, d), H - 1)
            rgb[top:bot + 1, c] = (150, 135, 120)
    for e in sorted(_entities(world), key=lambda e: -np.hypot(e.x - x, e.y - y)):   # far first
        _draw(e, x, y, th, rgb, thermal, depth, rng)
    thermal += rng.normal(0.0, THERMAL_SIGMA_K, thermal.shape).astype(np.float32)
    depth *= (1.0 + rng.normal(0.0, 0.01, depth.shape)).astype(np.float32)
    return CameraFrame(t=t, thermal_k=thermal, rgb=rgb, depth_m=depth, focal_px=float(CAM_F), cam_height_m=CAM_H)
