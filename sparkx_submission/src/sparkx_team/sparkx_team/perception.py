"""TEAM FILE 1 of 4 - perception.py                                   (team solution)

What this node does, per camera frame (5 Hz by default):
  * fire:    saturated thermal pixels (>= 620 K) -> 'fire' detection
  * survivor: warm blobs (300.5 - 600 K) -> 8 features (thermal, size, colour, skin) -> trained
              logistic regression (models/person_logreg.json, plain numbers) -> 'survivor' if p >= 0.5
  * marker:  ArUco DICT_4X4_100 on the colour image -> 'marker:<number>' (range from the tag's width)

Geometry. The thermal camera has its own intrinsics and a narrower field of view. A thermal pixel is mapped to
the colour image through the bearing it represents (the two cameras sit a few cm apart, so the parallax is
ignored). Range comes from the depth image at that colour pixel. The point is then transformed to the map frame
with TF at the image's own time stamp, so a turning rover does not smear the position.

Inputs : /thermal/image_raw (mono16, kelvin = value * 0.01), /camera/color/image_raw (rgb8),
         /camera/depth/image_raw (32FC1 metres), camera_info for both, TF map -> camera_color_optical_frame.
Output : /perception/detections (Detection3DArray in map), /perception/snapshot (CompressedImage, evidence).
"""
import json
import math
import os

import cv2
import numpy as np
import rclpy
import tf2_ros
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

FEATURE_NAMES = ['thermal_peak_rel_k', 'thermal_mean_rel_k', 'width_m', 'height_m',
                 'aspect_h_over_w', 'sat_mean', 'skin_frac', 'lum_std']
TAG_SIZE_M = 0.825
ARUCO_DICT = cv2.aruco.DICT_4X4_100


# ---------------------------------------------------------------- model (plain numbers, no pickle)
class Logistic:
    def __init__(self, d):
        self.mean = np.asarray(d['mean'], float)
        self.std = np.asarray(d['std'], float)
        self.w = np.asarray(d['w'], float)
        self.b = float(d['b'])

    def proba(self, x):
        z = ((np.asarray(x, float) - self.mean) / self.std) @ self.w + self.b
        return 1.0 / (1.0 + math.exp(-max(-30.0, min(30.0, float(z)))))


def load_model(model_dir):
    path = os.path.join(model_dir, 'person_logreg.json') if model_dir else ''
    try:
        with open(path) as f:
            d = json.load(f)
        if d.get('feature_names') != FEATURE_NAMES:
            raise ValueError('feature list differs from the code')
        return Logistic(d)
    except (OSError, ValueError, KeyError) as e:
        print(f'[perception] trained model not loaded ({e}); using the size rule', flush=True)
        return None


def size_rule(f):
    """Fallback only: a warm blob of person size. Logged whenever it is used."""
    return 1.0 if (0.9 <= f[3] <= 2.0 and 0.3 <= f[2] <= 1.0) else 0.0


# ---------------------------------------------------------------- geometry helpers
def quat_to_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def thermal_to_colour_col(u_t, cx_t, fx_t, cx_c, fx_c):
    """Column in the colour image that a thermal column looks at (same bearing)."""
    return cx_c + fx_c * math.tan(math.atan((u_t - cx_t) / fx_t))


def blob_features(thermal_k, rgb, depth, sub, box_c, box_r, fx_c, fx_t):
    """Feature vector for one warm blob. box_c is the thermal bbox (x, y, w, h), box_r the colour bbox."""
    x, y, w, h = box_c
    d_vals = depth[box_r[1]:box_r[1] + box_r[3], box_r[0]:box_r[0] + box_r[2]]
    d_vals = d_vals[np.isfinite(d_vals) & (d_vals > 0.3)]
    if d_vals.size == 0:
        return None, None
    d = float(np.median(d_vals))
    k = thermal_k[y:y + h, x:x + w][sub]
    width_m = w * d / fx_t
    height_m = h * d / fx_t
    rx, ry, rw, rh = box_r
    crop = rgb[ry:ry + rh, rx:rx + rw]
    if crop.size == 0:
        return None, None
    px = crop.reshape(-1, 3).astype(np.float32) / 255.0
    r, g, b = px[:, 0], px[:, 1], px[:, 2]
    mx, mn = np.maximum(np.maximum(r, g), b), np.minimum(np.minimum(r, g), b)
    sat = (mx - mn) / np.maximum(mx, 1e-6)
    skin = (r > g) & (g > b) & (sat > 0.15) & (sat < 0.45) & (mx > 0.47) & ((r - g) < 0.35)
    lum = 0.299 * r + 0.587 * g + 0.114 * b
    feats = np.array([float(k.max()) - 300.0, float(k.mean()) - 300.0, width_m, height_m,
                      height_m / max(width_m, 0.05), float(sat.mean()), float(skin.mean()), float(lum.std())])
    return feats, d


# ---------------------------------------------------------------- node
class Perception(Node):
    def __init__(self):
        super().__init__('sparkx_perception')
        self.bridge = CvBridge()
        model_dir = self.declare_parameter('model_dir', '').value
        self.rate_hz = float(self.declare_parameter('rate_hz', 5.0).value)
        self.min_p = float(self.declare_parameter('survivor_p_min', 0.5).value)
        self.model = load_model(model_dir)
        self.thermal = None           # kelvin float32
        self.rgb = None               # uint8 RGB
        self.depth = None             # float32 metres
        self.stamp = None
        self.K_t = None
        self.K_c = None
        self.frame_c = 'camera_color_optical_frame'
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.create_subscription(Image, '/thermal/image_raw', self.on_thermal, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/color/image_raw', self.on_rgb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/thermal/camera_info',
                                 lambda m: setattr(self, 'K_t', np.array(m.k).reshape(3, 3)), 5)
        self.create_subscription(CameraInfo, '/camera/color/camera_info',
                                 lambda m: setattr(self, 'K_c', np.array(m.k).reshape(3, 3)), 5)
        self.pub = self.create_publisher(Detection3DArray, '/perception/detections', 10)
        self.pub_snap = self.create_publisher(CompressedImage, '/perception/snapshot', 2)
        # OpenCV 4.6 (the kit's ML kit) has the older ArUco API; newer builds have ArucoDetector.
        self._dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
        # OpenCV 4.6: DetectorParameters() builds an uninitialised object and crashes (SIGSEGV); use _create().
        self._params = (cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create')
                        else cv2.aruco.DetectorParameters())
        self.aruco = cv2.aruco.ArucoDetector(self._dict, self._params) if hasattr(cv2.aruco, 'ArucoDetector') else None
        self.create_timer(1.0 / self.rate_hz, self.process)
        self.get_logger().info(f'perception ready (model {"loaded" if self.model else "missing: size rule"})')

    # ------------------------------------------------------------ sensors
    def on_thermal(self, msg):
        raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        self.thermal = raw.astype(np.float32) * 0.01
        self.stamp = msg.header.stamp

    def on_rgb(self, msg):
        self.rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')

    def on_depth(self, msg):
        self.depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

    # ------------------------------------------------------------ geometry
    def cam_to_map(self, p_cam, stamp):
        """Point in the colour optical frame -> map frame, using TF at the image's time stamp."""
        try:
            t = self.tf.lookup_transform('map', self.frame_c, Time.from_msg(stamp),
                                         timeout=Duration(seconds=0.2)).transform
        except Exception:
            try:
                t = self.tf.lookup_transform('map', self.frame_c, Time(), timeout=Duration(seconds=0.05)).transform
            except Exception:
                return None
        R = quat_to_mat(t.rotation)
        p = R @ np.asarray(p_cam, float) + np.array([t.translation.x, t.translation.y, t.translation.z])
        return float(p[0]), float(p[1])

    def pixel_range_to_cam(self, u, v, d):
        fx, fy = self.K_c[0, 0], self.K_c[1, 1]
        cx, cy = self.K_c[0, 2], self.K_c[1, 2]
        return np.array([(u - cx) / fx * d, (v - cy) / fy * d, d])

    def depth_at(self, u, v, win=4):
        h, w = self.depth.shape
        u0, u1 = max(0, int(u) - win), min(w, int(u) + win + 1)
        v0, v1 = max(0, int(v) - win), min(h, int(v) + win + 1)
        vals = self.depth[v0:v1, u0:u1]
        vals = vals[np.isfinite(vals) & (vals > 0.3) & (vals < 12.0)]
        return float(np.median(vals)) if vals.size else None

    # ------------------------------------------------------------ detection
    def process(self):
        if self.thermal is None or self.rgb is None or self.depth is None or self.K_t is None or self.K_c is None:
            return
        stamp = self.stamp
        out = []
        out += self.fires_and_people(stamp)
        out += self.markers(stamp)
        msg = Detection3DArray()
        msg.header.frame_id = 'map'
        msg.header.stamp = stamp
        for class_id, (x, y), score in out:
            d = Detection3D()
            d.header = msg.header
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = class_id
            h.hypothesis.score = float(score)
            h.pose.pose.position.x, h.pose.pose.position.y, h.pose.pose.position.z = float(x), float(y), 0.0
            d.results.append(h)
            d.bbox.center = h.pose.pose
            msg.detections.append(d)
        self.pub.publish(msg)
        ok, jpg = cv2.imencode('.jpg', cv2.cvtColor(self.rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            snap = CompressedImage()
            snap.header = msg.header
            snap.format, snap.data = 'jpeg', jpg.tobytes()
            self.pub_snap.publish(snap)

    def fires_and_people(self, stamp):
        out = []
        T = self.thermal
        Hc, Wc = self.rgb.shape[:2]
        Ht, Wt = T.shape
        fx_t, cx_t = self.K_t[0, 0], self.K_t[0, 2]
        fx_c, cx_c = self.K_c[0, 0], self.K_c[0, 2]
        cy_c = self.K_c[1, 2]
        fire = (T >= 620.0).astype(np.uint8)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(fire, connectivity=8)
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < 40:
                continue
            uc = thermal_to_colour_col(x + w / 2, cx_t, fx_t, cx_c, fx_c)
            d = self.depth_at(uc, cy_c)
            if d is None:
                continue
            p = self.cam_to_map(self.pixel_range_to_cam(uc, cy_c, d), stamp)
            if p is not None:
                out.append(('fire', p, 0.9))
        warm = ((T > 300.5) & (T < 600.0) & (fire == 0)).astype(np.uint8)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(warm, connectivity=8)
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < 25:
                continue
            ul = thermal_to_colour_col(x, cx_t, fx_t, cx_c, fx_c)
            ur = thermal_to_colour_col(x + w, cx_t, fx_t, cx_c, fx_c)
            rx0, rx1 = int(max(0, min(ul, ur))), int(min(Wc, max(ul, ur)))
            rw = max(1, rx1 - rx0)
            ry = int(max(0, cy_c - (fx_c * h / fx_t) / 2))
            rh = max(1, int(fx_c * h / fx_t))
            ry1 = min(Hc, ry + rh)
            box_r = (rx0, ry, max(1, min(rw, Wc - rx0)), max(1, ry1 - ry))
            sub = lab[y:y + h, x:x + w] == i
            feats, d = blob_features(T, self.rgb, self.depth, sub, (x, y, w, h), box_r, fx_c, fx_t)
            if feats is None:
                continue
            p_person = self.model.proba(feats) if self.model else size_rule(feats)
            self.get_logger().info(
                f'blob area={area} depth={d:.1f} feats={np.round(feats, 2).tolist()} p={p_person:.2f}',
                throttle_duration_sec=1.0)
            if p_person < self.min_p:
                continue
            uc = rx0 + box_r[2] / 2
            p = self.cam_to_map(self.pixel_range_to_cam(uc, box_r[1] + box_r[3] / 2, d + 0.25), stamp)
            if p is not None:
                out.append(('survivor', p, p_person))
        return out

    def markers(self, stamp):
        out = []
        gray = cv2.cvtColor(self.rgb, cv2.COLOR_RGB2GRAY)
        if self.aruco is not None:
            corners, ids, _ = self.aruco.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._dict, parameters=self._params)
        if ids is None:
            return out
        fx = self.K_c[0, 0]
        for c, mid in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2)
            width_px = float(np.linalg.norm(pts - np.roll(pts, -1, axis=0), axis=1).mean())
            rng_m = fx * TAG_SIZE_M / width_px
            if rng_m > 8.0:
                continue
            u, v = pts[:, 0].mean(), pts[:, 1].mean()
            fy = self.K_c[1, 1]
            xn, yn = (u - self.K_c[0, 2]) / fx, (v - self.K_c[1, 2]) / fy
            p_cam = rng_m * np.array([xn, yn, 1.0]) / math.sqrt(1 + xn * xn + yn * yn)
            p = self.cam_to_map(p_cam, stamp)
            if p is not None:
                out.append((f'marker:{int(mid)}', p, 1.0))
        return out


def main():
    rclpy.init()
    node = Perception()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
