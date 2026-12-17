"""Frames -> map-frame detections. Team code (the demo's perception.py).

Pipeline per camera frame:
  1. fire:    thermal pixels at or above 620 K (saturated) -> fire hazard
  2. person:  warm blobs (300 K..600 K) -> per-blob features -> trained classifier -> survivor if p >= 0.5
  3. marker:  ArUco DICT_4X4_100 on the colour image -> marker id, range from the tag's apparent width
Positions come from the pixel column (bearing) and the depth image (range), then the rover pose.
"""
import logging

import cv2
import numpy as np

from .features import blob_features, label_components
from .interfaces import Detection
from .params import PARAMS

log = logging.getLogger("team.perception")
_ARUCO = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100),
                                 cv2.aruco.DetectorParameters())


def _rule_fallback(features):
    """Used only when the trained model is missing: thermal size rule, logged as such."""
    h, w = features[3], features[2]
    return 1.0 if (0.9 <= h <= 2.0 and 0.3 <= w <= 1.0) else 0.0


class Perception:
    def __init__(self, model=None):
        self.model = model
        self.candidates = []           # every warm blob seen, with its score, for the run log

    def _to_map(self, pose, col, cols_w, depth, focal):
        rel = np.arctan((cols_w - col) / focal)      # positive = left of the optical axis
        ang = pose.th + rel
        return pose.x + depth * np.cos(ang), pose.y + depth * np.sin(ang)

    def process(self, frame, pose):
        out = []
        H, W = frame.thermal_k.shape
        cW = (W - 1) / 2
        F = frame.focal_px
        T = frame.thermal_k

        fire_mask = T >= PARAMS["thermal_fire_min_k"]
        n, labels, stats = label_components(fire_mask)
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < PARAMS["fire_min_px"]:
                continue
            sub = labels[y:y + h, x:x + w] == i
            res = blob_features(T, frame.rgb, frame.depth_m, sub, (x, y, w, h), F)
            if res is None:
                continue
            d = res[1]
            fx, fy = self._to_map(pose, x + w / 2, cW, d, F)
            out.append(Detection("fire", float(fx), float(fy), 0.9, "thermal", {"px": int(area)}))

        warm = (T > PARAMS["thermal_person_min_k"]) & (T < 600.0) & ~fire_mask
        n, labels, stats = label_components(warm)
        model = self.model
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < PARAMS["blob_min_px"]:
                continue
            sub = labels[y:y + h, x:x + w] == i
            res = blob_features(T, frame.rgb, frame.depth_m, sub, (x, y, w, h), F)
            if res is None:
                continue
            feats, d = res
            if model is not None:
                p = float(model.predict_proba(feats)[0])
                source = "thermal+rgb model"
            else:
                p = _rule_fallback(feats)
                source = "thermal rule (fallback)"
            dc = d + PARAMS["body_half_depth_m"]          # depth sees the front surface; the centre is deeper
            rel = float(np.arctan((cW - (x + w / 2)) / F))
            local = (dc * float(np.cos(rel)), dc * float(np.sin(rel)))   # robot-frame offset of the centre
            px_, py_ = self._to_map(pose, x + w / 2, cW, dc, F)
            self.candidates.append({"t": frame.t, "x": px_, "y": py_, "p": p, "features": feats.tolist()})
            if p >= PARAMS["survivor_p_min"]:
                out.append(Detection("survivor", float(px_), float(py_), p, source,
                                     {"height_m": float(feats[3]), "width_m": float(feats[2]), "local": local}))
        out.extend(self._markers(frame, pose, cW, F))
        return out

    def _markers(self, frame, pose, cW, F):
        gray = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2GRAY)
        corners, ids, _ = _ARUCO.detectMarkers(gray)
        found = []
        if ids is None:
            return found
        for c, mid in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2)
            edges = np.linalg.norm(pts - np.roll(pts, -1, axis=0), axis=1)
            width_px = float(edges.mean())
            rng_m = F * PARAMS["tag_size_m"] / width_px
            if rng_m > PARAMS["aruco_max_range_m"]:
                continue
            cx = float(pts[:, 0].mean())
            mx, my = self._to_map(pose, cx, cW, rng_m, F)
            found.append(Detection("marker", float(mx), float(my), 1.0, "aruco",
                                   {"marker_id": int(mid), "range_m": rng_m}))
        return found
