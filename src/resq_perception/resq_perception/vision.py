"""ROS-free perception helpers: HSV landmark detection, depth sampling, projection, YOLO decode."""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np


@dataclass
class Detection2D:
    label: str
    confidence: float
    bbox: Tuple[int, int, int, int]  # x, y, w, h in pixels

    @property
    def center(self) -> Tuple[float, float]:
        x, y, w, h = self.bbox
        return x + w / 2.0, y + h / 2.0


@dataclass
class HsvClass:
    label: str
    ranges: Sequence[Tuple[Tuple[int, int, int], Tuple[int, int, int]]]  # list of (lower, upper)
    min_area_px: int = 400
    aspect_min: float = 0.3   # w / h
    aspect_max: float = 3.0
    min_fill: float = 0.55    # contour area / bbox area
    shape: str = ""           # CYLINDER (curved depth), BOX (flat depth if aspect < 1.3), or no check
    min_width_m: float = 0.45


# Hue ranges per colour. Min saturation for normal light (V 70-255) and for dim light (V 40-69): dark greys and
# browns have unstable hue, so the dim band asks for more saturation.
COLOR_HUES = {"RED": ((0, 10), (170, 180)), "YELLOW": ((20, 35),), "GREEN": ((45, 85),), "BLUE": ((100, 130),)}
COLOR_MIN_SAT = {"RED": 120, "YELLOW": 120, "GREEN": 120, "BLUE": 150}
DIM_MIN_SAT = 150
CURVED_MIN = 0.2
FLAT_ASPECT_MAX = 1.3


def color_ranges(color: str):
    out = []
    for h0, h1 in COLOR_HUES[color]:
        out.append(((h0, COLOR_MIN_SAT[color], 70), (h1, 255, 255)))
        out.append(((h0, DIM_MIN_SAT, 40), (h1, 255, 69)))
    return out


def _default_classes():
    classes = []
    for color in COLOR_HUES:
        classes.append(HsvClass(f"{color}_TANK", color_ranges(color), aspect_min=0.3, aspect_max=0.95,
                                shape="CYLINDER"))
        classes.append(HsvClass(f"{color}_CONTAINER", color_ranges(color), aspect_min=0.6, aspect_max=3.5,
                                shape="BOX"))
    return tuple(classes)


DEFAULT_HSV_CLASSES = _default_classes()


def _valid_depths(depth_m: np.ndarray, mask: np.ndarray) -> np.ndarray:
    v = depth_m[mask].astype(np.float64)
    return v[np.isfinite(v) & (v > 0.1) & (v < 10.0)]


def blob_curvature(depth_m: np.ndarray, blob: np.ndarray, bbox: Tuple[int, int, int, int],
                   fx: float) -> Optional[float]:
    """(mean outer-band depth - centre depth) / half-width in metres, from the blob's own pixels.

    An upright cylinder gives about 0.4 and a flat face 0. None when a band has fewer than 5 valid pixels.
    """
    x, y, w, h = bbox
    rows = slice(y + h // 4, y + (3 * h) // 4 + 1)
    meds = []
    for lo, hi in ((0.05, 0.15), (0.45, 0.55), (0.85, 0.95)):
        cols = slice(x + int(lo * w), max(x + int(lo * w) + 1, x + int(hi * w)))
        band = np.zeros(blob.shape, dtype=bool)
        band[rows, cols] = True
        v = _valid_depths(depth_m, band & blob)
        if v.size < 5:
            return None
        meds.append(float(np.median(v)))
    half_width = 0.5 * w * meds[1] / fx
    return (0.5 * (meds[0] + meds[2]) - meds[1]) / max(half_width, 1e-6)


def _accepts(cls: HsvClass, aspect: float, curvature: Optional[float]) -> bool:
    if not cls.aspect_min <= aspect <= cls.aspect_max:
        return False
    if curvature is None:
        return True  # not measurable: aspect alone decides
    if cls.shape == "CYLINDER":
        return curvature >= CURVED_MIN
    if cls.shape == "BOX" and aspect < FLAT_ASPECT_MAX:
        return curvature < CURVED_MIN
    return True


def detect_color_landmarks(bgr: np.ndarray, classes: Sequence[HsvClass] = DEFAULT_HSV_CLASSES,
                           kernel_px: int = 5, depth_m: Optional[np.ndarray] = None,
                           fx: Optional[float] = None) -> List[Detection2D]:
    """Colour blobs with a landmark label. One mask per colour, shared by its classes; a blob is labelled only
    if exactly one class accepts it. With depth and fx, blobs touching the side border or narrower than
    ``min_width_m`` are dropped and tank / container are told apart by depth shape."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_px, kernel_px))
    H, W = bgr.shape[:2]
    image_area = float(H * W)
    use_depth = depth_m is not None and fx is not None and depth_m.shape[:2] == (H, W)
    groups = {}
    for cls in classes:
        groups.setdefault(tuple(tuple(r) for r in cls.ranges), []).append(cls)
    out = []
    for ranges, group in groups.items():
        mask = np.zeros((H, W), dtype=np.uint8)
        for lo, hi in ranges:  # several ranges handle red hue wraparound and the dim band
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            x, y, w, h = cv2.boundingRect(c)
            fill = area / float(w * h)
            candidates = [k for k in group if area >= k.min_area_px and fill >= k.min_fill]
            if not candidates:
                continue
            aspect = w / float(h)
            curvature = None
            if use_depth:
                if x <= 0 or x + w >= W:
                    continue  # cut by the image side: true width unknown
                blob = np.zeros((H, W), dtype=np.uint8)
                cv2.drawContours(blob, [c], -1, 1, -1)
                z = _valid_depths(depth_m, blob.astype(bool))
                if z.size >= 10:
                    width_m = w * float(np.median(z)) / fx
                    candidates = [k for k in candidates if width_m >= k.min_width_m]
                curvature = blob_curvature(depth_m, blob.astype(bool), (x, y, w, h), fx)
            accepted = [k for k in candidates if _accepts(k, aspect, curvature)]
            if len(accepted) != 1:
                continue
            # Confidence from shape regularity and apparent size; temporal
            # aggregation in semantic memory decides whether it becomes a landmark.
            size_score = min(1.0, area / (0.02 * image_area))
            conf = float(np.clip(0.5 * fill + 0.5 * size_score, 0.0, 1.0))
            out.append(Detection2D(accepted[0].label, conf, (x, y, w, h)))
    return out


def near_people(xy: Tuple[float, float], people: Sequence[Tuple[float, float, float]], blob_range: float,
                radius_m: float = 0.4, min_count: int = 3, max_extra_range_m: float = 1.5) -> bool:
    """True if at least ``min_count`` earlier PERSON detections lie within ``radius_m`` (close-range legs).

    ``people`` are (x, y, range) with the range from which each was seen. Only detections made from at most
    ``max_extra_range_m`` further away than the blob is now count: far false persons must not hide a close landmark.
    """
    return sum(1 for p in people if math.hypot(p[0] - xy[0], p[1] - xy[1]) <= radius_m
               and p[2] <= blob_range + max_extra_range_m) >= min_count


def optical_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Map heading of the optical +z axis (forward) for a camera-optical-to-map rotation."""
    return math.atan2(2 * (qy * qz - qw * qx), 2 * (qx * qz + qw * qy))


def suppress_inside_people(landmarks: Sequence[Detection2D], people: Sequence[Detection2D],
                           max_overlap: float = 0.5) -> List[Detection2D]:
    """Drop colour blobs lying mostly inside a person box (clothing is not a landmark)."""
    def inside(a, b):
        ax, ay, aw, ah = a
        bx, by, bw, bh = b
        iw = max(0, min(ax + aw, bx + bw) - max(ax, bx))
        ih = max(0, min(ay + ah, by + bh) - max(ay, by))
        return iw * ih / float(max(1, aw * ah))
    return [d for d in landmarks if all(inside(d.bbox, p.bbox) <= max_overlap for p in people)]


def robust_depth(depth_m: np.ndarray, bbox: Tuple[int, int, int, int], inner_fraction: float = 0.5,
                 min_valid: int = 10, min_range: float = 0.1, max_range: float = 10.0,
                 band_m: float = 0.35, min_foreground_fraction: float = 0.3) -> Optional[Tuple[float, float]]:
    """Depth of the nearest surface in the bbox centre region; returns (depth, spread) or None.

    The object is in front of whatever shows through around it (wall behind a person's legs), so the
    estimate uses the near cluster: values within ``band_m`` of the 10th percentile. If that cluster is
    under ``min_foreground_fraction`` of the valid pixels, the box is mostly background (e.g. a person's
    edge against a wall) and no position is returned.
    """
    x, y, w, h = bbox
    iw, ih = max(1, int(w * inner_fraction)), max(1, int(h * inner_fraction))
    x0, y0 = x + (w - iw) // 2, y + (h - ih) // 2
    patch = depth_m[max(0, y0):y0 + ih, max(0, x0):x0 + iw].astype(np.float64).ravel()
    vals = patch[np.isfinite(patch) & (patch > min_range) & (patch < max_range)]
    if vals.size < min_valid:
        return None
    near = float(np.percentile(vals, 10))
    fg = vals[vals <= near + band_m]
    if fg.size < max(min_valid, min_foreground_fraction * vals.size):
        return None
    return float(np.median(fg)), float(np.percentile(fg, 90) - np.percentile(fg, 10))


def back_project(u: float, v: float, depth: float, K: Sequence[float]) -> Tuple[float, float, float]:
    """Pixel + depth -> point in the camera *optical* frame (z forward, x right, y down)."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    return (u - cx) * depth / fx, (v - cy) * depth / fy, depth


def letterbox(bgr: np.ndarray, size: int) -> Tuple[np.ndarray, float, Tuple[int, int]]:
    h, w = bgr.shape[:2]
    scale = min(size / h, size / w)
    nh, nw = int(round(h * scale)), int(round(w * scale))
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    top, left = (size - nh) // 2, (size - nw) // 2
    canvas[top:top + nh, left:left + nw] = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return canvas, scale, (left, top)


def yolo_input(bgr: np.ndarray, size: int) -> Tuple[np.ndarray, float, Tuple[int, int]]:
    img, scale, pad = letterbox(bgr, size)
    blob = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
    return np.ascontiguousarray(blob), scale, pad


def decode_yolo(output: np.ndarray, scale: float, pad: Tuple[int, int], image_wh: Tuple[int, int],
                conf_threshold: float, class_id: int = 0, nms_iou: float = 0.45,
                label: str = "PERSON") -> List[Detection2D]:
    """Decode a YOLOv8/11 detect head output of shape (1, 4 + n_classes, n_anchors)."""
    preds = output[0].T  # (anchors, 4 + nc)
    scores = preds[:, 4 + class_id]
    keep = scores >= conf_threshold
    if not np.any(keep):
        return []
    boxes, scores = preds[keep, :4], scores[keep]
    left, top = pad
    W, H = image_wh
    xywh = []
    for cx, cy, w, h in boxes:
        x0 = (cx - w / 2 - left) / scale
        y0 = (cy - h / 2 - top) / scale
        x0, y0 = max(0.0, x0), max(0.0, y0)
        bw, bh = min(W - x0, w / scale), min(H - y0, h / scale)
        xywh.append([int(x0), int(y0), int(bw), int(bh)])
    idx = cv2.dnn.NMSBoxes(xywh, scores.tolist(), conf_threshold, nms_iou)
    idx = np.array(idx).reshape(-1)
    return [Detection2D(label, float(scores[i]), tuple(xywh[i])) for i in idx]


class OnnxPersonDetector:
    def __init__(self, model_path: str, input_size: int = 640, conf_threshold: float = 0.45) -> None:
        import onnxruntime as ort
        self.session = ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        self.input_size = input_size
        self.conf_threshold = conf_threshold

    def detect(self, bgr: np.ndarray) -> List[Detection2D]:
        blob, scale, pad = yolo_input(bgr, self.input_size)
        out = self.session.run(None, {self.input_name: blob})[0]
        return decode_yolo(out, scale, pad, (bgr.shape[1], bgr.shape[0]), self.conf_threshold)


def hsv_classes_from_params(params: Dict[str, dict]) -> List[HsvClass]:
    classes = []
    for label, p in params.items():
        ranges = [(tuple(r[0:3]), tuple(r[3:6])) for r in p["ranges"]]
        classes.append(HsvClass(label, ranges, int(p.get("min_area_px", 400)), float(p.get("aspect_min", 0.3)),
                                float(p.get("aspect_max", 3.0)), float(p.get("min_fill", 0.55)),
                                str(p.get("shape", "")), float(p.get("min_width_m", 0.45))))
    return classes
