"""ROS-free perception helpers: HSV landmark detection, depth sampling, projection, YOLO decode."""
from __future__ import annotations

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


DEFAULT_HSV_CLASSES = (
    HsvClass("RED_TANK", [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (180, 255, 255))],
             aspect_min=0.3, aspect_max=1.6),
    HsvClass("BLUE_CONTAINER", [((100, 150, 50), (130, 255, 255))], aspect_min=0.6, aspect_max=3.5),
)


def detect_color_landmarks(bgr: np.ndarray, classes: Sequence[HsvClass] = DEFAULT_HSV_CLASSES,
                           kernel_px: int = 5) -> List[Detection2D]:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_px, kernel_px))
    image_area = float(bgr.shape[0] * bgr.shape[1])
    out = []
    for cls in classes:
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lo, hi in cls.ranges:  # several ranges handle red hue wraparound
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            if area < cls.min_area_px:
                continue
            x, y, w, h = cv2.boundingRect(c)
            aspect, fill = w / float(h), area / float(w * h)
            if not (cls.aspect_min <= aspect <= cls.aspect_max) or fill < cls.min_fill:
                continue
            # Confidence from shape regularity and apparent size; temporal
            # aggregation in semantic memory decides whether it becomes a landmark.
            size_score = min(1.0, area / (0.02 * image_area))
            conf = float(np.clip(0.5 * fill + 0.5 * size_score, 0.0, 1.0))
            out.append(Detection2D(cls.label, conf, (x, y, w, h)))
    return out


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
                                float(p.get("aspect_max", 3.0)), float(p.get("min_fill", 0.55))))
    return classes
