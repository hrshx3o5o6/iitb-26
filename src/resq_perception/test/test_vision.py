import cv2
import numpy as np

from resq_perception.vision import (Detection2D, back_project, decode_yolo, detect_color_landmarks,
                                    hsv_classes_from_params, robust_depth, suppress_inside_people, yolo_input)


def scene():
    img = np.full((240, 320, 3), 200, dtype=np.uint8)
    cv2.rectangle(img, (40, 60), (90, 180), (20, 20, 220), -1)     # red, tall (tank-like)
    cv2.rectangle(img, (180, 120), (290, 180), (200, 60, 20), -1)  # blue, wide (container)
    return img


def test_detects_red_and_blue_with_bboxes():
    dets = {d.label: d for d in detect_color_landmarks(scene())}
    assert set(dets) == {"RED_TANK", "BLUE_CONTAINER"}
    x, y, w, h = dets["RED_TANK"].bbox
    assert abs(x - 40) <= 2 and abs(w - 51) <= 3 and abs(h - 121) <= 3
    assert 0 < dets["RED_TANK"].confidence <= 1


def test_red_hue_wraparound():
    img = np.full((240, 320, 3), 200, dtype=np.uint8)
    hsv_red_high = np.uint8([[[176, 230, 200]]])
    bgr = cv2.cvtColor(hsv_red_high, cv2.COLOR_HSV2BGR)[0, 0].tolist()
    cv2.rectangle(img, (40, 60), (90, 180), bgr, -1)
    assert [d.label for d in detect_color_landmarks(img)] == ["RED_TANK"]


def test_small_or_wrong_shape_rejected():
    img = np.full((240, 320, 3), 200, dtype=np.uint8)
    cv2.rectangle(img, (10, 10), (20, 20), (20, 20, 220), -1)     # too small
    cv2.rectangle(img, (40, 100), (300, 120), (20, 20, 220), -1)  # red stripe, too wide for a tank
    assert detect_color_landmarks(img) == []


def test_params_roundtrip():
    classes = hsv_classes_from_params({"RED_TANK": {"ranges": [[0, 120, 70, 10, 255, 255]], "min_area_px": 50}})
    assert classes[0].ranges[0] == ((0, 120, 70), (10, 255, 255))
    assert classes[0].min_area_px == 50


def test_robust_depth_rejects_outliers_and_invalid():
    d = np.full((100, 100), 3.0, dtype=np.float32)
    d[40:60, 40:60] = 2.0
    d[45, 45] = np.nan
    d[50, 50] = 0.0
    d[52, 52] = 50.0
    depth, spread = robust_depth(d, (30, 30, 40, 40))
    assert abs(depth - 2.0) < 1e-6 and spread < 0.01
    assert robust_depth(np.full((100, 100), np.inf, np.float32), (0, 0, 50, 50)) is None


def test_back_project_optical_frame():
    K = [500.0, 0, 320.0, 0, 500.0, 240.0, 0, 0, 1]
    assert back_project(320, 240, 2.0, K) == (0.0, 0.0, 2.0)
    x, y, z = back_project(420, 140, 2.0, K)
    assert (x, y, z) == (0.4, -0.4, 2.0)  # right of centre is +x, above centre is -y


def test_decode_yolo_maps_back_to_image_and_nms():
    img = np.zeros((240, 320, 3), np.uint8)
    blob, scale, pad = yolo_input(img, 640)
    assert blob.shape == (1, 3, 640, 640) and scale == 2.0 and pad == (0, 80)
    out = np.zeros((1, 84, 3), np.float32)
    # two overlapping person boxes (in letterboxed coords) and one low-score box
    out[0, :4, 0] = [320, 320, 100, 200]
    out[0, 4, 0] = 0.9
    out[0, :4, 1] = [322, 322, 100, 200]
    out[0, 4, 1] = 0.8
    out[0, :4, 2] = [100, 200, 50, 50]
    out[0, 4, 2] = 0.1
    dets = decode_yolo(out, scale, pad, (320, 240), conf_threshold=0.45)
    assert len(dets) == 1
    x, y, w, h = dets[0].bbox
    assert (x, y, w, h) == (135, 70, 50, 100)
    assert dets[0].label == "PERSON" and abs(dets[0].confidence - 0.9) < 1e-6


def test_colour_blob_inside_person_box_is_suppressed():
    person = Detection2D("PERSON", 0.9, (100, 50, 80, 200))
    shirt = Detection2D("BLUE_CONTAINER", 0.6, (115, 90, 50, 60))
    tank = Detection2D("RED_TANK", 0.98, (10, 60, 50, 120))
    edge = Detection2D("RED_TANK", 0.9, (160, 60, 80, 80))  # only a quarter inside the person box
    assert suppress_inside_people([shirt, tank, edge], [person]) == [tank, edge]
    assert suppress_inside_people([shirt], []) == [shirt]


def test_depth_uses_near_surface_when_background_shows_between_legs():
    d = np.full((100, 100), 4.0, np.float32)   # wall
    d[:, 30:45] = 1.0                           # left leg
    d[:, 55:70] = 1.05                          # right leg
    depth, spread = robust_depth(d, (25, 25, 50, 50))
    assert abs(depth - 1.0) < 0.06 and spread < 0.1


def test_depth_rejects_box_that_is_mostly_background():
    d = np.full((100, 100), 5.0, np.float32)
    d[:, 37:42] = 2.0  # person edge covering 20% of the sampled centre, wall 3 m behind
    assert robust_depth(d, (25, 25, 50, 50)) is None
