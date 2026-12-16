import cv2
import numpy as np

from resq_perception.vision import (Detection2D, back_project, decode_yolo, detect_color_landmarks,
                                    hsv_classes_from_params, near_people, robust_depth, suppress_inside_people,
                                    yolo_input)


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


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def test_optical_yaw_is_map_heading_of_camera_forward_axis():
    import math
    from resq_perception.vision import optical_yaw
    q = (-0.5, 0.5, -0.5, 0.5)  # optical frame of a camera looking along map +x
    assert abs(optical_yaw(*q)) < 1e-9
    rot = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))  # +90 degrees about map z
    assert abs(optical_yaw(*_qmul(rot, q)) - math.pi / 2) < 1e-9


# ---------------- landmark labels ----------------
FX = 277.0
K = [FX, 0.0, 160.0, 0.0, FX, 120.0, 0.0, 0.0, 1.0]
HUES = {"RED": 0, "YELLOW": 28, "GREEN": 60, "BLUE": 115}


def bgr_of(color, sat=230, val=200):
    return cv2.cvtColor(np.uint8([[[HUES[color], sat, val]]]), cv2.COLOR_HSV2BGR)[0, 0].tolist()


def blob_scene(bgr, width_m, height_m, z, kind, x0=None, cx=160, bottom=200):
    """Grey 320x240 scene with one blob of the given size at depth z; kind CYLINDER or BOX gives the depth shape."""
    img = np.full((240, 320, 3), 200, dtype=np.uint8)
    depth = np.full((240, 320), 6.0, dtype=np.float32)
    w, h = int(round(width_m * FX / z)), int(round(height_m * FX / z))
    x0 = cx - w // 2 if x0 is None else x0
    y0 = bottom - h
    cv2.rectangle(img, (x0, y0), (x0 + w - 1, y0 + h - 1), bgr, -1)
    if kind == "CYLINDER":
        u = np.clip((np.arange(w) - (w - 1) / 2) / (w / 2), -0.999, 0.999)
        depth[y0:y0 + h, x0:x0 + w] = (z + (width_m / 2) * (1 - np.sqrt(1 - u ** 2)))[None, :]
    else:
        depth[y0:y0 + h, x0:x0 + w] = z
    return img, depth


def labels(img, depth=None):
    return [d.label for d in detect_color_landmarks(img, depth_m=depth, fx=FX if depth is not None else None)]


def test_all_eight_labels_from_blob_with_matching_depth():
    for color in HUES:
        img, depth = blob_scene(bgr_of(color), 0.7, 1.0, 2.0, "CYLINDER")
        assert labels(img, depth) == [f"{color}_TANK"]
        img, depth = blob_scene(bgr_of(color), 1.2, 0.7, 2.0, "BOX")
        assert labels(img, depth) == [f"{color}_CONTAINER"]
    img, _ = blob_scene(bgr_of("BLUE"), 0.7, 0.875, 2.0, "BOX")  # aspect 0.8, colour only
    assert labels(img) == []


def test_flat_half_hidden_container_is_not_a_tank_and_curved_wide_blob_has_no_label():
    img, depth = blob_scene(bgr_of("RED"), 0.7, 1.0, 2.0, "BOX")  # aspect 0.7 but flat
    assert labels(img, depth) == ["RED_CONTAINER"]
    img, depth = blob_scene(bgr_of("RED"), 1.1, 1.0, 2.0, "CYLINDER")  # aspect 1.1 but curved
    assert labels(img, depth) == []


def test_red_tank_colour_survives_dimming_but_not_darkness():
    tank = np.array([26, 24, 110], dtype=np.float64)
    for scale, expected in ((1.0, True), (0.6, True), (0.45, True), (0.25, False)):
        img = np.full((240, 320, 3), 200, dtype=np.uint8)
        cv2.rectangle(img, (120, 60), (190, 200), (tank * scale).astype(np.uint8).tolist(), -1)
        assert (labels(img) == ["RED_TANK"]) == expected, scale


def test_greys_browns_and_cloth_are_never_landmarks_at_any_brightness():
    for bgr in ((184, 191, 191), (77, 90, 102), (128, 140, 140), (60, 45, 40)):
        for scale in (1.0, 0.6, 0.45):
            img = np.full((240, 320, 3), 200, dtype=np.uint8)
            cv2.rectangle(img, (120, 60), (190, 200), (np.array(bgr) * scale).astype(np.uint8).tolist(), -1)
            assert labels(img) == [], (bgr, scale)


def test_blobs_cut_by_the_image_side_or_too_narrow_are_dropped():
    img, depth = blob_scene(bgr_of("RED"), 0.7, 1.0, 2.0, "CYLINDER", x0=0)
    assert labels(img, depth) == []
    img, depth = blob_scene(bgr_of("RED"), 0.35, 1.0, 2.0, "CYLINDER")
    assert labels(img, depth) == []


def test_near_people_needs_three_sightings():
    people = [(1.0, 1.0, 1.5), (1.1, 1.0, 1.5), (3.0, 3.0, 1.5)]
    assert not near_people((1.05, 1.0), people, 1.0)
    assert near_people((1.05, 1.0), people + [(1.0, 1.2, 1.5)], 1.0)


def test_far_person_detections_do_not_hide_a_close_landmark():
    far = [(1.0, 1.0, 4.0), (1.1, 1.0, 4.0), (1.0, 1.1, 4.0)]
    assert not near_people((1.05, 1.0), far, 2.0)       # seen from 4 m, blob now at 2 m: 4 > 2 + 1.5
    near = [(1.0, 1.0, 2.0), (1.1, 1.0, 2.0), (1.0, 1.1, 2.0)]
    assert near_people((1.05, 1.0), near, 0.8)          # real legs at 0.8 m, seen from 2 m


def test_floor_marker_is_low_and_container_is_tall_in_map_height():
    cam_h = 0.36
    depth = np.full((240, 320), 8.0, dtype=np.float32)
    v = np.arange(240)
    floor_z = np.where(v > 121, cam_h * FX / np.maximum(v - 120, 1), 8.0)  # floor plane depth per row
    marker = (slice(170, 220), slice(100, 220))  # a 1 x 1 m marker 1 to 2 m ahead
    depth[marker] = floor_z[marker[0], None]
    z, _ = robust_depth(depth, (100, 170, 120, 50))
    x, y, zc = back_project(160, 195, z, K)
    assert cam_h - y < 0.15
    depth = np.full((240, 320), 8.0, dtype=np.float32)
    depth[73:171, 100:266] = 2.0  # 0.7 m tall container at 2 m
    z, _ = robust_depth(depth, (100, 73, 166, 98))
    x, y, zc = back_project(183, 121.5, z, K)
    assert cam_h - y > 0.15
