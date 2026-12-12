import json
import math
import os
import sys

import numpy as np
import pytest

from resq_ml_navigation.classifier import TraversabilityClassifier
from resq_ml_navigation.features import (ACTIONS, CLASSES, feature_names, scan_to_feature_matrix,
                                         sector_stats)
from resq_ml_navigation.sim2d import LabelConfig, LidarConfig, World, clearance, label_action, raycast

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LIDAR = LidarConfig(noise_std=0.0, dropout=0.0)


def wall_ahead(distance, half_len=5.0):
    return World(np.array([[distance, -half_len, distance + 0.1, half_len]]), np.zeros((0, 3)))


def test_sector_stats_front_wall():
    rng = np.random.default_rng(0)
    r = raycast(wall_ahead(1.0, half_len=0.5), 0, 0, 0, LIDAR, rng)
    s = sector_stats(r, LIDAR.angle_min, LIDAR.angle_increment, LIDAR.range_min, LIDAR.range_max)
    assert abs(s["front"][0] - 1.0) < 0.02
    assert s["left"][4] == 1.0  # wall never seen to the left -> all invalid


def test_invalid_and_out_of_range_counted():
    r = np.full(360, np.inf)
    r[175:185] = 0.05  # below range_min
    s = sector_stats(r, -math.pi, 2 * math.pi / 360, 0.12, 10.0)
    assert s["front"][4] == 1.0
    assert s["front"][0] == 10.0


def test_feature_matrix_shape_and_onehot():
    X = scan_to_feature_matrix(np.full(360, 3.0), -math.pi, 2 * math.pi / 360, 0.12, 10.0)
    assert X.shape == (len(ACTIONS), len(feature_names()))
    assert (X[:, -3:] == np.eye(3)).all()


def test_labels_from_geometry():
    cfg = LabelConfig()
    assert label_action(wall_ahead(0.5), 0, 0, 0, "FORWARD", cfg) == "BLOCKED"
    assert label_action(wall_ahead(1.4), 0, 0, 0, "FORWARD", cfg) == "RESTRICTED"
    assert label_action(wall_ahead(3.0), 0, 0, 0, "FORWARD", cfg) == "SAFE"
    assert clearance(wall_ahead(1.0), np.array([0.0]), np.array([0.0]))[0] == pytest.approx(1.0)


def test_rotated_scan_matches_world():
    rng = np.random.default_rng(0)
    r = raycast(wall_ahead(2.0), 0, 0, math.pi / 2, LIDAR, rng)  # robot faces +y, wall is to its right
    s = sector_stats(r, LIDAR.angle_min, LIDAR.angle_increment, LIDAR.range_min, LIDAR.range_max)
    assert abs(s["right"][0] - 2.0) < 0.05
    assert s["front"][4] == 1.0


def test_train_and_load_roundtrip(tmp_path):
    sys.path.insert(0, os.path.join(PKG, "training"))
    from train_model import train
    m = train(n_worlds=30, poses=4, out_models=str(tmp_path / "m"), out_data=str(tmp_path / "d"))
    assert 0.0 <= m["macro_f1"] <= 1.0
    clf = TraversabilityClassifier(str(tmp_path / "m" / "traversability_rf.joblib"),
                                   str(tmp_path / "m" / "feature_schema.json"))
    scores = clf.predict_scan(np.full(360, 5.0), -math.pi, 2 * math.pi / 360, 0.12, 10.0)
    assert [s.action for s in scores] == list(ACTIONS)
    assert all(s.predicted_class in CLASSES for s in scores)
    assert all(abs(sum(s.probabilities.values()) - 1.0) < 1e-6 for s in scores)


def test_schema_mismatch_rejected(tmp_path):
    p = tmp_path / "schema.json"
    p.write_text(json.dumps({"feature_schema_version": 999}))
    with pytest.raises(ValueError):
        TraversabilityClassifier("unused", str(p))
