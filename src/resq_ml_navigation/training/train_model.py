#!/usr/bin/env python3
"""Generate labelled data, train the traversability RandomForest, save model + metrics.

Run inside the ROS container so the scikit-learn version matches runtime:
    python3 src/resq_ml_navigation/training/train_model.py
"""
import argparse
import json
import os
import sys

import joblib
import numpy as np
import sklearn
from sklearn.ensemble import RandomForestClassifier
from sklearn.metrics import accuracy_score, classification_report, confusion_matrix, f1_score
from sklearn.model_selection import GroupShuffleSplit

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)

from resq_ml_navigation.features import CLASSES, FEATURE_SCHEMA_VERSION, SECTORS, feature_names  # noqa: E402
from resq_ml_navigation.sim2d import LabelConfig, LidarConfig, generate  # noqa: E402

SEED = 42


def train(n_worlds: int, poses: int, out_models: str, out_data: str) -> dict:
    lidar, labels = LidarConfig(), LabelConfig()
    X, y, groups = generate(n_worlds, poses, SEED, lidar, labels)
    os.makedirs(out_data, exist_ok=True)
    np.savez_compressed(os.path.join(out_data, "traversability_dataset.npz"), X=X, y=y, groups=groups)

    train_idx, val_idx = next(GroupShuffleSplit(n_splits=1, test_size=0.25, random_state=SEED)
                              .split(X, y, groups))
    model = RandomForestClassifier(n_estimators=120, max_depth=14, min_samples_leaf=2,
                                   class_weight="balanced", random_state=SEED, n_jobs=-1)
    model.fit(X[train_idx], y[train_idx])
    pred = model.predict(X[val_idx])
    labels_idx = list(range(len(CLASSES)))
    metrics = {
        "model_version": f"rf-v{FEATURE_SCHEMA_VERSION}-seed{SEED}",
        "split": "GroupShuffleSplit by simulated world id (no world appears in both sets)",
        "n_train": int(len(train_idx)), "n_val": int(len(val_idx)),
        "train_worlds": int(len(set(groups[train_idx]))), "val_worlds": int(len(set(groups[val_idx]))),
        "class_counts": {c: int((y == i).sum()) for i, c in enumerate(CLASSES)},
        "accuracy": float(accuracy_score(y[val_idx], pred)),
        "macro_f1": float(f1_score(y[val_idx], pred, average="macro")),
        "confusion_matrix": {"labels": list(CLASSES),
                             "matrix": confusion_matrix(y[val_idx], pred, labels=labels_idx).tolist()},
        "per_class": classification_report(y[val_idx], pred, labels=labels_idx, target_names=list(CLASSES),
                                           output_dict=True, zero_division=0),
        "feature_importances": dict(zip(feature_names(), map(float, model.feature_importances_))),
        "sklearn_version": sklearn.__version__,
    }
    schema = {
        "feature_schema_version": FEATURE_SCHEMA_VERSION,
        "model_version": metrics["model_version"],
        "feature_names": feature_names(),
        "classes": list(CLASSES),
        "sectors_deg": [list(s) for s in SECTORS],
        "lidar": vars(lidar),
        "labels": vars(labels),
        "sklearn_version": sklearn.__version__,
    }
    os.makedirs(out_models, exist_ok=True)
    joblib.dump(model, os.path.join(out_models, "traversability_rf.joblib"))
    for name, obj in (("feature_schema.json", schema), ("metrics.json", metrics)):
        with open(os.path.join(out_models, name), "w") as fh:
            json.dump(obj, fh, indent=2)
    return metrics


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worlds", type=int, default=400)
    ap.add_argument("--poses", type=int, default=12)
    ap.add_argument("--models-dir", default=os.path.join(PKG, "models"))
    ap.add_argument("--data-dir", default=os.path.join(PKG, "data"))
    args = ap.parse_args()
    m = train(args.worlds, args.poses, args.models_dir, args.data_dir)
    print(json.dumps({k: m[k] for k in ("model_version", "n_train", "n_val", "class_counts",
                                        "accuracy", "macro_f1", "confusion_matrix")}, indent=2))


if __name__ == "__main__":
    main()
