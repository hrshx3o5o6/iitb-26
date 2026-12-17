"""Build the labelled dataset from simulated frames, train the person classifier, and evaluate it.

Ground truth is used here, offline, to label training data. It is never used at run time, which is the same
rule the competition applies to ground-truth topics (RULES.md section 5).

    python3 train_classifier.py            # writes models/person_logreg.json, models/metrics.json, data/candidates.csv
"""
import argparse
import csv
import json
import os

import numpy as np

from sim.geometry import point_rect_distance
from sim.sensors import camera_frame
from sim.world import generate
from team.classifier import fit
from team.features import FEATURE_NAMES, THERMAL_ONLY
from team.interfaces import Pose
from team.perception import Perception

HERE = os.path.dirname(os.path.abspath(__file__))
TRAIN_SEEDS = range(1000, 1030)
VAL_SEEDS = range(2000, 2010)
VIEWS_PER_ENTITY = 4
LABEL_RADIUS_M = 1.5


def _viewpoint(rng, world, ex, ey):
    for _ in range(200):
        d = rng.uniform(4.0, 10.0)
        phi = rng.uniform(0, 2 * np.pi)
        vx, vy = ex + d * np.cos(phi), ey + d * np.sin(phi)
        if abs(vx) > 27 or abs(vy) > 27:
            continue
        if min(point_rect_distance(vx, vy, r) for r in world.rects) < 0.8:
            continue
        th = np.arctan2(ey - vy, ex - vx) + rng.uniform(-0.25, 0.25)
        return vx, vy, th
    return None


def collect(seeds, rng_seed):
    rng = np.random.default_rng(rng_seed)
    rows = []
    for seed in seeds:
        world = generate(seed, smoky=True)
        entities = [(p.x, p.y, p.kind, p.posture) for p in world.people]
        entities += [(d.x, d.y, d.kind, d.kind) for d in world.decoys]
        for ex, ey, kind, _ in entities:
            for _ in range(VIEWS_PER_ENTITY):
                vp = _viewpoint(rng, world, ex, ey)
                if vp is None:
                    continue
                vx, vy, th = vp
                frame = camera_frame(world, vx, vy, th, rng, 0.0)
                perc = Perception(model=None)          # collect the candidate features only
                perc.process(frame, Pose(vx, vy, th))
                for c in perc.candidates:
                    # label each warm blob by the entity it sits on (nearest within 1.5 m)
                    best, best_d = None, LABEL_RADIUS_M
                    for qx, qy, qkind, _ in entities:
                        dd = np.hypot(c["x"] - qx, c["y"] - qy)
                        if dd < best_d:
                            best, best_d = qkind, dd
                    label = 1 if best == "survivor" else 0
                    rows.append((seed, label, best or "background", *c["features"]))
    return rows


def _metrics(y, p):
    pred = (p >= 0.5).astype(int)
    tp = int(((pred == 1) & (y == 1)).sum())
    tn = int(((pred == 0) & (y == 0)).sum())
    fp = int(((pred == 1) & (y == 0)).sum())
    fn = int(((pred == 0) & (y == 1)).sum())
    return {
        "n": int(len(y)), "accuracy": round((tp + tn) / max(len(y), 1), 4),
        "precision": round(tp / max(tp + fp, 1), 4), "recall": round(tp / max(tp + fn, 1), 4),
        "confusion": {"tp": tp, "fp": fp, "tn": tn, "fn": fn},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "models"))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    os.makedirs(os.path.join(HERE, "data"), exist_ok=True)

    train_rows = collect(TRAIN_SEEDS, 1)
    val_rows = collect(VAL_SEEDS, 2)
    X_tr = np.array([r[3:] for r in train_rows])
    y_tr = np.array([r[1] for r in train_rows])
    X_va = np.array([r[3:] for r in val_rows])
    y_va = np.array([r[1] for r in val_rows])
    print(f"train blobs {len(y_tr)} (survivor {y_tr.sum()}), validation blobs {len(y_va)} (survivor {y_va.sum()})")

    model = fit(X_tr, y_tr, FEATURE_NAMES)
    p_va = model.predict_proba(X_va)
    full = _metrics(y_va, p_va)

    thermal = fit(X_tr[:, THERMAL_ONLY], y_tr, [FEATURE_NAMES[i] for i in THERMAL_ONLY])
    p_th = thermal.predict_proba(X_va[:, THERMAL_ONLY])
    therm = _metrics(y_va, p_th)

    model.save(os.path.join(args.out, "person_logreg.json"))
    coef = dict(zip(FEATURE_NAMES, [round(float(w), 3) for w in model.w]))
    metrics = {
        "model": "logistic regression, class-balanced, standardised inputs, L2 1e-3",
        "features": FEATURE_NAMES,
        "train_worlds": list(TRAIN_SEEDS), "validation_worlds": list(VAL_SEEDS),
        "train_blobs": int(len(y_tr)), "validation_blobs": int(len(y_va)),
        "validation_full_model": full,
        "validation_thermal_only_model": therm,
        "standardised_weights": coef,
        "note": "labels come from simulator ground truth (offline only). Validation worlds are unseen seeds.",
    }
    with open(os.path.join(args.out, "metrics.json"), "w") as f:
        json.dump(metrics, f, indent=2)
    with open(os.path.join(HERE, "data", "candidates.csv"), "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["seed", "label", "truth", *FEATURE_NAMES])
        for r in train_rows + val_rows:
            wr.writerow(list(r))
    print("full model     ", full)
    print("thermal only   ", therm)
    print("saved", os.path.join(args.out, "person_logreg.json"))


if __name__ == "__main__":
    main()
