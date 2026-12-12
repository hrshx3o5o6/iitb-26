"""Runtime wrapper around the trained traversability RandomForest."""
from __future__ import annotations

import json
from dataclasses import dataclass
from typing import List

import joblib
import numpy as np

from .features import ACTIONS, CLASSES, FEATURE_SCHEMA_VERSION, feature_names, scan_to_feature_matrix


@dataclass
class ActionScore:
    action: str
    predicted_class: str
    probabilities: dict


class TraversabilityClassifier:
    def __init__(self, model_path: str, schema_path: str) -> None:
        with open(schema_path) as fh:
            schema = json.load(fh)
        if schema["feature_schema_version"] != FEATURE_SCHEMA_VERSION:
            raise ValueError(f"model feature schema {schema['feature_schema_version']} != "
                             f"runtime {FEATURE_SCHEMA_VERSION}")
        if schema["feature_names"] != feature_names() or tuple(schema["classes"]) != CLASSES:
            raise ValueError("model feature names/classes do not match runtime extractor")
        self.schema = schema
        self.version = schema.get("model_version", "unknown")
        # joblib (pickle) is mandated by the spec; only load the artifact this repo's
        # training/train_model.py produced, never a model from an untrusted source.
        self.model = joblib.load(model_path)

    def predict_scan(self, ranges, angle_min, angle_increment, range_min, range_max) -> List[ActionScore]:
        X = scan_to_feature_matrix(ranges, angle_min, angle_increment, range_min, range_max)
        proba = self.model.predict_proba(X)
        full = np.zeros((len(ACTIONS), len(CLASSES)))
        for j, cls in enumerate(self.model.classes_):
            full[:, int(cls)] = proba[:, j]
        return [ActionScore(a, CLASSES[int(np.argmax(full[i]))],
                            {c: float(full[i, k]) for k, c in enumerate(CLASSES)})
                for i, a in enumerate(ACTIONS)]
