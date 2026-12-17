"""Level-1 model from docs/RULES.md section 6: a logistic regression stored as plain numbers in JSON.

Training uses numpy only (batch gradient descent), so the same file loads with json + numpy on the
competition kit. No pickles.
"""
import json
import logging

import numpy as np

log = logging.getLogger("team.classifier")


class LogisticModel:
    def __init__(self, mean, std, w, b, feature_names, version="logreg-v1"):
        self.mean = np.asarray(mean, dtype=np.float64)
        self.std = np.asarray(std, dtype=np.float64)
        self.w = np.asarray(w, dtype=np.float64)
        self.b = float(b)
        self.feature_names = list(feature_names)
        self.version = version
        n = len(self.feature_names)
        if not (self.mean.shape == self.std.shape == self.w.shape == (n,)):
            raise ValueError("model shapes do not match the feature list")

    def predict_proba(self, X):
        X = np.atleast_2d(np.asarray(X, dtype=np.float64))
        z = ((X - self.mean) / self.std) @ self.w + self.b
        return 1.0 / (1.0 + np.exp(-np.clip(z, -30.0, 30.0)))

    def to_dict(self):
        return {"version": self.version, "feature_names": self.feature_names, "mean": self.mean.tolist(),
                "std": self.std.tolist(), "w": self.w.tolist(), "b": self.b}

    def save(self, path):
        with open(path, "w") as f:
            json.dump(self.to_dict(), f, indent=2)

    @classmethod
    def from_dict(cls, d):
        return cls(d["mean"], d["std"], d["w"], d["b"], d["feature_names"], d.get("version", "logreg-v1"))


def load_model_or_none(path, expected_features):
    """Load the model. A missing or broken file is logged loudly and the caller falls back to rules."""
    try:
        with open(path) as f:
            m = LogisticModel.from_dict(json.load(f))
    except (OSError, ValueError, KeyError) as e:
        log.error("trained model not loaded (%s): falling back to the thermal rule", e)
        return None
    if m.feature_names != list(expected_features):
        log.error("model features %s do not match the code; using the thermal rule", m.feature_names)
        return None
    return m


def fit(X, y, feature_names, epochs=4000, lr=0.3, l2=1e-3, version="logreg-v1"):
    """Class-balanced logistic regression, batch gradient descent, standardised inputs."""
    X = np.asarray(X, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    mean, std = X.mean(axis=0), X.std(axis=0) + 1e-9
    Xs = (X - mean) / std
    n = len(y)
    n1, n0 = max(y.sum(), 1.0), max(n - y.sum(), 1.0)
    sw = np.where(y == 1, n / (2 * n1), n / (2 * n0))
    w, b = np.zeros(X.shape[1]), 0.0
    for _ in range(epochs):
        p = 1.0 / (1.0 + np.exp(-np.clip(Xs @ w + b, -30, 30)))
        g = (p - y) * sw
        w -= lr * (Xs.T @ g / n + l2 * w)
        b -= lr * g.mean()
    return LogisticModel(mean, std, w, b, feature_names, version)
