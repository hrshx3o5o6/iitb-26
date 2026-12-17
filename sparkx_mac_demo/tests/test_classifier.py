import numpy as np

from team.classifier import LogisticModel, fit, load_model_or_none


def test_fit_separates_separable_data_and_roundtrips(tmp_path):
    rng = np.random.default_rng(0)
    X = np.vstack([rng.normal(-2, 0.5, (80, 3)), rng.normal(2, 0.5, (80, 3))])
    y = np.array([0] * 80 + [1] * 80)
    m = fit(X, y, ["a", "b", "c"])
    assert ((m.predict_proba(X) >= 0.5).astype(int) == y).mean() > 0.99
    path = tmp_path / "m.json"
    m.save(path)
    m2 = load_model_or_none(path, ["a", "b", "c"])
    assert m2 is not None
    assert np.allclose(m.predict_proba(X), m2.predict_proba(X))


def test_missing_or_mismatched_model_falls_back_to_none(tmp_path):
    assert load_model_or_none(tmp_path / "nope.json", ["a"]) is None
    m = LogisticModel([0.0], [1.0], [1.0], 0.0, ["a"])
    m.save(tmp_path / "m.json")
    assert load_model_or_none(tmp_path / "m.json", ["x"]) is None
