"""Team code must never import the simulator: that is what keeps ground truth out of the team's decisions."""
import ast
import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[1]


def test_team_package_does_not_import_sim():
    offenders = []
    for path in (ROOT / "team").glob("*.py"):
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom) and node.module and node.module.split(".")[0] == "sim":
                offenders.append((path.name, node.module))
            if isinstance(node, ast.ImportFrom) and node.level == 2:
                offenders.append((path.name, "parent import"))
            if isinstance(node, ast.Import):
                offenders += [(path.name, a.name) for a in node.names if a.name.split(".")[0] == "sim"]
    assert offenders == []


def test_no_pickle_formats_in_models():
    assert not any(p.suffix in {".pkl", ".joblib", ".pt", ".pickle"} for p in (ROOT / "models").glob("*"))
