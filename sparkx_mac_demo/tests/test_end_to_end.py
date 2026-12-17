"""One full mission through the real loop: sensors, team, referee, artefacts."""
import json

import run_mission


def test_mission_runs_and_rescues_survivors(tmp_path):
    model = run_mission.os.path.join(run_mission.HERE, "models", "person_logreg.json")
    s = run_mission.run(1000, str(tmp_path), model, "small", "normal", "smoky")
    assert s["score"]["finish_reason"]
    assert len(s["score"]["rescued"]) >= 3
    assert s["score"]["rejected_reports"] <= 2
    assert (tmp_path / "mission.png").exists() and (tmp_path / "events.log").exists()
    assert (tmp_path / "public.json").exists() and (tmp_path / "private_scenario.json").exists()
    summary = json.loads((tmp_path / "summary.json").read_text())
    assert summary["odometry_only_rmse_m"] >= 0


def test_public_file_hides_positions(tmp_path):
    model = run_mission.os.path.join(run_mission.HERE, "models", "person_logreg.json")
    run_mission.run(1001, str(tmp_path), model, "small", "easy", "day")
    public = json.loads((tmp_path / "public.json").read_text())
    assert "survivors" not in public and public["time_limit_s"] == 900.0
