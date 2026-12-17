"""Run simulated missions end to end and write the artefacts.

    python3 run_mission.py --seed 1001                              # small, normal, day
    python3 run_mission.py --seed 1001 --size medium --difficulty hard --lighting smoky
    python3 run_mission.py --seeds 1000 1001 1002 --size small --lighting smoky   # table of worlds

Each run writes to runs/<name>/: events.log, detections.csv, summary.json, map.npz, mission.png,
public.json (what the competition publishes) and private_scenario.json (ground truth, referee only).
The team stack only receives sensor frames, lidar scans, wheel odometry, gyro rate, the public mission info
and the referee's API. Nothing else crosses over.
"""
import argparse
import json
import os
import time

import numpy as np

from sim.referee import Event, Referee
from sim.robot import Robot
from sim.sensors import camera_frame, lidar_scan
from sim.world import LIGHTING, generate
from team.classifier import load_model_or_none
from team.features import FEATURE_NAMES
from team.interfaces import Pose
from team.stack import TeamStack

HERE = os.path.dirname(os.path.abspath(__file__))
DT = 0.1
LIDAR_PERIOD = 0.2
CAMERA_PERIOD = 0.2
SNAPSHOT_PERIOD = 0.5


class TeamAPI:
    """The only door from team code to the referee. Exposes the competition's public calls, nothing else."""

    def __init__(self, referee):
        self._r = referee

    def info(self):
        return self._r.info()

    def status(self):
        return self._r.status()

    def report_survivor(self, x, y, rover_x, rover_y):
        return self._r.report_survivor(x, y, rover_x, rover_y)

    def publish_clues(self, clues):
        return self._r.publish_clues(clues)

    def submit_record(self, record):
        return self._r.submit_record(record)

    def end_mission(self, reason):
        return self._r.end_mission(reason)


def run_name(seed, size, difficulty, lighting):
    return f"seed{seed}_{size}_{difficulty}_{lighting}"


def run(seed, out_dir, model_path, size="small", difficulty="normal", lighting="smoky", observer=None):
    """Run one mission. `observer(snapshot)` is called every 0.5 s of simulated time (used by the live console)."""
    os.makedirs(out_dir, exist_ok=True)
    world = generate(seed, size=size, difficulty=difficulty, lighting=lighting)
    time_limit = world.spec.time_limit_s
    rng = np.random.default_rng(seed + 10_000)
    ref = Referee(world)
    api = TeamAPI(ref)
    robot = Robot(rng)
    model = load_model_or_none(model_path, FEATURE_NAMES)
    team = TeamStack(api, api.info(), model)

    with open(os.path.join(out_dir, "public.json"), "w") as f:
        json.dump(world.public_info(), f, indent=2)
    with open(os.path.join(out_dir, "private_scenario.json"), "w") as f:
        json.dump(world.private_scenario(), f, indent=2)

    truth_path, loc_truth, loc_odom = [], [], []
    steps = int(round(time_limit / DT))
    last_lidar = last_cam = last_snap = -1.0
    seen_team = seen_ref = 0
    last_frame = None
    started = time.time()
    for step in range(steps + 1):
        t = step * DT
        for a_t, rect in world.tick(t, robot_xy=(robot.x, robot.y)):
            ref.events.append(Event(t, "AFTERSHOCK", 0.0, f"rubble barrier at {tuple(round(v, 1) for v in rect[:2])}"))
        team.on_odometry(t, Pose(*robot.odometry()), robot.gyro_rate)   # wheels + gyro; never the true pose
        if t - last_lidar >= LIDAR_PERIOD - 1e-9:
            team.on_scan(t, lidar_scan(world, *robot.pose(), rng, t))
            loc_truth.append((t, robot.x, robot.y, robot.th))
            loc_odom.append(robot.odometry())
            last_lidar = t
        if t - last_cam >= CAMERA_PERIOD - 1e-9:
            last_frame = camera_frame(world, *robot.pose(), rng, t)
            team.on_frame(last_frame)
            last_cam = t
        if step % 5 == 0:
            truth_path.append((t, robot.x, robot.y, robot.th))
        v, w = team.step(t)
        if observer is not None and t - last_snap >= SNAPSHOT_PERIOD - 1e-9:
            new_team = team.mission.events[seen_team:]
            new_ref = ref.events[seen_ref:]
            seen_team, seen_ref = len(team.mission.events), len(ref.events)
            observer({
                "t": t, "time_limit": time_limit, "world": world, "robot": robot,
                "est": team.est, "grid": team.grid.l, "state": team.mission.state,
                "memory": team.memory, "clue_status": team.mission.clue_status, "frame": last_frame,
                "rescued_ids": set(ref.rescued),
                "truth_track": truth_path,
                "status": ref.status(), "score": ref.status()["score"], "rescued": len(ref.rescued),
                "new_events": [("TEAM", txt) for _, txt in new_team]
                              + [("REF ", f"{e.type} {e.delta:+.0f} {e.detail}") for e in new_ref],
            })
            last_snap = t
        if not ref.running:
            break
        contact = robot.step(v, w, DT, world)
        ref.tick((step + 1) * DT, robot, DT, contact)
        if not ref.running:
            break
    wall = time.time() - started

    final = ref.finalize()
    events = [(e.t, "REF ", f"{e.type} {e.delta:+.0f} {e.detail}") for e in ref.events]
    events += [(t, "TEAM", txt) for t, txt in team.mission.events]
    events.sort(key=lambda e: e[0])
    with open(os.path.join(out_dir, "events.log"), "w") as f:
        for t, src, txt in events:
            f.write(f"t={t:7.1f}s [{src}] {txt}\n")
    with open(os.path.join(out_dir, "detections.csv"), "w") as f:
        f.write("t,kind,x,y,score,source\n")
        for row in team.detections_log:
            f.write(",".join(str(v) for v in row) + "\n")
    np.savez_compressed(os.path.join(out_dir, "map.npz"), logodds=team.grid.l,
                        truth_path=np.array(truth_path), survivors=np.array(
                            [(s.x, s.y, 1 if s.id in ref.rescued else 0) for s in world.survivors()]),
                        mannequins=np.array([(p.x, p.y) for p in world.people if p.kind == "mannequin"]),
                        decoys=np.array([(d.x, d.y) for d in world.decoys]),
                        fires=np.array([(f.x, f.y, f.radius) for f in world.fires]),
                        markers=np.array([(m.id, m.x, m.y) for m in world.markers]),
                        rects=world.rects,
                        loc=np.array([(a[0], a[1], a[2], a[3], b[1], b[2], b[3])
                                      for a, b in zip(team.loc_log, loc_truth)]))
    loc = np.array([(a[1] - b[1], a[2] - b[2]) for a, b in zip(team.loc_log, loc_truth)])
    odo = np.array([(o[0] - b[1], o[1] - b[2]) for o, b in zip(loc_odom, loc_truth)])
    odo_rmse = float(np.sqrt((odo ** 2).sum(axis=1).mean())) if len(odo) else 0.0
    loc_rmse = float(np.sqrt((loc ** 2).sum(axis=1).mean())) if len(loc) else 0.0
    name = os.path.basename(os.path.normpath(out_dir))
    summary = {
        "run": name, "seed": seed, "size": size, "difficulty": difficulty, "lighting": lighting,
        "model": getattr(model, "version", "thermal rule (fallback)"),
        "localisation_rmse_m": round(loc_rmse, 3),
        "localisation_end_error_m": round(float(np.hypot(*loc[-1])), 3) if len(loc) else None,
        "odometry_only_rmse_m": round(odo_rmse, 3),
        "sim_time_s": round(ref.t, 1), "wall_time_s": round(wall, 1), "score": final,
        "clues": [{"hint": c.hint_id, "survivor": c.survivor_id, "relation": c.relation, "text": c.text}
                  for c in world.clues],
        "candidates_seen": len(team.perception.candidates),
        "detections": len(team.detections_log),
        "survivor_candidates": [{"id": r["id"], "x": round(r["x"], 2), "y": round(r["y"], 2), "n": r["n"],
                                 "status": r["status"], "rescued_as": r.get("rescued_as")}
                                for r in team.memory.survivors],
        "markers_seen": {int(k): [round(v["x"], 2), round(v["y"], 2)] for k, v in team.memory.markers.items()},
        "clue_status": team.mission.clue_status,
        "truth_survivors": [{"id": s.id, "x": s.x, "y": s.y, "rescued": s.id in ref.rescued}
                            for s in world.survivors()],
    }
    with open(os.path.join(out_dir, "summary.json"), "w") as f:
        json.dump(summary, f, indent=2, default=float)
    from report import draw_run
    draw_run(out_dir, summary)
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--seeds", type=int, nargs="*", default=None)
    ap.add_argument("--size", choices=["small", "medium", "large"], default="small")
    ap.add_argument("--difficulty", choices=["easy", "normal", "hard"], default="normal")
    ap.add_argument("--lighting", choices=list(LIGHTING), default="day")
    ap.add_argument("--smoky", action="store_true", help="shortcut for --lighting smoky")
    ap.add_argument("--model", default=os.path.join(HERE, "models", "person_logreg.json"))
    ap.add_argument("--out", default=os.path.join(HERE, "runs"))
    args = ap.parse_args()
    lighting = "smoky" if args.smoky else args.lighting
    seeds = args.seeds if args.seeds else [args.seed if args.seed is not None else 1]
    rows = []
    for seed in seeds:
        out_dir = os.path.join(args.out, run_name(seed, args.size, args.difficulty, lighting))
        s = run(seed, out_dir, args.model, args.size, args.difficulty, lighting)
        sc = s["score"]
        rows.append(sc["total"])
        print(f"seed {seed} {args.size}/{args.difficulty}/{lighting}: score {sc['total']}  "
              f"rescued {len(sc['rescued'])}/{sc['survivors_total']}  rejected {sc['rejected_reports']}  "
              f"clue bonus {sc['clue_bonus']:.0f}  {sc['finish_reason']}  "
              f"sim {s['sim_time_s']} s  wall {s['wall_time_s']} s")
    if len(rows) > 1:
        print(f"mean score over {len(rows)} worlds: {np.mean(rows):.1f}")


if __name__ == "__main__":
    main()
