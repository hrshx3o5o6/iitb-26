# RESQ: Autonomous Disaster-Response Robot (ROS 2 Jazzy / Gazebo Harmonic)

A simulated differential-drive robot. Starting from a rescue base in an unknown
building, it does the following:

- Explores with frontier selection on a live SLAM Toolbox map.
- Detects people (YOLO11n) and landmarks (OpenCV HSV) from an RGB-D camera.
- Stores map-frame semantic memory.
- Confirms rescues only through an explicit adapter.
- Resolves the structured clue released after a confirmed rescue, and revisits the remembered landmark through Nav2.
- Finds and confirms a second survivor, then returns to base.

The spec is [`docs/RESQ_End_to_End_Agent_Implementation_Spec.md`](docs/RESQ_End_to_End_Agent_Implementation_Spec.md).
Status and evidence for each requirement are in [`docs/acceptance_matrix.md`](docs/acceptance_matrix.md).

## Quick start (macOS or Linux with Docker)

```bash
scripts/setup_environment.sh   # build resq:jazzy (ROS 2 Jazzy, Gazebo Harmonic, Nav2, SLAM Toolbox), ~6 min
scripts/fetch_person_model.sh  # host: export YOLO11n to ONNX (pip install ultralytics); AGPL-3.0 weights, gitignored
scripts/build.sh               # colcon build inside the container
scripts/run_unit_tests.sh      # 310 ROS-free unit tests, inside the container
scripts/launch_demo.sh demo    # full headless mission; trains the ML model first if missing
scripts/collect_demo_evidence.sh demo   # audit runs/demo/ from its own records
```

`scripts/dev.sh` opens a shell in the container (repo mounted at `/ws`). Gazebo
Fuel models are cached in `.cache/gz`.

Live checks against a running stack (inside the container, e.g. `docker exec resq_demo ...` after sourcing
`/ws/install/setup.bash`):

```bash
python3 /ws/scripts/check_rescue_gating.py S-0001   # rescue gating: stored, spoofed and unknown-id requests
python3 /ws/scripts/obstacle_test.py partial|full    # spawn a box on the route, send a Nav2 goal, report replanning
python3 /ws/scripts/odom_slip_test.py                # sim-only launch: wheel odometry vs Gazebo ground truth
```

`docs/acceptance_matrix.md` lists every acceptance item with the run and log lines that show it.

## Mission replay viewer (React + TypeScript)

`viewer/` replays a finished mission on the map the robot built: the path, detections, clue region and rescues
over time, the state timeline, the event log, and checks computed from the run's own records. Hollow dashed
markers are the true positions from the world file, for comparison only; the robot never reads them.

```bash
python3 scripts/export_replay.py runs/<id>        # host, needs numpy + Pillow; writes viewer/public/runs/<id>.json
cd viewer && npm install && npm run dev           # open the printed URL, pick the run (or #<id> in the URL)
npm test                                          # viewer unit tests (vitest)
npm run build                                     # static site in viewer/dist/, works from any path
```

The committed evidence runs (`docs/evidence/`) are already exported. "Open replay.json" loads an exported file
without rebuilding. The map can be shown in 2D or 3D (drag to orbit, scroll to zoom).

**Live 3D view of a running mission:** start the stack with the WebSocket bridge, then open the viewer's Live tab and
press Connect (`ws://localhost:9090`).

```bash
scripts/launch_demo.sh <id> rosbridge:=true      # rosbridge_server on 127.0.0.1:9090 (host-local only)
```

The page draws the growing SLAM map, the robot from TF, laser returns, Nav2's plan, semantic memory (survivors,
landmarks, route) and mission events. The bridge lets clients subscribe to those topics only: publishing, service
calls and parameters are refused. Rebuild the image once (`scripts/setup_environment.sh`) to get rosbridge.

## Evaluation on generated worlds

`src/resq_simulation/worlds/random_world.py` builds seeded worlds the robot was not tuned for (2 to 5 survivors in a
corridor-and-rooms building, clues about landmarks, three lighting presets). `scripts/eval/run_batch.py` runs a
mission for each world, scores it against the world's truth file after the mission has ended, and writes a report
that keeps failed, crashed and timed-out missions. A contact sensor (checked live first) counts contacts on the chassis and wheel guards only; wheels are not sensed, so the scorer also gives a pose-based estimate.
Commands, metric definitions and limits: [`docs/evaluation.md`](docs/evaluation.md). Safety claims, each tied to the
code that backs it, and what is not measured: [`docs/safety_and_ethics.md`](docs/safety_and_ethics.md).

```bash
scripts/eval/contact_self_test.sh                                 # the contact sensor works (PASS x3)
python3 scripts/eval/run_batch.py --batch accept --seeds 1,2      # measured 11 to 15 min of wall time per mission (the runner's limit is 45 min)
```

## Layout

| Path | What |
|---|---|
| `docker/Dockerfile` | the arm64/amd64 Ubuntu 24.04 environment |
| `src/resq_interfaces` | domain msgs/srvs |
| `src/resq_robot_description` | URDF/xacro: diff drive, 2D LiDAR, RGB-D camera |
| `src/resq_simulation` | world generator + SDF, random world generator (`random_world.py`), ros_gz bridge, sim launch |
| `src/resq_bringup` | full launch, mission YAML, Nav2/SLAM params, RViz config |
| `src/resq_semantic_memory` | records, association, atomic JSON persistence, markers, map saving |
| `src/resq_perception` | YOLO ONNX + HSV, depth, TF at image stamp |
| `src/resq_exploration` | frontier explorer |
| `src/resq_clue_resolver` | structured clue resolution |
| `src/resq_rescue_adapter` | confirmation boundary + clue gate |
| `src/resq_mission_manager` | event-driven mission FSM |
| `src/resq_ml_navigation` | LiDAR traversability RandomForest: data generation, training, runtime node |
| `scripts/eval/` | batch runner, scorer and report, contact logger and self-test (evaluation only; no runtime node reads them) |
| `viewer/` | React + TypeScript mission replay viewer; data from `scripts/export_replay.py` |
| `docs/` | environment report, architecture, interfaces, assumptions, acceptance matrix, demo script, troubleshooting |
| `runs/` | per-mission outputs (gitignored) |

## Honesty notes

- The rescue confirmation is a **simulated local adapter**, labelled `LOCAL_SIMULATION`
  in every message. The organizer API is unknown and sits behind
  `OrganizerRescueAdapter` (`docs/interfaces.md`).
- Survivor and landmark poses in the world file are used only to build the world.
  No runtime node reads them.
- The generated-world results are descriptive: small n, simulator only, one person model. Failed missions are
  reported as they are (`docs/acceptance_matrix.md`, "Generated worlds"). Person detection has not been measured
  across skin tones, ages, body positions or clothing (`docs/safety_and_ethics.md`).
- The ML model is trained offline on a 2D geometric simulator, not on Gazebo data
  (`docs/assumptions_and_limitations.md`).
