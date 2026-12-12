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
scripts/run_unit_tests.sh      # 75 ROS-free unit tests, inside the container
scripts/launch_demo.sh demo    # full headless mission; trains the ML model first if missing
scripts/collect_demo_evidence.sh demo   # audit runs/demo/ from its own records
```

`scripts/dev.sh` opens a shell in the container (repo mounted at `/ws`). Gazebo
Fuel models are cached in `.cache/gz`.

## Layout

| Path | What |
|---|---|
| `docker/Dockerfile` | the arm64/amd64 Ubuntu 24.04 environment |
| `src/resq_interfaces` | domain msgs/srvs |
| `src/resq_robot_description` | URDF/xacro: diff drive, 2D LiDAR, RGB-D camera |
| `src/resq_simulation` | world generator + SDF, ros_gz bridge, sim launch |
| `src/resq_bringup` | full launch, mission YAML, Nav2/SLAM params, RViz config |
| `src/resq_semantic_memory` | records, association, atomic JSON persistence, markers, map saving |
| `src/resq_perception` | YOLO ONNX + HSV, depth, TF at image stamp |
| `src/resq_exploration` | frontier explorer |
| `src/resq_clue_resolver` | structured clue resolution |
| `src/resq_rescue_adapter` | confirmation boundary + clue gate |
| `src/resq_mission_manager` | event-driven mission FSM |
| `src/resq_ml_navigation` | LiDAR traversability RandomForest: data generation, training, runtime node |
| `docs/` | environment report, architecture, interfaces, assumptions, acceptance matrix, demo script, troubleshooting |
| `runs/` | per-mission outputs (gitignored) |

## Honesty notes

- The rescue confirmation is a **simulated local adapter**, labelled `LOCAL_SIMULATION`
  in every message. The organizer API is unknown and sits behind
  `OrganizerRescueAdapter` (`docs/interfaces.md`).
- Survivor and landmark poses in the world file are used only to build the world.
  No runtime node reads them.
- The ML model is trained offline on a 2D geometric simulator, not on Gazebo data
  (`docs/assumptions_and_limitations.md`).
