# Environment report

Recorded 2026-12-13 on the development host. Commands and raw outputs are
reproducible with the snippets below.

## Host (development client)

| Item | Value | Source |
|---|---|---|
| OS | macOS 27.2.1 (build 26B131), Darwin 27.2.0 | `sw_vers`, `uname -a` |
| CPU | Apple M3, 8 cores, `arm64` | `sysctl machdep.cpu.brand_string hw.ncpu`, `uname -m` |
| RAM | 8 GB unified memory (the spec assumed 16 GB) | `sysctl hw.memsize` |
| Native ROS / colcon | not installed (`ros2`, `colcon` not on PATH) | `which ros2 colcon` |
| Container runtime | OrbStack 29.8.2, aarch64 VM, 8 CPUs, ~4 GB RAM | `docker info` |
| Free disk | ~29 GB | `df -h ~` |

## Decision

Native ROS 2 on macOS is not a supported Tier-1 target, so per spec Section 3.2
the simulation runs in an **arm64 Ubuntu 24.04 container** (`docker/Dockerfile`)
on the Mac. No remote host is needed: CPU-only headless rendering
(Mesa llvmpipe, `gz sim -s --headless-rendering`) produces camera and GPU-lidar
data at usable rates.

## Selected stack (inside `resq:jazzy`)

| Item | Value |
|---|---|
| Base image | `ros:jazzy-ros-base` (Ubuntu 24.04 noble, arm64) |
| ROS distribution | ROS 2 Jazzy |
| Gazebo | Gazebo Harmonic, gz-sim 8.15.0 (via `ros-jazzy-ros-gz`) |
| RMW | `rmw_fastrtps_cpp` |
| Navigation | Nav2 (Jazzy) with Regulated Pure Pursuit controller, NavFn planner |
| SLAM | SLAM Toolbox online async (Jazzy) |
| Python | 3.12.3; numpy 1.26.4, OpenCV 4.6.0, scikit-learn 1.4.1, onnxruntime 1.22.0 |
| Rendering | CPU (llvmpipe) via EGL, no GPU passthrough |

## Measured sensor rates (headless, robot idle)

| Topic | Rate |
|---|---|
| `/clock` | ~250 Hz (4 ms step, real-time factor ~1.0) |
| `/scan` | 10.0 Hz |
| `/odom` | ~28 Hz |
| `/camera/image_raw`, `/camera/depth/image_raw` | ~5 Hz (sensor configured for 10 Hz, CPU-bound) |
| `/camera/camera_info` | 10 Hz |

YOLO11n ONNX person inference in the container: ~94 ms per 640x640 frame (CPU).

## Exact commands

```bash
scripts/setup_environment.sh          # build the resq:jazzy image (~6 min first time)
scripts/fetch_person_model.sh         # host: export YOLO11n -> ONNX (needs `pip install ultralytics`)
scripts/dev.sh python3 src/resq_ml_navigation/training/train_model.py   # seeded, ~3 s
scripts/build.sh                      # colcon build --symlink-install in the container
scripts/run_unit_tests.sh             # pytest for every package, in the container
scripts/launch_demo.sh                # full headless mission; artifacts in runs/<mission_id>/
```

## Discovery commands used

```bash
uname -a; uname -m; sw_vers
sysctl -n hw.memsize hw.ncpu machdep.cpu.brand_string
which ros2 colcon python3 docker; python3 --version
docker info --format '{{.ServerVersion}} {{.OperatingSystem}} {{.Architecture}} cpus={{.NCPU}} mem={{.MemTotal}}'
scripts/dev.sh bash -c 'gz sim --versions; python3 -c "import sklearn, cv2, onnxruntime; ..."'
scripts/dev.sh bash -c 'for t in /scan /odom /camera/image_raw; do ros2 topic hz $t; done'
```
