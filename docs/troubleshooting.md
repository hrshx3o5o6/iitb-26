# Troubleshooting

Every entry below was hit during development.

| Symptom | Cause | Fix |
|---|---|---|
| `libexec directory '/ws/install/<pkg>/lib/<pkg>' does not exist` | ament_python package without `setup.cfg`, so console scripts land in `bin/` | Each Python package has `setup.cfg` with `script_dir=$base/lib/<pkg>`. Rebuild with `rm -rf build install log && scripts/build.sh` |
| `SyntaxError: unexpected character after line continuation` importing a `resq_*` package | Scaffold `__init__.py` files contained a literal `\n` | Fixed (files are empty) |
| Mission immediately says `EXPLORATION_COMPLETE` | Goals sent before Nav2 lifecycle nodes were active were rejected and blacklisted | Mission waits for `/lifecycle_manager_navigation/is_active`; the explorer ignores blacklisted frontiers when deciding completion |
| First approach goal "fails" in ~20 ms, bt_navigator logs "Client requested to cancel" | Explorer cancelled its goal while the mission's goal was preempting it, and the cancel hit the mission goal | Explorer drops its goal handle without cancelling when paused |
| Survivor never verified at the approach pose | At 0.75 m the 0.36 m-high camera only sees legs, so YOLO doesn't fire | A close person detection (camera within 2.5 m) at most 10 s old on arrival counts (`last_close_seen`, `person_evidence_max_age_sec`); far detections no longer do. If a real survivor is refused, the `VERIFY_FAILED` detail shows the age and the contrary count |
| People and landmarks recorded up to 1.2 m off; "phantom" duplicate tanks; corridor blocked by ghost obstacles; planner fails everywhere | Cylinder wheel collisions touched the ground at their inner rims (effective track 0.30 m vs the 0.34 m DiffDrive assumes), so odometry under-reported every rotation by ~13% and SLAM drifted | Wheels use sphere collisions. Check with `scripts/odom_slip_test.py` on a sim-only launch (odometry vs Gazebo ground truth; diagnostic only) |
| Map jumps ~0.7 m mid-mission after SLAM `Ceres` solver messages | Loop closure in the featureless corridor on an already-drifted map | `do_loop_closing: false` (`derive_params.py`); scan matching on correct odometry stays consistent for a 15-min mission |
| Clue marked UNRESOLVED although the survivor was 2 m from the landmark | Viewpoints were in the corridor; the survivor was behind a wall in an unmapped room | After the viewpoints, the mission explores frontiers inside the clue region (`clue_focus_margin_m`, `clue_focus_timeout_sec`) |
| Perception logs `frame skipped: robot yaw rate unknown` constantly; survivors not re-detected at the approach pose | `TransformListener(buffer, self, spin_thread=True)` on a node that is also `rclpy.spin()`-ed: a node belongs to one executor, so /tf was only served by the thread blocked in `lookup_transform(timeout)`, and the wait could never succeed (25% of frames had TF) | The listener runs on its own node (`perception_tf_listener`): 96% of frames get TF at the image stamp |
| A node's service never replies (caller times out) | An `async def` service callback awaiting a client or timer in the node's default callback group: the callback holds the group, so the reply can't be processed | Put the client and its timer in their own `MutuallyExclusiveCallbackGroup` (adapter, resolver) |
| Mission stuck on `waiting for: nav2_active` although Nav2 logged `Managed nodes are active` | The first `is_active` reply was lost after discovery and the poll never re-asked | The poll re-sends after 3 s without a reply |
| `ParameterAlreadyDeclaredException` at node start | Same parameter declared twice | Declare once and reuse the value |
| `TF camera_optical_frame->map at image stamp failed: extrapolation into the future` (occasional WARN) | Image stamp slightly newer than the latest `map→odom` | Expected under load; the detection is discarded, never guessed. Raise `perception.tf_timeout_sec` if frequent |
| SLAM `Message Filter dropping message ... queue is full` | CPU contention in the 4 GB container | Harmless at low rates. Close other containers or give OrbStack more memory |
| `gz sdf -k` reports `Unable to find uri[https://fuel...]` | The offline checker doesn't fetch Fuel models | Ignore. `gz sim` downloads them into `.cache/gz` (mounted by `scripts/dev.sh`) |
| Perception logs `person model missing ... DISABLED` | `yolo11n.onnx` not exported | `scripts/fetch_person_model.sh` (host, needs `pip install ultralytics`) |
| `traversability_rf.joblib` missing | Model artifact is gitignored | `scripts/dev.sh python3 src/resq_ml_navigation/training/train_model.py` (seeded, ~3 s; `launch_demo.sh` does this automatically) |
| Memory node: `already has a mission record; refusing to reuse stale data` | Same `mission_id` launched twice | Use a new mission id or delete `runs/<id>` |
| Leftover container after Ctrl-C | Named container still running | `docker rm -f resq_demo` |
| Leftover container after the mission ends | The stack keeps running after `MISSION_COMPLETE` (Gazebo alone uses about one core) | `docker stop resq_demo` once the summary is written |
| `Timed out while waiting for action server to acknowledge goal request`, then `RETURN failed` and `SAFE_STOP: cannot reach base` | CPU contention: Nav2's planner/controller did not acknowledge a goal in time (demo_012-014: load average 11-19 on 8 cores; the baseline demo_014 without rosbridge or a browser also had them) | `default_server_timeout` is 100 ms (was Nav2's 20 ms); keep other heavy work off the machine during a run |
| Live tab: `no connection to ws://localhost:9090; retrying` | Stack started without the bridge, or still starting | `scripts/launch_demo.sh <id> rosbridge:=true`; the port is published on 127.0.0.1 only |

## Useful commands

```bash
docker exec -it resq_demo bash                                 # shell into a running mission
ros2 topic echo /resq/mission_state                             # current FSM state
ros2 topic echo /resq/events                                    # structured mission events
ros2 service call /resq/memory/query resq_interfaces/srv/GetSemanticMemory "{entity_kind: ALL}"
ros2 run tf2_tools view_frames                                   # TF tree PDF
```
