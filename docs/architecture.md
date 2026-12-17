# Architecture

```text
 Gazebo Harmonic (resq_disaster.sdf, headless CPU rendering)
   │ /scan  /camera/{image_raw,depth/image_raw,camera_info}  /odom  /tf  /clock   (ros_gz_bridge)
   ▼
 SLAM Toolbox ──/map, map→odom──► Nav2 (NavFn + Regulated Pure Pursuit, costmaps, behaviors)
   │                                   ▲ navigate_to_pose / spin
   │                                   │
 frontier_explorer ◄──/resq/traversability── traversability_classifier (RandomForest on /scan)
   │  SetBool /resq/exploration/enable      ▲ /resq/perception/views (camera poses searched for people)
   │  /resq/exploration/coverage (to mission_manager)
   ▼                                                    
 mission_manager (MissionLogic FSM) ──ConfirmRescue──► rescue_adapter (LOCAL_SIMULATION) ──/resq/clues──┐
   │  ▲  ResolveClue ──► clue_resolver ──GetSemanticMemory──► semantic_memory ◄──/resq/detections── perception
   │  └──── /resq/memory/{survivors,landmarks} ◄──────────────┘      ▲  (YOLO11n ONNX + OpenCV HSV + depth + tf2)
   └── UpdateRecordStatus / save / MissionEvent ──────────────────────┘
```

## Design rules carried through the code

- **ROS-free cores, thin nodes.** Every package has a pure-Python module
  (`memory.py`, `resolver.py`, `rooms.py`, `adapter.py`, `fsm.py`, `region.py`, `frontier.py`, `coverage.py`, `vision.py`,
  `features.py`/`sim2d.py`). These hold the domain logic and are unit-tested
  without ROS. The `*_node.py` files only translate messages and call into them.
- **Mission FSM never blocks.** `MissionLogic` consumes events (`on_survivor`,
  `on_nav_result`, `on_confirmation`, `on_clue`, `on_clue_resolution`, `tick`, …).
  It returns `Action`s (`NAVIGATE`, `SPIN`, `REQUEST_CONFIRMATION`, `RESOLVE_CLUE`,
  `SET_*_STATUS`, `EVENT`, `SAVE`, `SUMMARY`). The node executes them with async
  action/service futures. Each navigation goal carries a token, so results from
  preempted goals are ignored.
- **Single authority per fact.**
  - SLAM owns `map→odom`; DiffDrive owns `odom→base_footprint`; the URDF owns the sensor frames.
  - Perception owns detections and never decides rescue.
  - Memory owns the person evidence (`last_close_seen`, `contrary_count`); the mission only compares them with its limits.
  - Memory owns records. `RESCUED` is set only from an adapter `RescueConfirmation`
    with a confirmation ID; the mission's status service refuses it.
  - The adapter owns confirmation and clue release (`ClueGate`).
- **Camera coverage.** Perception is the authority for "a frame was searched for people from this pose"
  (`/resq/perception/views`). The explorer is the authority for "these cells have been seen": it keeps a
  world-aligned `seen` lattice, classifies the live map against it and publishes `/resq/exploration/coverage`.
  The FSM only reads that grid (`region.py`). LiDAR clearing a room is therefore not the same as having looked into it.
- **Blocked regions.** Memory owns them, including expiry (120 s), and publishes only the active ones
  (`/resq/memory/blocked_regions`). The explorer and the resolver only reorder by them (frontiers and viewpoints
  in a blocked region go last, never removed). `routes` stay an audit log.
- **Relation geometry.** The resolver is the only authority: it rasterises the region where the relation holds
  and returns it in `ResolveClue`. The FSM looks points up in it.
- **Finished exploring** means no usable frontier **and** no worthwhile unseen patch (or the time budget ended it).
- **Nav2 does all motion.** Exploration, approach, revisit, local search (Spin)
  and return to base are all Nav2 goals on live costmaps. The ML classifier only
  adjusts frontier utility.

## Mission flow (as implemented)

1. `INITIALIZING`: waits for Nav2, the `map→base_link` TF and the explorer, then switches to `EXPLORING`.
2. The explorer scores frontiers on the live SLAM map, applying an ML
   direction penalty, and sends Nav2 goals. A failed goal is blacklisted for 30 s, doubling per repeat (at most 240 s);
   a frontier that does not clear on a second arrival counts as a failure. When no frontier is left but the camera
   has not yet looked at reachable space, it plans a bounded number of view goals (`VIEW_GOAL`) and
   `EXPLORATION_COMPLETE` is raised only when neither remains. The survivor count is unknown
   (`target_rescues: 0`), so the mission does not stop after N rescues.
3. Perception publishes map-frame detections, and memory associates them.
   A landmark becomes `CONFIRMED` after ≥3 observations. A survivor becomes `LOCATED` after ≥3.
4. A `LOCATED` survivor interrupts exploration. The robot goes to a
   standoff pose facing the survivor (`APPROACHING_SURVIVOR`).
5. Verification needs a camera detection newer than the start of the
   approach. Without one, the robot waits, then spins once (bounded local search).
6. `REQUESTING_RESCUE_CONFIRMATION`: the adapter checks the TF robot pose against
   the perception position. On rejection the robot moves closer, up to a bounded number of attempts.
7. On confirmation, memory sets `RESCUED`, and the adapter releases the next
   configured clue (relation and landmark from `rescue_adapter.clues`; `NEAR`, `BESIDE`, `INSIDE`, the four compass
   relations or `BEHIND`). Exploration is marked incomplete again after every rescue.
8. `PROCESSING_CLUE`: the resolver fetches landmark records from memory and
   returns the target, viewpoints that are free on the current global costmap,
   the landmark's `first_seen` time and its creation revision.
   It also returns the region where the relation holds, with its basis, and a circle that encloses it.
   `PENDING_LANDMARK` means keep exploring; `AMBIGUOUS` means keep exploring and never pick one silently.
   A deferred clue is re-resolved when a landmark of its type appears that is not one of its known ambiguous
   candidates (also later, if the update arrived while the robot was busy); repeats for one landmark back off 5, 10, 20 ... 60 s.
9. `REVISITING_LANDMARK` → `SEARCHING_CLUE_REGION`: the robot navigates to each
   viewpoint and spins. A failed viewpoint is retried after clearing costmaps;
   after that it is logged as `ROUTE_BLOCKED` and the next viewpoint is tried. At most
   `clue_spin_viewpoints` spins run (1 in `resq.yaml`); then the explorer is focused on the clue region and
   plans views of anything in it the camera has not seen. For `INSIDE` the region is asked for again once, after a rescue and
   before the focus, because the room grows as it is mapped.
10. A new survivor seen there goes through steps 4–7. If its position lies in the returned region, the clue is
    `RESOLVED`. A survivor rescued *before* the clue arrived also closes it, but only if the camera has viewed the
    region and no unrescued person is recorded there. "Viewed" means: no usable frontier cell in the region, open area
    under 0.5 m2, and the seen area at least 60 % of everything in it that is not occupied or unreachable (unmapped
    area counts against). A survivor is credited to one clue only.
    If the search ends first, the `UNRESOLVED` reason states the camera coverage.
    Before exploration is closed, each deferred (still unresolved) clue is re-resolved once more, in case memory
    holds its landmark at a confidence the resolver rejected earlier or a resolver call timed out.
11. When no frontiers or unseen patches remain, or a known target count is met, the robot returns to base. That return is
    interruptible: a survivor or clue that appears is handled, and exploration resumes after a rescue. Only the
    time-budget return is final. Its reserve is `max(return_buffer_sec, distance_to_base / return_speed_mps)`.
    `RETURNING_TO_BASE` leads to `MISSION_COMPLETE`. The robot writes a summary (with `target_rescues` and
    `camera_coverage`) and saves memory and the map.

## Package map

| Package | Type | Contents |
|---|---|---|
| `resq_interfaces` | ament_cmake | 9 msgs, 4 srvs |
| `resq_robot_description` | ament_cmake | `urdf/resq.urdf.xacro` |
| `resq_simulation` | ament_cmake | `worlds/generate_world.py` → `resq_disaster.sdf`, bridge, `sim.launch.py` |
| `resq_bringup` | ament_cmake | `resq_demo.launch.py`, `resq.yaml`, Nav2/SLAM params (+ derivation script), RViz |
| `resq_semantic_memory` | ament_python | `memory.py`, `memory_node.py` (blocked regions, first-observer record) |
| `resq_perception` | ament_python | `vision.py` (8 colour/shape labels), `perception_node.py` |
| `resq_exploration` | ament_python | `frontier.py`, `coverage.py` (camera coverage and view planning), `explorer_node.py` |
| `resq_clue_resolver` | ament_python | `resolver.py`, `rooms.py` (room segmentation), `resolver_node.py` |
| `resq_rescue_adapter` | ament_python | `adapter.py`, `adapter_node.py` |
| `resq_mission_manager` | ament_python | `fsm.py`, `region.py` (region and coverage lookups), `mission_node.py` |
| `resq_ml_navigation` | ament_python | `features.py`, `sim2d.py`, `classifier.py`, `traversability_node.py`, `training/train_model.py` |

The spec's separate `resq_visualization` node is folded into the memory node
(`/resq/markers`) and the explorer (`/resq/frontiers`). Markers are rebuilt from
records on every cycle, so they can never go stale.
