# Architecture

```text
 Gazebo Harmonic (resq_disaster.sdf, headless CPU rendering)
   │ /scan  /camera/{image_raw,depth/image_raw,camera_info}  /odom  /tf  /clock   (ros_gz_bridge)
   ▼
 SLAM Toolbox ──/map, map→odom──► Nav2 (NavFn + Regulated Pure Pursuit, costmaps, behaviors)
   │                                   ▲ navigate_to_pose / spin
   │                                   │
 frontier_explorer ◄──/resq/traversability── traversability_classifier (RandomForest on /scan)
   │  SetBool /resq/exploration/enable           
   ▼                                                    
 mission_manager (MissionLogic FSM) ──ConfirmRescue──► rescue_adapter (LOCAL_SIMULATION) ──/resq/clues──┐
   │  ▲  ResolveClue ──► clue_resolver ──GetSemanticMemory──► semantic_memory ◄──/resq/detections── perception
   │  └──── /resq/memory/{survivors,landmarks} ◄──────────────┘      ▲  (YOLO11n ONNX + OpenCV HSV + depth + tf2)
   └── UpdateRecordStatus / save / MissionEvent ──────────────────────┘
```

## Design rules carried through the code

- **ROS-free cores, thin nodes.** Every package has a pure-Python module
  (`memory.py`, `resolver.py`, `adapter.py`, `fsm.py`, `frontier.py`, `vision.py`,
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
  - Memory owns records. `RESCUED` is set only from an adapter `RescueConfirmation`
    with a confirmation ID; the mission's status service refuses it.
  - The adapter owns confirmation and clue release (`ClueGate`).
- **Nav2 does all motion.** Exploration, approach, revisit, local search (Spin)
  and return to base are all Nav2 goals on live costmaps. The ML classifier only
  adjusts frontier utility.

## Mission flow (as implemented)

1. `INITIALIZING`: waits for Nav2, the `map→base_link` TF and the explorer, then switches to `EXPLORING`.
2. The explorer scores frontiers on the live SLAM map, applying an ML
   direction penalty, and sends Nav2 goals. Failed goals are blacklisted for 30 s.
3. Perception publishes map-frame detections, and memory associates them.
   A landmark becomes `CONFIRMED` after ≥3 observations. A survivor becomes `LOCATED` after ≥3.
4. A `LOCATED` survivor interrupts exploration. The robot goes to a
   standoff pose facing the survivor (`APPROACHING_SURVIVOR`).
5. Verification needs a camera detection newer than the start of the
   approach. Without one, the robot waits, then spins once (bounded local search).
6. `REQUESTING_RESCUE_CONFIRMATION`: the adapter checks the TF robot pose against
   the perception position. On rejection the robot moves closer, up to a bounded number of attempts.
7. On confirmation, memory sets `RESCUED`, and the adapter releases the next
   configured clue (`BESIDE RED_TANK 2.5 m`).
8. `PROCESSING_CLUE`: the resolver fetches landmark records from memory and
   returns the target, viewpoints that are free on the current global costmap,
   the landmark's `first_seen` time and its creation revision.
   `PENDING_LANDMARK` means keep exploring; `AMBIGUOUS` means keep exploring and never pick one silently.
9. `REVISITING_LANDMARK` → `SEARCHING_CLUE_REGION`: the robot navigates to each
   viewpoint and spins. A failed viewpoint is retried after clearing costmaps;
   after that it is logged as `ROUTE_BLOCKED` and the next viewpoint is tried.
10. A new survivor seen there goes through steps 4–7. If its position satisfies
    the relation, the clue is `RESOLVED`.
11. When the objectives are done, the time budget is reached (with a return buffer),
    or no frontiers remain, the robot enters `RETURNING_TO_BASE` and then `MISSION_COMPLETE`.
    It writes a summary and saves memory and the map.

## Package map

| Package | Type | Contents |
|---|---|---|
| `resq_interfaces` | ament_cmake | 7 msgs, 4 srvs |
| `resq_robot_description` | ament_cmake | `urdf/resq.urdf.xacro` |
| `resq_simulation` | ament_cmake | `worlds/generate_world.py` → `resq_disaster.sdf`, bridge, `sim.launch.py` |
| `resq_bringup` | ament_cmake | `resq_demo.launch.py`, `resq.yaml`, Nav2/SLAM params (+ derivation script), RViz |
| `resq_semantic_memory` | ament_python | `memory.py`, `memory_node.py` |
| `resq_perception` | ament_python | `vision.py`, `perception_node.py` |
| `resq_exploration` | ament_python | `frontier.py`, `explorer_node.py` |
| `resq_clue_resolver` | ament_python | `resolver.py`, `resolver_node.py` |
| `resq_rescue_adapter` | ament_python | `adapter.py`, `adapter_node.py` |
| `resq_mission_manager` | ament_python | `fsm.py`, `mission_node.py` |
| `resq_ml_navigation` | ament_python | `features.py`, `sim2d.py`, `classifier.py`, `traversability_node.py`, `training/train_model.py` |

The spec's separate `resq_visualization` node is folded into the memory node
(`/resq/markers`) and the explorer (`/resq/frontiers`). Markers are rebuilt from
records on every cycle, so they can never go stale.
