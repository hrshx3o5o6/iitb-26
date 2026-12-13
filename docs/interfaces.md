# Interfaces

All custom definitions live in `src/resq_interfaces`. Positions in records and
detections are in the `map` frame unless stated otherwise.

## Topics

| Topic | Type | Publisher → Subscriber | Notes |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | Gazebo bridge → SLAM, Nav2, ML | `laser_frame`, 360 rays, 0.12–10 m |
| `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info` | `sensor_msgs/Image`, `CameraInfo` | bridge → perception | `camera_optical_frame` (z forward), depth `32FC1` metres |
| `/odom`, `/tf`, `/tf_static`, `/clock` | standard | bridge / robot_state_publisher | `odom → base_footprint` from DiffDrive; `map → odom` from SLAM Toolbox |
| `/resq/detections` | `SemanticDetection` | perception → memory | `position` already transformed to `map` at the image timestamp |
| `/resq/memory/survivors` | `SurvivorRecord` | memory → mission | published on every association/status change |
| `/resq/memory/landmarks` | `LandmarkRecord` | memory → mission | `TENTATIVE` until ≥3 observations and aggregate confidence ≥0.65 |
| `/resq/rescue_confirmations` | `RescueConfirmation` | adapter → memory | every decision, confirmed or not |
| `/resq/clues` | `RescueClue` | adapter → memory, mission | only after a confirmed rescue (ClueGate) |
| `/resq/traversability` | `TraversabilityScores` | ML node → explorer | per candidate action: class + P(SAFE), P(BLOCKED) |
| `/resq/exploration/focus` | `std_msgs/Float64MultiArray` (transient local) | mission → explorer | `[x, y, radius]` restricts frontiers to the clue region (clipped to the circle); `[]` clears it |
| `/resq/events` | `MissionEvent` | all RESQ nodes → memory | `header.frame_id` = publishing node name |
| `/resq/mission_state` | `std_msgs/String` | mission | current FSM state (simple status text) |
| `/resq/markers`, `/resq/frontiers` | `visualization_msgs/MarkerArray` | memory, explorer → RViz | full DELETEALL+ADD each cycle, so markers are never stale |
| `/resq/perception/debug_image` | `sensor_msgs/Image` | perception | only rendered when subscribed |

## Services and actions

| Name | Type | Server | Semantics |
|---|---|---|---|
| `/resq/memory/query` | `GetSemanticMemory` | memory | filter by kind/type/id/status/region; returns `revision` |
| `/resq/memory/update_status` | `UpdateRecordStatus` | memory | mission-driven survivor/clue status. **`RESCUED` is refused here.** |
| `/resq/memory/save` | `std_srvs/Trigger` | memory | atomic JSON + map save |
| `/resq/resolve_clue` | `ResolveClue` | resolver | status, candidate IDs, target, costmap-filtered viewpoints, memory revision, landmark first-seen time |
| `/resq/confirm_rescue` | `ConfirmRescue` | adapter | robot pose from TF; survivor position looked up in semantic memory by id (unknown id rejected; request `survivor_position` is informational only) |
| `/resq/exploration/enable` | `std_srvs/SetBool` | explorer | mission pauses/resumes exploration |
| `navigate_to_pose`, `spin` | Nav2 actions | Nav2 | all mission motion goes through Nav2; no direct `cmd_vel` |

## Status vocabularies

- Survivor: `UNVERIFIED → LOCATED → APPROACHING → AWAITING_CONFIRMATION → RESCUED`,
  plus `UNREACHABLE`, `STALE`. `RESCUED` is terminal and requires a confirmation ID.
  `UNVERIFIED → LOCATED` needs ≥3 associated camera observations.
- Landmark: `TENTATIVE`, `CONFIRMED`.
- Clue: `RELEASED`, `SEARCHING`, `PENDING_LANDMARK`, `AMBIGUOUS`, `RESOLVED`, `UNRESOLVED`.
- Clue relations: `NEAR` (radius, default 2.5 m), `BESIDE` (radius, default 1.5 m),
  `INSIDE` (room rectangles from config; `UNSUPPORTED` if none contains the landmark).
  An explicit `search_radius_m > 0` overrides the default.

## MissionEvent `event_type` vocabulary

| Source | Types |
|---|---|
| mission_manager | `STATE_TRANSITION`, `SURVIVOR_QUEUED`, `APPROACH_REPLAN`, `VERIFY_LOCAL_SEARCH`, `VERIFY_FAILED`, `RESCUE_CONFIRMED`, `RESCUE_REJECTED`, `CONFIRMATION_IGNORED`, `CLUE_RECEIVED`, `CLUE_RESOLVED_TO_LANDMARK`, `NAV_RESULT` (JSON detail), `ROUTE_BLOCKED` (JSON detail), `MISSION_SUMMARY` (JSON detail) |
| semantic_memory | `SURVIVOR_CANDIDATE`, `SURVIVOR_LOCATED`, `SURVIVOR_RESEEN` (STALE record observed again → UNVERIFIED), `SURVIVOR_STATUS`, `SURVIVOR_ASSOCIATION_AMBIGUOUS`, `LANDMARK_CONFIRMED`, `CLUE_STATUS`, `RESCUE_NOT_CONFIRMED_RECORDED`, `MEMORY_SHUTDOWN` |
| explorer | `EXPLORATION_DECISION` (frontier choice with ML notes), `EXPLORATION_COMPLETE`, `EXPLORATION_FOCUS_EXHAUSTED` (no reachable frontier left in the focus circle) |
| clue_resolver | `CLUE_RESOLUTION` |

## Rescue adapter boundary

`resq_rescue_adapter.adapter.RescueAdapter.request_confirmation(survivor_id, robot_xy, survivor_xy)`
returns `RescueConfirmation(confirmed, survivor_id, confirmation_id, reason, distance_m, adapter_name)`.

- `LocalSimulationRescueAdapter` (`adapter: local_simulation`) is a **simulated
  stand-in**, labelled `LOCAL_SIMULATION` in every message and log line, with
  confirmation IDs `LOCAL-SIM-CONF-NNNN`. It confirms if the TF robot pose is
  within `assistance_radius_m` of the perception-derived survivor position.
  It never reads Gazebo spawn poses.
- `OrganizerRescueAdapter` (`adapter: organizer`) raises `NotImplementedError`.
  The organizer API has not been published. Swapping it in means implementing
  `request_confirmation` only; the mission manager and memory are unchanged.

## Persistence (`runs/<mission_id>/`)

- `semantic_memory.json`: schema version 1. Records carry ROS-time `first_seen`/`last_seen`
  and `created_revision`/`updated_revision` (a monotonically increasing memory
  revision, used to prove a landmark predates a clue).
- `map.pgm` + `map.yaml`: map_server-compatible trinary map.
- `mission_summary.json`: written when the mission ends.

All files are written to a temporary file and moved into place with `os.replace`.
The memory node refuses to start in a run directory that already holds a mission record.
