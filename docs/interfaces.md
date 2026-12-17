# Interfaces

All custom definitions live in `src/resq_interfaces`. Positions in records and
detections are in the `map` frame unless stated otherwise.

## Topics

| Topic | Type | Publisher → Subscriber | Notes |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | Gazebo bridge → SLAM, Nav2, ML | `laser_frame`, 360 rays, 0.12–10 m |
| `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info` | `sensor_msgs/Image`, `CameraInfo` | bridge → perception | `camera_optical_frame` (z forward), depth `32FC1` metres |
| `/odom`, `/tf`, `/tf_static`, `/clock` | standard | bridge / robot_state_publisher | `odom → base_footprint` from DiffDrive; `map → odom` from SLAM Toolbox |
| `/resq/detections` | `SemanticDetection` | perception → memory | `position` already transformed to `map` at the image timestamp; `observer_position` = camera position in `map` at that stamp |
| `/resq/perception/views` | `geometry_msgs/PoseStamped` | perception → explorer | camera pose (`map`, image stamp, yaw of the optical axis) of every frame that was searched for people. Nothing for skipped frames or when the person model is missing |
| `/resq/memory/survivors` | `SurvivorRecord` | memory → mission | published on every association/status change and when the contrary count changes. `last_close_seen` = newest PERSON detection made within `close_range_m` (2.5 m) of the camera (zero = never); `contrary_count` = net frames in which a landmark was seen on the record's spot without a person (cap 6). The mission asks for a rescue confirmation only with close, fresh evidence (see assumptions) |
| `/resq/memory/landmarks` | `LandmarkRecord` | memory → mission | `TENTATIVE` until ≥3 observations and aggregate confidence ≥0.65. `first_observer_valid`/`first_observer`: camera position at the first observation, never updated |
| `/resq/memory/blocked_regions` | `BlockedRegionArray` (transient local) | memory → explorer, resolver | only the active regions (`temporarily_blocked`, younger than `blocked_region_expiry_sec`, 120 s); every 2 s and on change |
| `/resq/rescue_confirmations` | `RescueConfirmation` | adapter → memory | every decision, confirmed or not |
| `/resq/clues` | `RescueClue` | adapter → memory, mission | only after a confirmed rescue (ClueGate) |
| `/resq/traversability` | `TraversabilityScores` | ML node → explorer | per candidate action: class + P(SAFE), P(BLOCKED) |
| `/resq/exploration/focus` | `std_msgs/Float64MultiArray` (transient local) | mission → explorer | `[x, y, frontier_radius, view_radius]` restricts frontiers to the first circle (clipped) and view planning to the second; 3 values set both radii equal; `[]` clears it. `view_radius` is the region radius, and for `INSIDE` the frontier radius because the room may not be fully mapped |
| `/resq/exploration/coverage` | `nav_msgs/OccupancyGrid` (transient local) | explorer → mission | camera coverage on the map grid, every 2 s when the map or views changed (values below) |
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
| `/resq/resolve_clue` | `ResolveClue` | resolver | status, candidate IDs, target, viewpoints (relevant side first, blocked last, at most 3, ≥1.5 m apart), memory revision, landmark first-seen time, and the region: `region` (`OccupancyGrid`, 100 = relation holds, 0 = it does not, frame `map`), `region_basis` (for example `within 2.5 m of L-0001`), `focus_center`/`focus_radius_m` (circle enclosing the region) |
| `/resq/confirm_rescue` | `ConfirmRescue` | adapter | robot pose from TF; survivor position looked up in semantic memory by id (unknown id rejected; request `survivor_position` is informational only) |
| `/resq/exploration/enable` | `std_srvs/SetBool` | explorer | mission pauses/resumes exploration |
| `navigate_to_pose`, `spin` | Nav2 actions | Nav2 | all mission motion goes through Nav2; no direct `cmd_vel` |

## Status vocabularies

- Survivor: `UNVERIFIED → LOCATED → APPROACHING → AWAITING_CONFIRMATION → RESCUED`,
  plus `UNREACHABLE`, `STALE`. `RESCUED` is terminal and requires a confirmation ID.
  `UNVERIFIED → LOCATED` needs ≥3 associated camera observations.
- Landmark: `TENTATIVE`, `CONFIRMED`.
- Clue: `RELEASED`, `SEARCHING`, `PENDING_LANDMARK`, `AMBIGUOUS`, `RESOLVED`, `UNRESOLVED`.
- Landmark types: `{RED,BLUE,GREEN,YELLOW}_{TANK,CONTAINER}`. Tanks are upright cylinders, containers wide boxes.
- Clue relations (map +Y is north, +X east, turned by `north_offset_deg`). An explicit `search_radius_m > 0` overrides the default radius.

  | Relation | Holds when | Default radius |
  |---|---|---|
  | `NEAR`, `BESIDE` | distance ≤ radius | 2.5 m, 1.5 m |
  | `NORTH_OF`, `SOUTH_OF`, `EAST_OF`, `WEST_OF` | distance ≤ radius and bearing within 60° of the axis | 3.0 m |
  | `BEHIND` | as above; the axis points from the camera position at the landmark's first observation through the landmark. `UNSUPPORTED` without that position | 3.0 m |
  | `INSIDE` | in the room found on the live map around the landmark. If no room can be separated, a circle of the clue radius (else 2.5 m), and `region_basis` says `room not separable: <reason>` | room, or 2.5 m |

  Distances ignore walls, as before.
- Blocked regions: created from `ROUTE_BLOCKED` events (explorer: second failure at one place; mission: gives up a survivor approach or a viewpoint). Memory keeps every entry. It is *active* while `temporarily_blocked` and younger than 120 s; a successful mission-manager `NAV_RESULT` goal (approach, revisit, return) inside it sets `cleared`. Explorer goals do not emit `NAV_RESULT`, so explorer successes do not clear a region; it expires. Consumers only reorder: frontiers and viewpoints in an active region sort last and are never removed.
- Coverage grid values: `100` reachable and seen; `0` unseen, in a patch worth visiting (≥0.5 m2 after a 0.3 m opening); `1` unseen sliver, ignored; `2` unseen after 3 view attempts, given up; `50` cell of a frontier that opens onto a worthwhile unknown area and is reachable, whether or not it is a usable goal right now (robot standing at it, given up, on cooldown); `3` unmapped (unknown) cell; `-1` anything else (walls, free space the robot cannot reach). The mission treats a region as viewed only if it has no `50` cell, under 0.5 m2 open (`0`, `2`, `50`), and `100` area of at least `viewed_min_seen_share` (0.6) of `100 + 0 + 1 + 2 + 3` area.

## MissionEvent `event_type` vocabulary

| Source | Types |
|---|---|
| mission_manager | `STATE_TRANSITION`, `SURVIVOR_QUEUED`, `APPROACH_REPLAN`, `VERIFY_LOCAL_SEARCH`, `VERIFY_FAILED`, `RESCUE_CONFIRMED`, `RESCUE_REJECTED`, `CONFIRMATION_IGNORED`, `CLUE_RECEIVED`, `CLUE_RESOLVED_TO_LANDMARK`, `NAV_RESULT` (JSON detail), `ROUTE_BLOCKED` (JSON detail; also when a survivor approach is given up), `MISSION_SUMMARY` (JSON detail) |
| semantic_memory | `SURVIVOR_CANDIDATE`, `SURVIVOR_LOCATED`, `SURVIVOR_RESEEN` (STALE record observed again → UNVERIFIED), `SURVIVOR_STATUS`, `SURVIVOR_ASSOCIATION_AMBIGUOUS`, `LANDMARK_CONFIRMED`, `CLUE_STATUS`, `RESCUE_NOT_CONFIRMED_RECORDED`, `MEMORY_SHUTDOWN` |
| explorer (a frontier goal is dropped when the map shows it too close to an obstacle, and ends as failed after 40 s with under 0.5 m moved: log text `goal timed out: no progress ...`) | `EXPLORATION_DECISION` (frontier choice with ML notes), `VIEW_GOAL` (JSON: x, y, yaw, gain_m2 of a planned camera view), `ROUTE_BLOCKED` (JSON: x, y, radius_m, reason), `EXPLORATION_COMPLETE`, `EXPLORATION_FOCUS_EXHAUSTED` (no usable frontier and no worthwhile unseen patch; the detail lists skipped frontiers (unreachable, too small) and gives the camera coverage, or `camera coverage unknown`) |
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
  revision, used to prove a landmark predates a clue). Landmarks also carry `observer_x`/`observer_y` (additive; older files load them as `null`).
- `map.pgm` + `map.yaml`: map_server-compatible trinary map.
- `mission_summary.json`: written when the mission ends. Includes `target_rescues` (0 = unknown) and `camera_coverage` (`seen_fraction` = seen share of reachable space, as in the log text; `unseen_m2`; `unmapped_m2` with an `unmapped_note`, the mapped-as-unknown area, mostly outside the building and not part of `seen_fraction`; or null).

All files are written to a temporary file and moved into place with `os.replace`.
The memory node refuses to start in a run directory that already holds a mission record.
