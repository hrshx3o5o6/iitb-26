# RESQ: First-Principles Autonomous Disaster-Response Robot

## End-to-End Implementation Specification for an AI Coding Agent

**Document type:** Engineering implementation brief\
**Target:** Demonstrable undergraduate ROS/Gazebo project\
**Time budget:** 3 days for a minimum viable demonstration\
**Development host:** Apple Silicon Mac (M5, 16 GB unified memory)\
**Execution environment:** Prefer a supported Ubuntu environment; do not
assume native macOS ROS compatibility\
**Primary objective:** Deliver a reproducible, autonomous simulated
rescue mission that explores an unknown world, builds a map, detects and
records semantic entities, resolves a survivor-provided clue, revisits a
previously mapped landmark, confirms another rescue through an explicit
interface, and returns to base.

------------------------------------------------------------------------

# 0. Instructions to the coding agent

You are the lead robotics software engineer implementing this project.
Build a **working, demonstrable system**, not a collection of
disconnected examples or a visually impressive mock-up.

Work from first principles: understand the data flow, coordinate frames,
ROS interfaces, state transitions, and failure modes. Reuse mature ROS
packages for standard capabilities such as SLAM and navigation; do not
rewrite algorithms that are not the project's differentiator. The custom
work should focus on mission orchestration, semantic memory, clue
resolution, and reliable integration.

## 0.1 Non-negotiable engineering rules

1.  **Inspect before changing.** Start by inspecting the operating
    system, CPU architecture, ROS installation, Gazebo installation,
    available GPU/accelerator, memory, and workspace. Record findings in
    `docs/environment_report.md`.
2.  **Do not assume ROS distribution or Gazebo version.** Select
    compatible versions based on the actual environment. Preferred
    baseline, if creating a fresh Ubuntu environment: Ubuntu 24.04 + ROS
    2 Jazzy + Gazebo Harmonic. If the available environment differs,
    document and use a compatible pairing rather than forcing this
    baseline.
3.  **The Mac is the development client, not necessarily the simulation
    host.** Prefer Ubuntu 24.04 on an ARM64 or x86_64 VM/server where
    supported. If the Mac cannot run the full simulation reliably, use a
    remote Ubuntu machine and VS Code Remote SSH or an equivalent
    workflow. Do not spend the project time fighting an unsupported
    native installation.
4.  **Make every phase runnable.** After each milestone, provide exact
    build and run commands and verify them before moving on.
5.  **No fake autonomy.** Do not hardcode a sequence of robot poses that
    merely looks like exploration. The robot must use sensor
    observations to explore and navigate.
6.  **No fake perception.** Do not mark a survivor detected merely
    because its known Gazebo spawn coordinate is available to the
    mission controller. The perception node must consume camera images
    and publish detections. Ground-truth coordinates may be used only by
    offline test tooling or simulation setup, never as the runtime
    detection result.
7.  **No fake rescue.** A survivor becomes `rescued` only after the
    configured rescue confirmation interface returns success. If the
    organizer's actual interface is not available, implement a clearly
    labelled local simulation adapter with an explicit service/action
    confirmation. Keep the adapter boundary replaceable.
8.  **No hidden coordinate shortcuts.** Runtime map coordinates must be
    derived from sensor observations and TF transforms. Do not read
    model spawn coordinates to populate semantic memory.
9.  **Keep the system deterministic enough to demo.** Fix random seeds
    and world variants for the main demonstration, while retaining a
    mechanism to randomize survivor/landmark placement for tests.
10. **Build for recovery.** Handle missing detections, stale landmarks,
    blocked paths, navigation failures, duplicate detections, and
    mission timeouts.
11. **Do not add unnecessary infrastructure.** Use a small Python
    package and JSON persistence initially. No LLM, database server,
    microservices, web dashboard, multi-robot coordination, or custom
    SLAM is required.
12. **Do not claim a requirement is complete until an acceptance test
    passes.** Maintain `docs/acceptance_matrix.md` with evidence and
    status.

## 0.2 Work style

-   First produce a concise environment and dependency report.
-   Then create the smallest end-to-end vertical slice: spawn robot →
    move under ROS control → receive camera/LiDAR → publish odometry/TF
    → map → navigate to a goal.
-   Add capabilities one at a time.
-   Keep nodes small, typed, logged, and independently testable.
-   Prefer ROS parameters and YAML configuration over magic constants.
-   Use ROS namespaces consistently.
-   Keep simulation-specific adapters separate from mission logic.
-   If a requirement is ambiguous, implement a narrow, explicit
    interface and document the assumption. Do not invent organizer APIs.
-   Do not stop after writing files. Build, launch, inspect logs, run
    tests, and fix issues.

------------------------------------------------------------------------

# 1. Project definition

## 1.1 Mission statement

RESQ is an autonomous mobile robot operating in a simulated
disaster-affected building. It starts at a rescue base in an unfamiliar
environment and must:

1.  Explore without a supplied occupancy map.
2.  Build and update a map from simulated sensor observations.
3.  Detect people and recognizable landmarks from camera imagery.
4.  estimate detected entities' positions in the map frame.
5.  Maintain persistent semantic memory of landmarks, survivors,
    explored areas, routes, blocked paths, clues, and rescue states.
6.  Receive a structured clue after a confirmed rescue.
7.  Resolve the clue against remembered landmarks and spatial relations.
8.  Navigate back to a previously mapped location when required.
9.  Search the indicated region and verify a survivor through
    perception.
10. Complete rescue only through a confirmation interface.
11. Return to base when objectives are complete or the mission time
    budget requires it.

The system must demonstrate at least one **clue-led revisit** to an area
the robot explored before receiving the clue.

## 1.2 What is and is not being built

### In scope

-   A virtual differential-drive mobile robot.
-   Simulated LiDAR, RGB camera, and optionally depth camera.
-   A Gazebo world with rooms, corridors, obstacles/debris, landmarks,
    and survivors.
-   ROS 2 control, mapping, localization, navigation, and exploration.
-   Camera-based person and landmark perception.
-   Map-frame semantic records.
-   Structured clue interpretation.
-   A mission state machine.
-   A rescue confirmation adapter.
-   Return-to-base behaviour.
-   Logs, RViz visualization, test scripts, and documentation.

### Out of scope for the 3-day MVP

-   Physical robot fabrication.
-   Physical lifting or survivor transport.
-   Natural-language conversation with survivors.
-   LLM-based clue interpretation.
-   Custom SLAM or custom global path planner.
-   Multi-robot coordination.
-   Full 3D reconstruction.
-   Production-grade object re-identification across arbitrary
    viewpoints.
-   A complex web dashboard.
-   Unnecessary database infrastructure.

## 1.3 Definition of a successful demo

A successful demo must show, in one continuous run:

-   Robot starts at a known base pose but receives no map.
-   Robot explores using sensor-driven frontier selection.
-   An occupancy map is generated.
-   At least one landmark is detected and stored with a map-frame
    location.
-   A survivor is visually detected.
-   Robot navigates to within the configured assistance radius.
-   Rescue adapter explicitly confirms the rescue.
-   A structured clue is released only after confirmation.
-   The clue references a landmark already stored in semantic memory.
-   The robot retrieves the landmark's old coordinates and sends a new
    navigation goal.
-   The robot returns to that region using the current map and current
    sensor data.
-   It detects and confirms a second survivor.
-   It returns to base or demonstrates a safe timeout return.
-   The final semantic memory and map are saved.

A run that only detects two people in a pre-scripted route is not
sufficient.

------------------------------------------------------------------------

# 2. System architecture

## 2.1 High-level architecture

``` text
                         GAZEBO WORLD
        +-----------------------------------------------+
        | Rooms | Corridors | Debris | Landmarks | People|
        |       Simulated LiDAR / RGB / Depth            |
        +----------------------+------------------------+
                               |
                               v
                     ROBOT SENSOR TOPICS
                 /scan  /camera/image_raw
                 /camera/depth/image_raw (optional)
                 /odom  /tf
                               |
             +-----------------+------------------+
             |                                    |
             v                                    v
       SLAM / LOCALIZATION                    PERCEPTION
       SLAM Toolbox                           YOLO person detector
       Occupancy map                          OpenCV landmark detector
       TF map->odom                            Range estimation
             |                                    |
             v                                    v
       NAVIGATION STACK                    SEMANTIC OBSERVATIONS
       Nav2 planner/controller              detections in robot frame
       Costmaps / recovery                  transformed into map frame
             |                                    |
             +-----------------+------------------+
                               |
                               v
                       MISSION MANAGER
                  finite-state machine / policy
                               |
                +--------------+--------------+
                |              |             |
                v              v             v
          MEMORY ENGINE   CLUE RESOLVER   RESCUE ADAPTER
          JSON records    relation logic  explicit confirmation
                |              |             |
                +--------------+-------------+
                               |
                               v
                       MISSION EVENT LOG
                               |
                               v
                    RViz / terminal status view
```

## 2.2 ROS node responsibilities

Use separate nodes or clearly separated modules. Do not create one
monolithic Python script.

  ---------------------------------------------------------------------------------------
  Node/package               Responsibility        Inputs            Outputs
  -------------------------- --------------------- ----------------- --------------------
  `resq_bringup`             Launch and parameter  launch args       launched system
                             orchestration                           

  `resq_robot_description`   URDF/Xacro, sensors,  xacro parameters  robot description
                             drive geometry                          

  `resq_simulation`          Gazebo world and      world config      simulated entities
                             spawn                                   

  `resq_exploration`         Select reachable      map, pose,        Nav2 goals
                             frontiers             costmap           

  `resq_perception`          Person and landmark   camera, depth,    detection messages
                             detection             camera info       

  `resq_semantic_memory`     Entity records,       detections,       memory
                             deduplication,        mission events    queries/events
                             persistence                             

  `resq_clue_resolver`       Resolve structured    clue + memory +   search region /
                             clues                 map               navigation target

  `resq_mission_manager`     Coordinate mission    all mission       goals, rescue
                             state machine         events            requests

  `resq_rescue_adapter`      Confirm               robot pose,       confirmation result
                             simulated/organizer   survivor ID       
                             rescue                                  

  `resq_visualization`       RViz markers and      memory, mission   MarkerArray/status
                             status                state             
  ---------------------------------------------------------------------------------------

The first working vertical slice may use fewer processes, but preserve
these module boundaries in code.

## 2.3 ROS communication conventions

Use standard ROS messages wherever possible:

-   `sensor_msgs/msg/LaserScan`
-   `sensor_msgs/msg/Image`
-   `sensor_msgs/msg/CameraInfo`
-   `nav_msgs/msg/Odometry`
-   `nav_msgs/msg/OccupancyGrid`
-   `geometry_msgs/msg/PoseStamped`
-   `geometry_msgs/msg/PointStamped`
-   `visualization_msgs/msg/MarkerArray`
-   `std_msgs/msg/String` only for simple status/log text, not as a
    substitute for structured domain messages.

Create custom interfaces in `resq_interfaces` for domain-specific data.
Prefer `.msg`, `.srv`, and `.action` definitions with explicit fields
and units.

Suggested custom messages:

### `SemanticDetection.msg`

``` text
std_msgs/Header header
string detection_id
string class_label
float32 confidence
geometry_msgs/PointStamped position
float32 position_uncertainty_m
string source_sensor
```

`header.frame_id` and `position.header.frame_id` must be meaningful.
Document whether coordinates are in `base_link`, camera optical frame,
or `map`.

### `SurvivorRecord.msg`

``` text
string survivor_id
geometry_msgs/PoseWithCovariance pose
float32 detection_confidence
string status
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
uint32 observation_count
```

Allowed status values should be represented by constants or a documented
enum convention: `UNVERIFIED`, `LOCATED`, `APPROACHING`,
`AWAITING_CONFIRMATION`, `RESCUED`, `UNREACHABLE`, `STALE`.

### `LandmarkRecord.msg`

``` text
string landmark_id
string landmark_type
geometry_msgs/PoseWithCovariance pose
float32 confidence
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
uint32 observation_count
```

### `RescueClue.msg`

``` text
string clue_id
string source_survivor_id
string target_entity_type
string landmark_type
string spatial_relation
float32 search_radius_m
builtin_interfaces/Time received_at
string status
```

Allowed relations for MVP: `NEAR`, `BESIDE`, `INSIDE`. Do not parse
free-form natural language at runtime.

### `MissionEvent.msg`

``` text
std_msgs/Header header
string event_type
string entity_id
string detail
```

Use a structured event type vocabulary in documentation.

### Services/actions

Implement these interfaces, adapting exact names if needed:

-   `GetSemanticMemory.srv`: query landmarks/survivors by type, ID, or
    region.
-   `ResolveClue.srv`: resolve clue against memory and return candidate
    search region(s), confidence, and explanation.
-   `ConfirmRescue.srv`: request confirmation for a survivor at the
    current robot pose; return `confirmed`, `reason`, and
    `confirmation_id`.
-   `SetMissionMode.srv`: optional pause/resume/abort.
-   `NavigateToEntity.action` or use Nav2's `NavigateToPose` directly
    through an adapter.

The actual organizer interface is unknown. Keep it behind
`RescueAdapter` so a real service/action/topic integration can replace
the local simulation adapter without changing mission logic.

------------------------------------------------------------------------

# 3. Platform and dependency strategy

## 3.1 Environment discovery first

Before installation, run and record:

``` bash
uname -a
uname -m
sw_vers 2>/dev/null || true
lsb_release -a 2>/dev/null || true
printenv | grep -E 'ROS|GAZEBO|AMENT|COLCON' || true
which ros2 || true
ros2 --version 2>/dev/null || true
which gz || true
gz sim --version 2>/dev/null || true
python3 --version
free -h 2>/dev/null || true
```

On macOS, use `system_profiler SPHardwareDataType` and `vm_stat` as
appropriate. Do not run Linux-only commands blindly.

Write a report containing:

-   Host OS and version.
-   CPU architecture (`arm64` or `x86_64`).
-   RAM.
-   ROS distribution.
-   Gazebo distribution.
-   RMW implementation.
-   GPU/rendering availability.
-   Whether simulation is local or remote.
-   Exact commands used to build and launch.

## 3.2 Preferred fresh environment

Preferred baseline if starting from scratch:

-   Ubuntu 24.04.
-   ROS 2 Jazzy.
-   Gazebo Harmonic.
-   Nav2 compatible with the selected ROS distribution.
-   SLAM Toolbox compatible with the selected ROS distribution.
-   Python version supplied by that ROS distribution.
-   `colcon`, `rosdep`, `vcstool` as needed.

Do not mix ROS distributions or Gazebo integration packages. Verify the
official compatibility matrix and package availability before
installing.

If only the Mac is available: - First assess whether an ARM64 Ubuntu VM
can run the selected ROS/Gazebo combination. - Test a simple Gazebo
world and RViz before committing. - If rendering is slow or unreliable,
move the simulator to a remote Ubuntu machine. - Do not assume Docker
Desktop on macOS provides hardware-accelerated Gazebo rendering. A
container may be useful for headless tests, but GUI rendering can be
difficult.

For remote execution: - Run ROS 2 and Gazebo on the Ubuntu host. - Edit
files locally through Remote SSH or a mounted workspace. - Keep GUI
forwarding optional; prefer RViz/Gazebo on the remote desktop or stream
only the required view. - Ensure ROS 2 discovery/network settings are
correct if RViz runs on a different machine. Avoid exposing ROS DDS
ports publicly.

## 3.3 Dependency installation

Use the official ROS documentation for the selected distro. Install only
needed packages, typically:

-   ROS desktop/base installation as appropriate.
-   `ros-<distro>-navigation2`
-   `ros-<distro>-nav2-bringup`
-   `ros-<distro>-slam-toolbox`
-   Gazebo ROS integration packages for the selected pairing.
-   `ros-<distro>-robot-state-publisher`
-   `ros-<distro>-joint-state-publisher`
-   `ros-<distro>-xacro`
-   `ros-<distro>-tf2-ros`
-   `ros-<distro>-tf2-geometry-msgs`
-   `ros-<distro>-cv-bridge`
-   `ros-<distro>-vision-msgs` if used.
-   `python3-opencv`
-   `python3-numpy`
-   `python3-yaml`
-   `python3-pytest`

Use `rosdep` to resolve package dependencies. Do not blindly copy
installation commands from a different Ubuntu/ROS release.

For YOLO, begin with an available lightweight pretrained model and
verify that its licence and runtime requirements are acceptable. Do not
train YOLO from scratch. If the model package cannot be installed or
inference is too slow, use a lightweight supported inference path and
document it. The person detector must still consume camera images.

------------------------------------------------------------------------

# 4. Robot and simulation design

## 4.1 Robot model

Use a simple differential-drive robot. Avoid manipulator arms and
unnecessary hardware.

Minimum simulated components:

-   Base chassis.
-   Two driven wheels and caster(s).
-   2D LiDAR.
-   RGB camera.
-   Optional depth camera or RGB-D sensor.
-   `base_link`, `base_footprint`, `laser_frame`, `camera_link`,
    `camera_optical_frame`.
-   Wheel joints and transmissions/control interfaces as required by the
    selected Gazebo/ROS integration.
-   Collision geometry and inertial values that permit stable physics.

The robot must publish:

-   `/scan`
-   `/camera/image_raw`
-   `/camera/camera_info`
-   `/odom`
-   `/tf`
-   `/tf_static`
-   `/clock` in simulation.

Use `robot_state_publisher` and the appropriate Gazebo drive
plugin/system. Confirm the exact plugin names and interfaces for the
chosen Gazebo generation; classic Gazebo and modern Gazebo use different
integration mechanisms.

## 4.2 Coordinate frames

Follow REP-105 conventions:

``` text
map
 └── odom
      └── base_footprint
           └── base_link
                ├── laser_frame
                └── camera_link
                     └── camera_optical_frame
```

Responsibilities:

-   `map -> odom`: SLAM/localization system.
-   `odom -> base_footprint`: odometry source.
-   `base_footprint -> base_link`: static or robot-state transform.
-   Sensor transforms: static/URDF transforms.

Never publish duplicate competing transforms for the same frame pair.
Use `tf2` for transformations. Do not manually add robot pose offsets in
different nodes.

## 4.3 World layout

Build one compact world that is easy to navigate and visually
understandable. The world should contain:

-   Rescue base/start zone.
-   At least 3 rooms.
-   Connecting corridors.
-   At least one narrow passage.
-   A few static obstacles/debris piles.
-   One landmark with a distinctive appearance, such as a red
    cylindrical tank.
-   A second landmark type for ambiguity testing, such as a blue
    container.
-   Two survivor models.
-   At least one optional route blockage variant.

Suggested layout dimensions: approximately 12 m × 10 m to 20 m × 15 m.
Keep the first world small enough for a complete run.

The key scenario must force a revisit:

1.  Robot initially explores and detects the red tank.
2.  Robot finds and rescues Survivor 1 elsewhere.
3.  Rescue confirmation releases a clue: `BESIDE RED_TANK`.
4.  The robot must retrieve the stored tank position and navigate back
    to it.
5.  Survivor 2 is near the tank but must be found through camera
    perception.
6.  A test variant may introduce a blockage on the previously used
    route.

Do not reveal hidden survivor coordinates to runtime mission logic. The
Gazebo world file may define spawn locations, but only perception should
publish runtime detections.

## 4.4 Landmark appearance

For the MVP, make landmark detection robust and simple:

-   Red tank: distinct red cylindrical object with a sufficiently large
    visible surface.
-   Blue container: distinct blue rectangular object.
-   Use consistent lighting and materials in the baseline world.
-   Avoid visual clutter that makes colour segmentation unreliable.
-   Add controlled lighting variation only after the baseline detector
    works.

OpenCV HSV segmentation is acceptable for the MVP because the challenge
specifically requires OpenCV and a small, constrained set of landmark
classes. Add shape/contour checks to reduce false positives. Document
its limitations.

------------------------------------------------------------------------

# 5. Mapping, localization, and exploration

## 5.1 SLAM

Use SLAM Toolbox (or a compatible maintained SLAM package) to build an
occupancy grid from simulated LiDAR and odometry.

Required outputs:

-   `/map`
-   `map -> odom` transform
-   Robot pose in map frame through TF.

Acceptance: - Start with no map loaded. - Robot moves and map grows from
live sensor observations. - Saved map can be reloaded for debugging, but
the evaluated exploration run must begin without a supplied map. - Save
map image and metadata at mission end.

Do not feed a pre-generated occupancy map into SLAM during the
unknown-world run.

## 5.2 Frontier exploration

Implement a basic frontier explorer.

Definition: - Free cells are known traversable cells. - Unknown cells
are unobserved. - A frontier is a free cell adjacent to at least one
unknown cell.

MVP algorithm: 1. Subscribe to occupancy grid. 2. Identify frontier
cells or connected frontier clusters. 3. Cluster nearby frontier cells.
4. Compute a representative goal for each cluster (centroid or best
reachable cell). 5. Reject goals too close to obstacles or outside the
map. 6. Estimate utility using distance, cluster size, and optionally
information gain. 7. Send the best candidate to Nav2. 8. Wait for action
result. 9. Recompute after success, failure, or map update. 10. Stop
when no reachable frontiers remain, mission timeout is reached, or a
rescue objective takes priority.

Important: - Never assume a frontier goal is reachable. Let Nav2 plan
and report failure. - Avoid repeatedly selecting the same failed
frontier. Maintain temporary blacklist/failed-goal cooldown. - Use map
resolution and origin correctly when converting grid indices to world
coordinates. - Use a costmap or equivalent obstacle check before goal
submission. - Ensure goals are in `map` frame.

A sophisticated frontier algorithm is not necessary. A reliable one is.

## 5.3 Navigation

Use Nav2 for: - Global path planning. - Local control. - Costmaps. -
Obstacle avoidance. - Recovery behaviours.

The robot must use live sensor data for obstacle avoidance. Do not
bypass Nav2 with direct velocity commands for mission navigation. Direct
teleoperation may be used only for setup/debugging, not the final
mission.

Configure: - Robot footprint or radius. - LiDAR observation source. -
Static layer fed by SLAM map. - Obstacle/voxel layer as supported. -
Inflation layer. - Planner and controller plugins compatible with the
selected distro. - Progress and goal checker. - Recovery actions such as
clearing costmaps and spin/back-up only if safe for the robot model.

Set conservative speed limits for reliable perception and navigation.

## 5.4 Blocked route handling

A stored route is historical knowledge, not a guarantee of current
traversability.

When revisiting a landmark: - Retrieve its stored map coordinate. - Send
it as a new Nav2 goal. - Let current costmaps and sensor observations
determine the route. - If planning or navigation fails,
clear/recover/replan. - If the route is still blocked, choose an
alternate route if available. - Mark the relevant route segment or
region as `temporarily_blocked` only when supported by current
observations. - Do not permanently erase a previously free route based
on one transient sensor reading.

For the MVP, route memory can be a list of visited poses and navigation
outcomes. It does not need to be a full topological graph.

------------------------------------------------------------------------

# 6. Perception pipeline

## 6.1 Person detection

Use a small pretrained YOLO model to detect the `person` class from the
simulated RGB camera.

Pipeline:

``` text
Camera Image
    |
    v
Image conversion (cv_bridge)
    |
    v
YOLO inference
    |
    v
Person bounding boxes + confidence
    |
    v
Range/depth association
    |
    v
3D point in camera frame
    |
    v
TF transform into map frame
    |
    v
Semantic memory update
```

Important: - Subscribe to the actual camera topic. - Use `CameraInfo`
and depth data if available. - If using a depth camera, robustly sample
depth inside the central portion of the person bounding box, rejecting
invalid/outlier values. - If depth is unavailable, do not invent a
precise 3D position from a 2D bounding box. Either add a simulated depth
source or use a clearly documented LiDAR association method. - Use
camera optical frame conventions correctly. - Transform observations
into `map` using TF at the image timestamp. - If TF lookup fails, queue
briefly or discard with a logged reason; do not silently publish
incorrect coordinates. - Throttle inference if required to maintain
simulation performance. - Publish confidence and observation
timestamps. - Include a minimum confidence threshold configurable in
YAML.

The detector should not be responsible for deciding whether a survivor
has been rescued. It only reports observations.

## 6.2 Landmark detection with OpenCV

For the first demonstrator, use colour and geometry-based detection:

### Red tank

1.  Convert RGB/BGR image to HSV.
2.  Threshold red hues, accounting for hue wraparound.
3.  Apply morphological opening/closing.
4.  Find contours.
5.  Filter by area, aspect ratio, and shape.
6.  Estimate object centre in image.
7.  Associate depth at the centre or use LiDAR-camera projection.
8.  Transform the 3D point into `map`.
9.  Publish a landmark detection with confidence.

### Blue container

Use a blue HSV range and contour/shape filtering. Make thresholds
parameters, not hardcoded constants.

Cautions: - Hue ranges depend on lighting and camera
material/rendering. - Use a baseline lighting profile first. - Include a
confidence score derived from mask area, contour geometry, and temporal
consistency. - A single frame should not create a high-confidence
permanent landmark record. - Aggregate repeated observations.

## 6.3 Detection association and duplicate prevention

The same physical survivor may appear in multiple frames. Avoid creating
a new record for every detection.

MVP association: - Compare new detections with existing non-rescued
records of the same class. - If distance is below a configurable
association threshold (e.g. 0.7--1.0 m, tuned to sensor noise), update
the nearest compatible record. - Require a confidence/temporal rule
before creating a new record. - Keep first-seen, last-seen, observation
count, and position uncertainty. - Never turn a `RESCUED` survivor back
into an unrescued survivor because it is seen again. - If two detections
are close/ambiguous, mark association as uncertain rather than merging
aggressively.

Do not claim robust identity re-identification across arbitrary
environments. The MVP only needs reliable spatial deduplication in a
small controlled world.

------------------------------------------------------------------------

# 7. Semantic memory

## 7.1 Purpose

The semantic memory layer is the core custom contribution. It links the
geometric map to meaningful entities and mission knowledge.

Store: - Landmark identities and types. - Survivor records and
statuses. - Explored regions/visited poses. - Route attempts and
blocked-route observations. - Clues and their resolution states. -
Mission events. - Map metadata and file references.

Use JSON persistence initially. Use atomic writes to avoid corrupting
the mission record.

## 7.2 Suggested schema

``` json
{
  "schema_version": 1,
  "mission_id": "demo_run_001",
  "started_at": "ISO-8601 timestamp",
  "updated_at": "ISO-8601 timestamp",
  "robot": {
    "base_frame": "base_link",
    "map_frame": "map"
  },
  "landmarks": [
    {
      "id": "L-0001",
      "type": "RED_TANK",
      "pose": {
        "x": 4.2,
        "y": 2.1,
        "yaw": 0.0
      },
      "uncertainty_m": 0.25,
      "confidence": 0.93,
      "first_seen": "ISO-8601",
      "last_seen": "ISO-8601",
      "observation_count": 4,
      "status": "CONFIRMED"
    }
  ],
  "survivors": [
    {
      "id": "S-0001",
      "pose": {
        "x": 3.5,
        "y": 6.2,
        "yaw": 0.0
      },
      "uncertainty_m": 0.4,
      "confidence": 0.91,
      "first_seen": "ISO-8601",
      "last_seen": "ISO-8601",
      "observation_count": 3,
      "status": "RESCUED",
      "confirmation_id": "LOCAL-CONF-0001"
    }
  ],
  "visited_poses": [],
  "routes": [],
  "clues": [],
  "mission_events": []
}
```

The schema is illustrative; improve it if necessary, but version it and
document migrations/compatibility.

## 7.3 Memory operations

Implement a clean Python API, for example:

``` python
class SemanticMemory:
    def add_or_update_landmark(self, observation) -> LandmarkRecord: ...
    def associate_survivor(self, observation) -> SurvivorRecord: ...
    def get_landmarks(self, landmark_type=None): ...
    def get_landmark_by_id(self, landmark_id): ...
    def get_survivors(self, status=None): ...
    def update_survivor_status(self, survivor_id, status, confirmation_id=None): ...
    def add_clue(self, clue): ...
    def update_clue_status(self, clue_id, status): ...
    def record_visited_pose(self, pose): ...
    def record_route_attempt(self, start, goal, outcome): ...
    def record_blocked_region(self, observation): ...
    def append_event(self, event): ...
    def save_atomic(self): ...
    def load(self): ...
```

Memory must be testable without ROS. Keep domain logic in ordinary
Python classes and write unit tests.

## 7.4 Persistence

-   Save to a configurable output directory,
    e.g. `runs/<mission_id>/semantic_memory.json`.
-   Write to a temporary file and atomically rename it.
-   Save after important state transitions and periodically.
-   Save map output in the same mission directory.
-   On startup, create a new mission record by default. Do not
    accidentally reuse stale mission data.
-   Provide an explicit `--resume` mode only if implemented safely.
-   Include timestamps in ISO 8601 UTC or a documented consistent
    format.
-   Persist the final mission state even if a mission aborts.

------------------------------------------------------------------------

# 8. Structured clue reasoning

## 8.1 Clue contract

The challenge provides a structured vocabulary. Implement that
structure; do not make a natural-language parser a dependency.

Example:

``` json
{
  "clue_id": "C-0001",
  "source_survivor_id": "S-0001",
  "target_entity_type": "SURVIVOR",
  "landmark_type": "RED_TANK",
  "spatial_relation": "BESIDE",
  "search_radius_m": 2.0
}
```

The human-readable sentence may be displayed for judges, but mission
logic uses structured fields.

## 8.2 Resolution algorithm

1.  Validate clue fields and allowed vocabulary.
2.  Query semantic memory for landmarks of the specified type.
3.  Filter out low-confidence/stale landmarks.
4.  If exactly one sufficiently confident landmark exists, create a
    search region around its stored pose.
5.  If none exists, set clue status to `PENDING_LANDMARK` and continue
    exploration.
6.  If multiple plausible landmarks exist, set `AMBIGUOUS` and collect
    more observations or search candidates in a controlled order. Do not
    silently select one.
7.  Convert relation to a geometric search region.
8.  Choose reachable approach/search goals around the landmark, not
    necessarily the landmark's exact centre.
9.  Navigate using Nav2 and live costmaps.
10. Search with perception while moving/rotating safely.
11. Only a camera detection can establish a survivor candidate.
12. Only rescue confirmation can mark the survivor rescued.
13. Update clue to `RESOLVED` only when the intended search objective is
    satisfied, or `UNRESOLVED` with a reason when exhausted.

## 8.3 Relation semantics for MVP

These are engineering approximations; document them clearly.

-   `NEAR`: survivor candidate lies within `search_radius_m` of
    landmark.
-   `BESIDE`: same as near but use a smaller default radius or a tighter
    configured radius. Avoid pretending to infer architectural
    adjacency.
-   `INSIDE`: requires a room/region representation. For MVP, represent
    room polygons/rectangles in the world config and test whether the
    estimated survivor point lies inside the room associated with the
    landmark. If no room representation exists, report the relation as
    unsupported rather than guessing.

The clue resolver should return: - `resolution_status` -
`candidate_landmark_ids` - `target_pose` or search-region description -
`confidence` - `reason` for the decision.

## 8.4 Revisit requirement

A revisit is not merely a new goal somewhere nearby. Log evidence
that: - The landmark was observed and stored before the clue arrived. -
The clue arrived after the first rescue confirmation. - The resolver
fetched the pre-existing record. - A new navigation action was sent to
that remembered location. - The robot's current pose moved toward the
region. - The route was checked against current costmaps.

Store a `memory_reference_timestamp` or record revision in the clue
resolution event to prove the coordinates predated the clue.

------------------------------------------------------------------------

# 9. Rescue interface and mission state machine

## 9.1 Rescue confirmation boundary

The challenge says only a confirmed rescue changes survivor status and
releases a clue.

Implement an adapter interface:

``` python
class RescueAdapter:
    async def request_confirmation(
        self,
        survivor_id: str,
        robot_pose: Pose,
        survivor_pose: Pose
    ) -> RescueConfirmation:
        ...
```

Implement two adapters:

1.  `LocalSimulationRescueAdapter`: for development/demo only. It
    exposes an explicit ROS service/action and checks that the robot is
    within a configured distance of the survivor candidate before
    returning success. The local adapter must be visibly labelled as
    simulated.
2.  `OrganizerRescueAdapter`: placeholder/interface documentation only
    until the organizer provides the actual service/action/topic/API
    specification. Do not invent endpoints or message types.

The local adapter may use the perception-derived survivor pose and
robot's current TF pose. It must not use hidden spawn coordinates to
decide success.

Confirmation response:

``` json
{
  "confirmed": true,
  "survivor_id": "S-0001",
  "confirmation_id": "LOCAL-CONF-0001",
  "reason": "Robot within assistance radius",
  "timestamp": "ISO-8601"
}
```

Only after `confirmed == true`: - Set survivor status to `RESCUED`. -
Store confirmation ID. - Emit a rescue-confirmed mission event. -
Release the associated clue (from a configurable clue provider). - Make
the clue available to the mission manager.

If confirmation fails, keep survivor status as `LOCATED` or
`AWAITING_CONFIRMATION`, record the failure, and retry only according to
a bounded policy.

## 9.2 Mission finite-state machine

Implement explicit states:

``` text
INITIALIZING
    |
    v
EXPLORING
    | survivor candidate detected
    v
APPROACHING_SURVIVOR
    |
    v
VERIFYING_SURVIVOR
    |
    v
REQUESTING_RESCUE_CONFIRMATION
    | confirmed
    v
PROCESSING_CLUE
    | landmark known
    v
REVISITING_LANDMARK
    |
    v
SEARCHING_CLUE_REGION
    |
    +---- survivor found ----> APPROACHING_SURVIVOR
    |
    +---- region exhausted --> RESOLVING_NEXT_TASK / EXPLORING

When objectives complete or timeout:
    v
RETURNING_TO_BASE
    |
    v
MISSION_COMPLETE
```

Additional failure/exception states: - `RECOVERING_NAVIGATION` -
`WAITING_FOR_LANDMARK` - `CLUE_AMBIGUOUS` - `MISSION_ABORTED` -
`SAFE_STOP`

State transitions must be event-driven and logged. Avoid long blocking
loops that prevent ROS callbacks from running.

## 9.3 Mission priority

Suggested priority: 1. Safety/stop conditions. 2. Return to base when
hard timeout or critical failure requires it. 3. Approach a verified
survivor candidate. 4. Resolve an active clue. 5. Continue frontier
exploration. 6. Return to base when no tasks remain.

Use configurable mission time limits and reserve a return-to-base
buffer. Do not wait until the final second to return.

## 9.4 Survivor approach and search

-   Navigate to a safe approach pose near the estimated survivor
    position, not directly into the person model.
-   Assistance distance must be a ROS parameter and aligned with
    organizer requirements if supplied.
-   Re-check camera detections during approach.
-   Stop within the configured radius.
-   Request confirmation.
-   If the candidate disappears or position uncertainty is too high,
    perform a bounded local search rather than driving blindly to a
    stale coordinate.
-   Avoid counting the same person twice.

------------------------------------------------------------------------

# 10. The trained machine-learning model

The challenge explicitly requires a trained ML model for scene
understanding or navigation decisions. Do not merely claim that
pretrained YOLO is the trained model unless the organizers explicitly
accept that interpretation.

## 10.1 MVP model: local traversability classifier

Train a small Random Forest classifier that estimates whether a local
direction/sector is safe, restricted, or blocked using LiDAR-derived
features.

This is intentionally modest, explainable, quick to train, and easy to
demonstrate.

### Feature extraction

Divide the 2D LiDAR scan into five sectors: - front - front-left -
front-right - left - right

For each sector calculate: - minimum valid range - mean valid range -
10th percentile range - fraction of rays below a close-obstacle
threshold - number/fraction of invalid or no-return rays

Optionally add: - current linear/angular velocity - recent collision
flag if available - local costmap occupancy summary

### Labels

Use a simulation-only data generation script to create labelled samples.
Ground truth geometry may be used by the offline training-data
generator, not by the runtime inference node.

Example label rules, to be tuned: - `BLOCKED`: minimum distance below a
collision margin. - `RESTRICTED`: clearance exists but is below a
conservative navigation margin. - `SAFE`: enough free distance for the
selected motion primitive.

Be careful: the label must correspond to a candidate direction/action,
not simply the whole scan. A clean design is to create candidate actions
such as `FORWARD`, `TURN_LEFT`, `TURN_RIGHT`, and compute a feature
vector per candidate using relevant sectors.

### Model training

-   Use scikit-learn RandomForestClassifier.
-   Fix random seed.
-   Split training/validation sets by simulation episode/world seed, not
    random individual scan rows only, to reduce leakage.
-   Report accuracy, macro F1, confusion matrix, and per-class
    precision/recall.
-   Save model using `joblib`.
-   Save feature schema/version alongside the model.
-   Include a script to regenerate data and retrain.

### Runtime integration

The runtime node: 1. Receives `/scan`. 2. Extracts the same features. 3.
Loads the trained model. 4. Predicts candidate-action safety
class/probability. 5. Publishes scores or selected safe candidate. 6.
Mission/exploration logic uses this as a local directional preference or
veto. 7. Nav2 remains responsible for collision-aware planning and
control.

Do not let the ML classifier override Nav2 safety. It is a
decision-support component, not the motion controller.

### Evidence

Provide: - Training dataset generation script. - Model training
script. - Saved model artifact. - Evaluation metrics file. - Runtime
node log showing predictions used in a decision.

If time is critically short, implement a minimal but genuine
train/evaluate/infer pipeline before spending time tuning model quality.

------------------------------------------------------------------------

# 11. Visualization and demonstrator experience

A strong demo should make invisible reasoning visible.

## 11.1 RViz display

Show: - Occupancy grid. - Robot model and TF. - LiDAR scan. - Global and
local costmaps. - Planned path. - Frontier goals. - Landmark markers. -
Survivor markers. - Clue search radius/region. - Visited poses or route
history. - Current mission state.

Suggested marker conventions: - Landmark: blue/cyan marker with label. -
Unrescued survivor candidate: yellow marker. - Rescued survivor: green
marker. - Blocked region: red marker. - Current clue target: purple
marker. - Historical route: line strip.

Use a consistent legend and ensure markers are deleted/updated when
records change. Do not leave stale markers on screen.

## 11.2 Terminal mission log

Emit concise, timestamped events:

``` text
[MISSION] Exploration started
[SLAM] Map updated: 120 x 96 cells
[PERCEPTION] Person candidate confidence=0.91
[MEMORY] Survivor S-0001 associated with existing record
[NAV] Approaching survivor S-0001
[RESCUE] Confirmation requested
[RESCUE] Confirmed: LOCAL-CONF-0001
[CLUE] Received: BESIDE RED_TANK
[MEMORY] Landmark L-0001 retrieved; observed before clue
[CLUE] Search region generated
[NAV] Revisit goal accepted
[NAV] Route re-planned using current costmap
[PERCEPTION] New survivor candidate detected
[RESCUE] Confirmed: LOCAL-CONF-0002
[MISSION] All objectives complete; returning to base
[MISSION] Complete
```

The log must report actual events, not a pre-written demo script.

## 11.3 Mission summary

At mission end, print a concise report: - elapsed time - map saved
path - semantic memory saved path - number of unique survivors
detected - number of confirmed rescues - number of landmarks recorded -
clues received/resolved/pending - navigation successes/failures -
whether revisit requirement was satisfied - whether robot returned to
base

------------------------------------------------------------------------

# 12. Repository structure

Use a ROS 2 workspace with a clear layout:

``` text
resq_ws/
├── README.md
├── .gitignore
├── docs/
│   ├── environment_report.md
│   ├── architecture.md
│   ├── interfaces.md
│   ├── assumptions_and_limitations.md
│   ├── acceptance_matrix.md
│   ├── demo_script.md
│   └── troubleshooting.md
├── src/
│   ├── resq_interfaces/
│   │   ├── msg/
│   │   ├── srv/
│   │   ├── action/
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   ├── resq_robot_description/
│   │   ├── urdf/
│   │   ├── meshes/
│   │   ├── config/
│   │   └── package.xml
│   ├── resq_simulation/
│   │   ├── worlds/
│   │   ├── models/
│   │   ├── launch/
│   │   └── package.xml
│   ├── resq_bringup/
│   │   ├── launch/
│   │   ├── config/
│   │   └── package.xml
│   ├── resq_exploration/
│   │   ├── resq_exploration/
│   │   ├── test/
│   │   └── setup.py
│   ├── resq_perception/
│   │   ├── resq_perception/
│   │   ├── models/
│   │   ├── config/
│   │   └── setup.py
│   ├── resq_semantic_memory/
│   │   ├── resq_semantic_memory/
│   │   ├── test/
│   │   └── setup.py
│   ├── resq_clue_resolver/
│   │   ├── resq_clue_resolver/
│   │   ├── test/
│   │   └── setup.py
│   ├── resq_mission_manager/
│   │   ├── resq_mission_manager/
│   │   ├── config/
│   │   ├── test/
│   │   └── setup.py
│   ├── resq_rescue_adapter/
│   │   ├── resq_rescue_adapter/
│   │   ├── test/
│   │   └── setup.py
│   └── resq_ml_navigation/
│       ├── resq_ml_navigation/
│       ├── training/
│       ├── data/
│       ├── models/
│       ├── test/
│       └── setup.py
├── scripts/
│   ├── setup_environment.sh
│   ├── build.sh
│   ├── launch_demo.sh
│   ├── run_unit_tests.sh
│   └── collect_demo_evidence.sh
└── runs/
    └── .gitkeep
```

The agent may simplify this structure if the selected ROS build system
or time budget makes a package excessive. Keep interfaces and domain
logic separated even if some modules share a package initially.

------------------------------------------------------------------------

# 13. Configuration

Put tunable values in YAML.

Example `config/mission.yaml`:

``` yaml
mission:
  mission_timeout_sec: 600
  return_buffer_sec: 90
  base_frame: base_link
  map_frame: map
  base_pose:
    x: 0.0
    y: 0.0
    yaw: 0.0

exploration:
  enabled: true
  min_frontier_size: 5
  goal_blacklist_sec: 30
  min_goal_separation_m: 0.8
  information_gain_weight: 1.0
  distance_weight: 0.5

perception:
  person_model: models/person_detector.pt
  confidence_threshold: 0.45
  inference_rate_hz: 3.0
  landmark_min_confidence: 0.65
  use_depth: true

memory:
  output_directory: runs
  survivor_association_distance_m: 0.8
  landmark_association_distance_m: 1.0
  stale_after_sec: 120

rescue:
  adapter: local_simulation
  assistance_radius_m: 1.0
  confirmation_timeout_sec: 5.0
  max_confirmation_attempts: 2

clue_resolution:
  default_near_radius_m: 2.5
  default_beside_radius_m: 1.5
  min_landmark_confidence: 0.75
  ambiguity_distance_margin_m: 0.5

navigation:
  max_linear_speed_mps: 0.20
  max_angular_speed_radps: 0.60
```

These values are initial guesses only. Tune them based on robot
geometry, sensor range, map resolution, and organizer rules. Do not
assume the assistance radius or mission timeout without checking the
official specification.

------------------------------------------------------------------------

# 14. Three-day implementation plan

The plan is aggressive. The priority is a complete end-to-end mission,
not perfection in each subsystem.

## Day 1 --- Simulation, sensors, mapping, navigation

### Milestone 1: Environment verified

-   Inspect host/VM.
-   Select compatible ROS/Gazebo pairing.
-   Install dependencies.
-   Create workspace.
-   Build an empty package.
-   Launch Gazebo and RViz successfully.

**Gate:** Do not proceed until the environment can launch and render a
simple world.

### Milestone 2: Robot works

-   Create differential-drive URDF/Xacro.
-   Add LiDAR and camera.
-   Spawn robot.
-   Verify `/scan`, camera topics, `/odom`, `/tf`.
-   Verify keyboard teleoperation for debugging only.
-   Verify autonomous velocity control path.

**Gate:** Robot moves, sensor topics publish, TF tree is valid.

### Milestone 3: Mapping and navigation

-   Configure SLAM Toolbox.
-   Configure Nav2.
-   Verify a goal can be reached.
-   Implement basic frontier exploration.
-   Save a map.

**Gate:** Robot explores a world it was not given a map for and produces
a map.

### Day 1 fallback

If frontier exploration is taking too long, use a small, tested frontier
exploration implementation with a simple reachable-goal filter. Do not
replace it with a fixed waypoint tour and call it exploration.

## Day 2 --- Perception, memory, ML

### Milestone 4: Perception

-   Camera image subscription.
-   YOLO person inference.
-   OpenCV landmark detection.
-   Depth/range estimation.
-   TF transform to `map`.
-   Publish semantic detections.

**Gate:** At least one person and one landmark are detected from camera
data and assigned plausible map-frame positions.

### Milestone 5: Semantic memory

-   JSON schema.
-   Landmark association.
-   Survivor deduplication.
-   Event log.
-   Atomic persistence.
-   RViz semantic markers.

**Gate:** Repeated frames update one survivor record rather than
creating hundreds of records.

### Milestone 6: Trained ML model

-   Generate labelled LiDAR/action examples in simulation.
-   Train Random Forest.
-   Evaluate and save model.
-   Integrate inference into local exploration direction scoring.

**Gate:** Runtime logs show actual model predictions affecting a
candidate direction or veto, while Nav2 retains safety control.

## Day 3 --- Clue, rescue, revisit, integration

### Milestone 7: Rescue and clue flow

-   Local rescue adapter.
-   Explicit confirmation response.
-   Release clue only on success.
-   Structured clue resolver.
-   Search-region generation.

**Gate:** Failed confirmation does not mark a survivor rescued or
release a clue.

### Milestone 8: Revisit

-   Retrieve previously stored landmark.
-   Submit Nav2 goal to remembered position.
-   Verify robot physically revisits the region.
-   Handle blocked path by replanning.
-   Detect second survivor through perception.
-   Confirm second rescue.

**Gate:** End-to-end clue-led revisit passes.

### Milestone 9: Finish and evidence

-   Return to base.
-   Save map and memory.
-   Run acceptance tests.
-   Record screen capture.
-   Write demo script and limitations.

**Gate:** One clean run can be reproduced from documented commands.

------------------------------------------------------------------------

# 15. Acceptance tests

Maintain a table in `docs/acceptance_matrix.md`.

  -----------------------------------------------------------------------------
  ID                Requirement       Test              Pass condition
  ----------------- ----------------- ----------------- -----------------------
  A01               Unknown-world     Start with no map Robot explores using
                    exploration                         sensor observations

  A02               SLAM              Observe map       Occupancy map updates
                                      during motion     and is saved

  A03               Localization      Compare TF and    `map -> odom -> base`
                                      RViz pose         chain valid

  A04               Obstacle          Place obstacle in Robot avoids or safely
                    avoidance         path              replans

  A05               Person detection  Place visible     Camera detector
                                      survivor          publishes person
                                                        detection

  A06               Landmark          Place red tank    OpenCV detector
                    detection                           publishes landmark

  A07               Position          Inspect detection Map-frame position is
                    estimation        record            plausible

  A08               ML model          Run inference     Trained model produces
                                                        a navigation decision
                                                        score

  A09               Semantic memory   Observe same      One record is updated,
                                      entity repeatedly not duplicated

  A10               Persistence       End run and       JSON and map artifacts
                                      inspect files     exist

  A11               Rescue            Request rescue    Confirmation fails
                    confirmation      outside radius    

  A12               Rescue            Request rescue    Confirmation succeeds
                    confirmation      inside radius     

  A13               Status integrity  Failed            Survivor remains
                                      confirmation      unrescued

  A14               Clue gating       Failed rescue     No clue is released

  A15               Clue resolution   Known landmark    Existing landmark
                                      clue              record is retrieved

  A16               Unknown landmark  Unknown landmark  Clue remains pending;
                                      clue              robot explores

  A17               Ambiguity         Two plausible     No arbitrary silent
                                      landmarks         selection

  A18               Revisit           Known landmark    Robot navigates to
                                      clue              stored location

  A19               Blocked route     Block prior route Current map/costmap
                                                        causes replanning or
                                                        safe failure

  A20               Survivor          Search clue       Actual camera detection
                    verification      region            required

  A21               Return to base    Complete          Robot navigates to base
                                      objectives        

  A22               Timeout           Trigger mission   Robot enters
                                      timeout           return-to-base
                                                        behaviour

  A23               Reproducibility   Fresh launch      Documented commands
                                                        recreate demo
  -----------------------------------------------------------------------------

For each test record: - date/run ID - command - expected result - actual
result - pass/fail - log or screenshot evidence.

------------------------------------------------------------------------

# 16. Testing strategy

## 16.1 Unit tests

Run without Gazebo where possible:

-   Frontier clustering and coordinate conversion.
-   Landmark association.
-   Survivor association and deduplication.
-   Survivor state transitions.
-   JSON serialization and reload.
-   Clue validation.
-   Clue resolution for zero, one, and multiple landmark candidates.
-   Spatial relation calculations.
-   ML feature extraction and model loading.
-   Mission state transition rules.
-   Rescue gating logic.

## 16.2 Integration tests

Run in Gazebo:

1.  Robot sensor topics are live.
2.  SLAM produces a map.
3.  Nav2 reaches a goal.
4.  Explorer selects a frontier.
5.  Camera detector finds the landmark.
6.  Camera detector finds a person.
7.  Memory receives map-frame observations.
8.  Rescue adapter rejects an out-of-range attempt.
9.  Rescue adapter confirms an in-range attempt.
10. Clue is released only after confirmation.
11. Clue resolver retrieves the old landmark.
12. Nav2 revisits it.
13. Second survivor is detected and rescued.
14. Robot returns to base.

## 16.3 Performance considerations

The 16 GB Mac environment may constrain VM memory and rendering. Use a
small world, low-resolution camera, modest inference frequency, and
lightweight model. Prefer headless Gazebo for automated tests if
rendering is not needed. For the final demonstration, render only what
is needed.

Track: - Simulation real-time factor. - CPU/RAM. - Perception inference
latency. - Navigation success rate. - Mission duration. - Number of
dropped/failed TF transformations.

Do not optimize prematurely. First achieve a stable mission.

------------------------------------------------------------------------

# 17. Demo script

Prepare a repeatable 3--5 minute presentation.

## Before starting

-   Open Gazebo with the disaster world.
-   Open RViz with map, TF, scan, path, and semantic marker displays.
-   Open terminal showing mission event logs.
-   Ensure the world variant and random seed are fixed.
-   Start from a clean run directory.

## Demonstration narration

1.  "The robot starts without a map and explores using LiDAR-based SLAM
    and frontier selection."
2.  Show the map growing and the robot moving.
3.  "The perception system identifies a landmark and stores its
    map-frame location."
4.  Show landmark marker and memory entry.
5.  "The robot detects a survivor, approaches, and requests rescue
    confirmation."
6.  Show confirmation response and status transition.
7.  Show the structured clue arriving only after confirmation.
8.  "The robot resolves the clue using a landmark it discovered
    earlier."
9.  Show the old landmark record and its timestamp.
10. Show Nav2 planning a route back to the remembered region.
11. Show the second survivor being detected by camera perception.
12. Show rescue confirmation.
13. Show mission completion and return to base.
14. Open saved semantic memory and map files.

Do not rely on a spoken explanation to cover a feature that the software
does not actually demonstrate.

------------------------------------------------------------------------

# 18. Risks and mitigations

  -----------------------------------------------------------------------
  Risk                    Impact                  Mitigation
  ----------------------- ----------------------- -----------------------
  ROS/Gazebo install      Very high               Inspect environment;
  mismatch                                        use official compatible
                                                  pairing

  Gazebo rendering poor   High                    Remote Ubuntu host or
  on VM                                           headless tests

  Robot model unstable    High                    Start from a minimal
                                                  differential-drive
                                                  model

  TF errors               Very high               Validate frame tree
                                                  before perception
                                                  integration

  Camera depth missing    High                    Add RGB-D sensor or
                                                  LiDAR association;
                                                  never invent range

  YOLO too slow           Medium                  Lower resolution and
                                                  inference rate; use
                                                  small model

  OpenCV colour detection Medium                  Controlled
  brittle                                         materials/lighting and
                                                  temporal filtering

  Frontier oscillation    Medium                  Failed-goal blacklist
                                                  and minimum goal
                                                  separation

  Nav2 goals fail         High                    Tune footprint/costmaps
                                                  and use
                                                  recovery/replanning

  Duplicate survivors     High                    Spatial association and
                                                  stable state IDs

  Clue arrives before     Medium                  Pending clue queue and
  memory is ready                                 retry resolution

  Blocked route           High                    Current costmaps,
                                                  replanning, bounded
                                                  recovery

  Organizer API unknown   High                    Adapter interface;
                                                  request exact API
                                                  specification

  Three-day integration   Very high               End-to-end vertical
  overload                                        slice first; defer
                                                  optional features
  -----------------------------------------------------------------------

------------------------------------------------------------------------

# 19. Implementation order: strict priority

If time becomes constrained, follow this order:

### Must work

1.  Gazebo world and robot.
2.  Live LiDAR, camera, odometry, TF.
3.  SLAM map generation.
4.  Nav2 goal navigation.
5.  Sensor-driven exploration.
6.  Camera-based person detection and position estimate.
7.  Landmark detection and position estimate.
8.  Semantic memory and persistence.
9.  Explicit rescue confirmation.
10. Structured clue resolution.
11. Clue-led revisit.
12. Second detection/rescue.
13. Return to base.

### Must be present, but can be modest

14. Trained ML classifier with actual runtime inference.
15. Blocked-route test.
16. RViz semantic markers.
17. Mission summary and evidence.

### Defer

-   Web dashboard.
-   LLM reasoning.
-   Complex graph database.
-   Sophisticated multi-object tracking.
-   Custom SLAM.
-   Advanced learned navigation policy.
-   Multi-robot support.

The clue-led revisit and rescue-confirmation integrity are more
important than a polished dashboard.

------------------------------------------------------------------------

# 20. Final deliverables

The repository must contain:

1.  Source code for all ROS packages.
2.  Robot URDF/Xacro.
3.  Gazebo world and models.
4.  ROS launch files.
5.  Navigation and SLAM configuration.
6.  Perception code and model reference/weights, subject to model
    licensing.
7.  OpenCV landmark detector.
8.  Semantic memory implementation and schema.
9.  Clue resolver.
10. Mission state machine.
11. Rescue adapter and local simulation implementation.
12. ML training data generation and training scripts.
13. Trained model artifact and evaluation metrics.
14. Unit and integration tests.
15. README with exact environment setup/build/run commands.
16. Architecture and interface documentation.
17. Acceptance matrix.
18. Demo script.
19. A sample completed run containing saved map, semantic memory, and
    logs.
20. Short screen recording of the complete mission, if recording is
    permitted.

## Final quality bar

A technically honest, reproducible demonstration of the core mission is
better than a large unfinished architecture.

The final system must be able to answer, using its own runtime records:

-   What has the robot explored?
-   Which landmarks has it seen, and where?
-   Which survivors has it detected?
-   Which survivors are actually confirmed rescued?
-   What clues remain unresolved?
-   Why did it choose the next location?
-   Which old memory record caused it to revisit a location?
-   Did it re-check current obstacles before returning?
-   Did it complete the objectives and return to base?

If those questions can be answered from live behaviour, logs, and saved
artifacts, RESQ has a meaningful and demonstrable foundation.
