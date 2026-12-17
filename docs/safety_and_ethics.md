# Safety and ethics

This lists what the code does, with the file for each claim, and what has not been measured. It claims nothing the
code does not do.

## Survivors are simulated

- The survivors are static person models in Gazebo worlds (`src/resq_simulation/worlds/generate_world.py`,
  `random_world.py`). No real person is detected, helped or put at risk.
- The rescue "adapter" is a labelled simulation: `LocalSimulationRescueAdapter` confirms when the robot is within
  `assistance_radius_m` of the stored survivor position, and says `SIMULATED` and `LOCAL_SIMULATION` in every message
  (`src/resq_rescue_adapter/resq_rescue_adapter/adapter.py`). It is not an emergency system and does not call one.

## Data

- Inference runs on the local CPU through ONNX Runtime (`CPUExecutionProvider`,
  `src/resq_perception/resq_perception/vision.py`, `InferenceSession`). No cloud service is called.
- Camera frames are not written to disk or sent anywhere by `src/resq_perception/resq_perception/perception_node.py`:
  it has no file output and no network client. It publishes detections (`/resq/detections`) and an annotated debug
  image (`/resq/perception/debug_image`) as ROS topics inside the robot's own graph. The web viewer's bridge allows
  subscriptions to a fixed list of topics that does not include the camera or the debug image
  (`VIEWER_TOPICS` in `src/resq_bringup/launch/resq_demo.launch.py`), and is off by default and host-local when on.
- What is stored is the semantic memory: positions of survivors and landmarks, confidences, the route and events
  (`runs/<id>/semantic_memory.json`), and the saved map. It holds no images.

## The confirmation gate

`RESCUED` has exactly one path. A survivor becomes `RESCUED` only through a `RescueConfirmation` from the adapter
(`resq_semantic_memory/memory_node.py`: a direct status update to `RESCUED` is refused; `memory.py`:
`update_survivor_status` raises without a `confirmation_id`). The mission manager asks the adapter only after a fresh
camera detection at or on the way to the survivor (`resq_mission_manager/fsm.py`), and the adapter takes the survivor
position from memory, not from the request, and rejects a robot outside the radius. A clue is released only after a
confirmed rescue.

**What the gate prevents:** a spoofed request, an unknown id, a request from too far away, a rescue from a single
stale sighting that is never re-detected (live checks A11 to A14 and A20 in `docs/acceptance_matrix.md`).

**What it does not prevent:** a *false person detection that is seen again*. The gate trusts the detector twice (the
first sighting and the re-detection). In `ev_block_rw_0001_ml_on` (`docs/evidence/eval_block/`) the yellow tank at
(3.94, 1.29) was detected as a person (record S-0005 at (3.54, 1.47), 23 observations, 2.1 m from the nearest real
person), re-detected during the approach, and **RESCUED** with `LOCAL-SIM-CONF-0005`. The same record appeared in the
other two rw_0001 runs and was marked STALE there only because it was not re-detected. So a mistaken rescue of an
object is possible, and the scorer counts it as a false rescue. A runtime change for this is being planned
separately; it is not part of this work and has not been made.

## Time budget, return buffer and SAFE_STOP

- The mission has a time limit (900 s of sim time in `resq.yaml`). The manager reserves the larger of a fixed buffer
  (120 s) and the distance to base divided by 0.14 m/s, and starts the drive home when only that reserve is left
  (`resq_mission_manager/fsm.py`, `reserve` and `deadline`).
- `SAFE_STOP` is a terminal state of the mission manager, entered when the robot cannot reach base. It means no
  further goals are sent and the summary is written (`fsm.py`, `TERMINAL` and `on_nav_result`). It is **not** a
  hardware emergency stop: nothing here cuts motor power or holds the robot.

## Detection limits

- People are found with a pretrained COCO model (YOLO11n). It was tested here on a single standing adult figure in
  two generated buildings (rw_0001 and rw_0002, one mission each or more) and the fixed one (all simulated). Performance across skin tones, ages, body positions (lying, sitting, curled up),
  wheelchairs, clothing, partial occlusion and lighting has **not been measured**, so a person can be missed or
  mistaken for something else.
- The map and the "seen" coverage are never proof that an area is empty. A person who was not detected is not
  absent. Partly hidden people are discarded, not located (`docs/assumptions_and_limitations.md`).
- Collisions are counted by a simulator contact sensor on the chassis and two wheel guards, which sense nothing
  lower than about 6 cm. Wheels, casters and the 2 cm collision plate under each simulated person are not sensed. From
  recorded poses (estimate, pose uncertainty about 0.1 m), a wheel very likely crossed survivor_2's plate in all three
  rw_0001 runs, while the sensed count was 0; the closest approach of the robot outline to the modelled legs was 0.064,
  0.002, 0.150 and 0.067 m in the four runs (all above 0, but accept 1's 0.002 m is within the 0.1 m uncertainty, so contact cannot be ruled out; the modelled legs cover 6 to 40 cm height only) and inside the 0.30 m keep-out disc in three of the four runs. "0 contacts" means none on the
  chassis or guards; it does not show that the robot never touched a person.

## Oversight

- An operator can watch a mission live (the viewer's Live tab, or RViz) and stop it with Ctrl-C, which stops the
  container.
- There is no pause, no remote takeover and no remote stop other than ending the process. A real deployment would
  need those, and a human decision for every rescue action.
