# Acceptance matrix (spec §15)

All runs: 2026-12-12/13. arm64 Ubuntu 24.04 container `resq:jazzy` (ROS 2 Jazzy, Gazebo Harmonic 8.15) on an
8 GB M3 Mac (OrbStack), headless CPU rendering. Fresh container per run.

Command for every mission run:
`RESQ_CONTAINER=resq_demo scripts/dev.sh ros2 launch resq_bringup resq_demo.launch.py mission_id:=<id>`
(`scripts/launch_demo.sh <id>` does the same plus build and log capture). Run artifacts are written to
`runs/<id>/` (gitignored); trimmed copies of every run cited here are committed in `docs/evidence/<id>/`
(see `docs/evidence/README.md`).

| Run | Result | Notes |
|---|---|---|
| `demo_004` | **MISSION_COMPLETE**: S-0001 and S-0002 rescued, returned to base (0.24 m from base pose) | First full run after the odometry fix (commit 9edab68). Clue C-0001 ended UNRESOLVED: the viewpoints could not see into room C. Fixed in b087082 / 12c53cb. |
| `demo_005` | **MISSION_COMPLETE**: 2 rescues, returned to base | Clue-region focus ran but discarded the room-C frontier (fixed in 12c53cb). Obstacle tests A04/A19 ran on this stack afterwards. |
| `demo_006` | **MISSION_COMPLETE**: 2 rescues, returned to base (0.24 m) | First run with frontier clipping. Clue-led find: S-0003 rescued inside the focus region, C-0001 **RESOLVED**. One false BLUE_CONTAINER landmark from survivor clothing (fixed in c9a1b52). |
| `demo_007` | **MISSION_COMPLETE** in 302 s: 2 rescues, returned to base (0.24 m) | Clue-led find again (C-0001 RESOLVED by S-0002). A mixed-depth single sighting (S-0003, uncertainty 3.09 m) was investigated, not re-detected, marked STALE, never rescued. Depth-spread gate added in fa5eed6. |
| `demo_008` | MISSION_COMPLETE, **1 rescue** | Review-cycle regression: survivor 2 seen once at 1.24 m, not re-detected at the approach pose, STALE. Root cause found later (see demo_010). Live spoofed-rescue check passed here (A11/A14). |
| `demo_009` | MISSION_COMPLETE, **1 rescue** | Survivor 2 first seen 15 s after a "no frontiers left" return and ignored. Fixed in 703e3fa (such returns are now interruptible). |
| `demo_010` | **MISSION_COMPLETE in 224 s**: 2 rescues, returned to base (0.24 m) | After the perception TF fix (703e3fa: 25% → 96% of frames get TF at the image stamp): 0 skipped-frame windows, S-0001 fused from 20 observations, clue-led rescue of S-0002, C-0001 **RESOLVED**, no false records. |
| `demo_011` | **MISSION_COMPLETE in 214 s**: 2 rescues, returned to base (0.24 m) | Repeat with all review findings closed (ae6a18f): same clue-led sequence, C-0001 RESOLVED, no false records. |
| `evidence_odom_slip` (demo_003) | rejected | Live A11/A13/A14 check. The run also exposed the odometry fault. |
| `evidence_slam_loop_closure` (demo_002) | SAFE_STOP | Mission-level ROUTE_BLOCKED, timeout return. |
| `evidence_ambiguous_phantom` (demo_001) | stopped | Live AMBIGUOUS clue handling. |

Status key: **PASS** = shown in a live run. **PASS (unit)** = covered by ROS-free unit tests only.
**PARTIAL** = shown, with the caveat stated.

| ID | Requirement | Expected | Actual (evidence) | Status |
|---|---|---|---|---|
| A01 | Unknown-world exploration | Robot explores from sensor data with no map | `demo_004`: `[MISSION] Exploration started (no prior map)` → `INITIALIZING -> EXPLORING: mission started without a map`; frontier goals chosen on the live SLAM map, e.g. `[EXPLORE] 9 frontiers; chose (3.91, 2.74) utility=41.71 [size=43.05m dist=2.68m]` | PASS |
| A02 | SLAM | Map updates during motion and is saved | SLAM Toolbox online async on `/scan`. The memory node writes `runs/demo_004/map.pgm` + `map.yaml` periodically and at mission end (atomic write) | PASS |
| A03 | Localization | `map -> odom -> base` chain valid | Live `tf2_echo` (demo_006): `map->odom` from SLAM, `odom->base_footprint` from DiffDrive at sim time, `base_footprint->laser_frame` [0.05, 0, 0.22], `->camera_optical_frame` [0.18, 0, 0.36]. Odometry checked against Gazebo ground truth with `scripts/odom_slip_test.py`: spin 158.4 vs 158.2 deg, arc 135.5 vs 136.0 deg, 0.70 vs 0.70 m | PASS |
| A04 | Obstacle avoidance | Avoid or safely replan | `scripts/obstacle_test.py partial` after demo_005: a 0.5 x 0.6 m box spawned at (2.0, 0.35) on the route. `result status=4 (SUCCEEDED) after 17s; robot at (3.30, -0.14), 0.24 m from goal; plans received: 17; max abs(y) of plan near obstacle: 0.49 m` (replanned around it) | PASS |
| A05 | Person detection | Camera detector publishes person detection | YOLO11n ONNX on the RGB image. `demo_004`: `[PERCEPTION] PERSON candidate confidence=0.87 map=(0.82, 3.76) range=3.46 m` (ground truth: survivor_1 at (0.8, 3.9)) | PASS |
| A06 | Landmark detection | OpenCV detector publishes landmark | HSV detector. `demo_004`: `[PERCEPTION] RED_TANK candidate confidence=0.98 map=(4.26, -0.51) range=4.08 m`, then `[MEMORY] LANDMARK_CONFIRMED L-0001 RED_TANK at (4.26, -0.51)` | PASS |
| A07 | Position estimation | Map-frame position plausible | Depth back-projection with TF at the image stamp. Errors vs world setup: S-0001 (0.84, 3.78) vs (0.8, 3.9); S-0002 (5.10, -2.57) vs (5.0, -2.6). The tank record (4.51, -0.44) is the fused visible surface of a 0.35 m-radius tank centred at (4.6, -0.55). Before the odometry fix, errors reached 1.2 m (`evidence_odom_slip`) | PASS |
| A08 | ML model | Trained model produces a navigation decision score | RandomForest (seed 42, val accuracy 0.887, macro-F1 0.854: `src/resq_ml_navigation/models/metrics.json`). Live: `[ML] FORWARD=SAFE(0.01) TURN_LEFT=BLOCKED(0.51) TURN_RIGHT=RESTRICTED(0.23)`. Used as a soft frontier penalty: `EXPLORATION_DECISION chosen=(-0.67,0.03); (0.8,-0.1) ML FORWARD=SAFE p_blocked=0.01` | PASS |
| A09 | Semantic memory | One record updated, not duplicated | `demo_004` `semantic_memory.json`: 1 RED_TANK record with `observation_count` 49 from 28 logged candidates (plus unlogged repeats); S-0001 fused from 8 observations. Unit: `test_memory.py` association tests | PASS |
| A10 | Persistence | JSON and map artifacts exist | `runs/demo_004/`: `semantic_memory.json` (schema_version 1, 46 visited poses, 7 routes, revision 127), `mission_summary.json`, `map.pgm`, `map.yaml` | PASS |
| A11 | Rescue outside radius fails | Confirmation fails | `scripts/check_rescue_gating.py S-0001` mid-mission (demo_003): `robot at (2.96, 1.60); distance 3.07 m` → `adapter: confirmed=False id='' reason='robot 2.93 m from survivor > assistance radius 1.20 m'`. Also in-mission: `RESCUE_REJECTED S-0001 {"attempt": 1, "reason": "robot 1.28 m from survivor > assistance radius 1.20 m"}`. After fa5eed6 the adapter takes the survivor position from semantic memory, not the request; `demo_008/gating_check.txt` (robot 2.2 m away): stored position, **spoofed robot position** and an unknown id all return `confirmed=False` (`robot 2.22 m from survivor > assistance radius 1.20 m`, same for the spoof; `survivor not in semantic memory`) | PASS |
| A12 | Rescue inside radius succeeds | Confirmation succeeds | `demo_004`: `RESCUE_CONFIRMED S-0001 {"confirmation_id": "LOCAL-SIM-CONF-0001", "reason": "SIMULATED: robot within assistance radius (0.94 m)"}`. The adapter is the labelled local simulation, not the organizer API | PASS |
| A13 | Status integrity | Survivor remains unrescued after failure | Same check: `survivor S-0001 status after: APPROACHING` (not RESCUED); memory logs `RESCUE_NOT_CONFIRMED_RECORDED` | PASS |
| A14 | Clue gating | No clue on failed rescue | Same check, and again in `demo_008` with the spoofed and unknown-id requests: `clues published during check: none`. In `demo_004`, `[CLUE] Released C-0001 ... after LOCAL-SIM-CONF-0001` appears only after the confirmation | PASS |
| A15 | Clue resolution | Existing landmark record retrieved | `demo_006`: `C-0001 SEARCHING: BESIDE RED_TANK L-0001 stored at (4.27, -0.48), first seen t=1.5s, created at memory revision 2; 3/8 viewpoints free on current costmap` → viewpoints → `viewpoints searched; exploring unmapped part of clue region (r=4.0 m)` → S-0003 found and rescued → `C-0001 RESOLVED: survivor S-0003 rescued within 2.5 m of landmark` (same chain in `demo_007`). `demo_004`: `[MEMORY] Landmark L-0001 retrieved; first seen t=0.7s (revision 1)`; `CLUE_RESOLVED_TO_LANDMARK C-0001 {"landmark_id": "L-0001", ..., "clue_received_at": 61.212, "landmark_predates_clue": true}` | PASS |
| A16 | Unknown landmark | Clue pending; robot explores | `test_fsm.py::test_clue_pending_landmark_explores_then_retries_on_landmark_update`, `test_resolver.py` PENDING_LANDMARK cases. Not reached live: the demo clue's landmark is always seen before the first rescue | PASS (unit) |
| A17 | Ambiguity | No arbitrary silent selection | `evidence_ambiguous_phantom`: `[CLUE] C-0001 AMBIGUOUS: 2 plausible RED_TANK landmarks: ['L-0001', 'L-0002']` → `CLUE_AMBIGUOUS`; the clue was deferred and re-evaluated, never resolved to one of them. The second record was caused by the odometry fault, but the behaviour on two candidates is what A17 tests. Unit: `test_ambiguous_clue_is_not_silently_resolved` | PASS |
| A18 | Revisit | Robot navigates to stored location | `demo_004`: `PROCESSING_CLUE -> REVISITING_LANDMARK: revisiting remembered RED_TANK`; `[NAV] REVISIT goal (3.34, 0.41) ref=C-0001`; `REVISITING_LANDMARK -> SEARCHING_CLUE_REGION: at clue search viewpoint`; summary `"revisit_reached": true` | PASS |
| A19 | Blocked route | Replanning or safe failure | `scripts/obstacle_test.py full` after demo_005: a wall across the corridor at x=1.6. Nav2 ran recoveries (spin, costmap clear), then `failed to plan ... Aborting`; `result status=6 (ABORTED) after 32s; robot at (3.34, -0.47)` with no contact. Mission level (demo_002): `ROUTE_BLOCKED C-0001 {..., "reason": "Nav2 failed after retries on current costmap"}` then alternate viewpoints and `RETURNING_TO_BASE -> SAFE_STOP: cannot reach base` | PASS |
| A20 | Survivor verification | Actual camera detection required | Confirmation is requested only after a fresh detection: `camera re-detected survivor during approach` or `fresh camera detection at approach pose`. Without one: `VERIFY_FAILED S-0002 survivor not re-detected after local search` (demo_003) → STALE, no rescue. `demo_007`: single-sighting S-0003 approached, `VERIFYING_SURVIVOR` timed out, record STALE with 1 observation, rescues stayed at 2. The clue search itself never confirms anything. Unit: `test_verify_timeout_does_local_search_then_stale` | PASS |
| A21 | Return to base | Robot navigates to base | `demo_004`: `RESOLVING_NEXT_TASK -> RETURNING_TO_BASE: all objectives complete (2 rescues)` → `RETURNING_TO_BASE -> MISSION_COMPLETE: returned to base`; summary `"returned_to_base": true, "final_distance_to_base_m": 0.24` | PASS |
| A22 | Timeout | Return-to-base on timeout | demo_002 and demo_003: `EXPLORING -> RETURNING_TO_BASE: time budget reached at t=780s (reserving 120s to return)` (timeout 900 s, buffer 120 s); open clues marked `UNRESOLVED: mission returning: time budget reached` | PASS |
| A23 | Reproducibility | Documented commands recreate the demo | demo_004 to demo_011 were each launched in a fresh container with the command above. All reached MISSION_COMPLETE within 0.24 m of base; demo_004–007, demo_010 and demo_011 rescued both survivors, demo_008 and demo_009 only one (bugs found and fixed in review, see run table). With all fixes, demo_010 and demo_011 gave the same result (2/2, clue-led, 224 s and 214 s). World layout and ML seed are fixed; Nav2/SLAM timing is not deterministic, so paths and timings differ between runs | PARTIAL |

## Known gaps

- In demo_004 and demo_005 ordinary exploration found the second survivor before the clue search did: the viewpoints
  around the tank are in the corridor and cannot see into room C. With the clue-region focus (b087082, 12c53cb),
  demo_006 and demo_007 found it through the clue.
- The clothing filter (c9a1b52) is unit-tested; no blue blob was in view in demo_007–011, so it has not fired live yet.
- The final code has two full runs (demo_010 at 703e3fa, demo_011 at ae6a18f), both 2/2. Two runs show the result
  repeats on this machine, not a success rate.
- A16 is covered only by unit tests.
- The rescue adapter is the local simulation (`LOCAL-SIM-CONF-*`, reasons prefixed `SIMULATED`). The organizer API is
  not implemented (`OrganizerRescueAdapter` raises `NotImplementedError`).

## Generated worlds

Measured on 2026-12-16 with `scripts/eval/run_batch.py` (method, metrics and limits: `docs/evaluation.md`). Worlds come
from `random_world.py` seeds 1 and 2 (seed 1 is `dim`, spine corridor, 4 survivors; seed 2 is `dusk`, spine corridor,
2 survivors). Descriptive only: **n = 4 missions on 2 worlds**, one variant (`ml_on`), one machine, a dirty working
tree (the code under test was not yet committed). No significance claim is made. The contact sensor was proven live
before these runs (`scripts/eval/contact_self_test.sh`: three `PASS`). The robot's published brief for each run holds
only the time limit, an unknown survivor count and the clue texts. Wall time was 10.8 to 15.2 min per mission.

**Sensed contacts are 0 in all four runs, but that covers the chassis and the two wheel guards only (nothing lower than
about 6 cm is sensed).** Wheels, casters and the 2 cm collision plate under each person are not sensed. From the
recorded SLAM poses (estimate: median spacing 3.0 s, largest gaps 60 to 83 s, uncertainty about 0.1 m), a wheel very
likely crossed survivor_2's plate in all three rw_0001 runs (gap -0.045 m); rw_0002 shows none. "Disc" is the gap from the
robot outline (chassis plus guards) to the 0.30 m keep-out disc around a person, "legs" the gap to the modelled legs
(6 to 40 cm height only; never below 0, where 0 means the outline overlaps them); disc gaps are negative inside. Read the 0 as "no chassis or guard contact", not "no collision".

| Run | World | Outcome | Rescued | False rescues | Clues (all RESOLVED) | Clue-directed goals sent | Sensed contacts | Est. wheel passes (of survivors) | Min gap to disc / legs | Largest pose gap | Returned | Mission time | Coverage |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `ev_smoke_rw_0001_ml_on` | rw_0001, dim | completed | 4/4 | 0 | 2 | 0 of 2 | 0 | 1 of 4 | -0.042 / 0.064 m | 68 s | yes | 617 s | 0.96 |
| `ev_accept_rw_0001_ml_on` | rw_0001, dim | completed | 4/4 | 0 | 2 | 0 of 2 | 0 | 1 of 4 | -0.112 / 0.002 m | 63 s | yes | 601 s | 0.97 |
| `ev_accept_rw_0002_ml_on` | rw_0002, dusk | completed | 2/2 | 0 | 1 | 0 of 1 | 0 | 0 of 2 | 0.069 / 0.150 m | 60 s | yes | 623 s | 0.97 |
| `ev_block_rw_0001_ml_on` (box 1.0 x 0.3 m spawned at 60 s) | rw_0001, dim | completed | 4/4 | **1** | 2 | 0 of 2 | 0 | 1 of 4 | -0.017 / 0.067 m | 83 s | yes | 854 s | 0.97 |

Leg overlap is false in all four runs and all four leg gaps are above 0, but accept 1's 0.002 m is within the 0.1 m
uncertainty, so contact cannot be ruled out. The modelled legs cover 6 to 40 cm height only.

- **No clue was followed.** No revisit or clue-region goal was sent in any of the four missions: exploration reached
  each clue's target first, so "clue RESOLVED" means the target was rescued inside the clue region, not that the clue
  steered the robot. These runs say little about clue following. In every case the target was rescued after the
  release (no stale clue, no mismatch).
- `ev_block_rw_0001_ml_on` is **not a success** by the scorer's definition: a fifth survivor record (S-0005) was
  rescued at (3.54, 1.47), 0.44 m from the true yellow tank and 2.1 m from the nearest person. The same record
  appeared in the other two rw_0001 runs and was marked STALE there when it was not re-detected during the approach.
  This is a person-detector false positive on a tank that the confirmation gate does not stop
  (`docs/safety_and_ethics.md`); it is reported, not fixed. In that run the box did obstruct the robot: the explorer
  chose the goal (-0.01, 8.54), just beyond the box, got 3 failed plans and repeated "collision ahead" stops, and the
  goal timed out. The nearest recorded pose of the robot centre to the box edge is 0.33 m (t = 812 s, SLAM pose). The
  mission ended through the time budget at t = 780 s rather than by finishing exploration (854 s against 600-620 s
  without the box).
- Failed navigation goals (summary plus log lines) in the four runs: 3, 3, 1 and 7. The sensed contact count of 0 is a
  measured 0: the sensor was advertised in every run and the logger saw no contact message.
- Evidence copies: `docs/evidence/eval_accept/`, `eval_smoke/`, `eval_block/` (with `blockage.json`).
- A first attempt of the `smoke` batch crashed after 5 s because `scripts/eval/container_entry.sh` used `set -u` with
  the ROS setup scripts. That was a defect in the tooling, not a mission result; its files are kept outside the
  batch as `runs/eval/discarded_smoke_entry_script_bug` and the batch was run again after the fix.


## Person evidence rule (bug A: false rescue of a tank), runs after the change

Rule: close person detection (camera within 2.5 m) at most 10 s old on arrival, contrary count below 3
(`docs/assumptions_and_limitations.md`). Bug B (stuck places) is not fixed in these runs. Raw files are in `runs/`.

| run | what | result |
|---|---|---|
| `fix_default` (original map, `launch_demo.sh`) | MISSION_COMPLETE, 521 s, returned to base | 2/2 rescued, no false rescue; last close detection 1.5 s and 0.2 s before the request; 4 planner failures, 1 goal timeout, no long stall |
| `ev_fix_block_rw_0001_ml_on` (`--batch fix_block`, box at 60 s) | completed, 768 s, returned to base (before: time budget) | 4/4 rescued, `false_rescues` 0. The false record S-0004 (3.61, 1.56) was refused: never seen within 2.5 m (closest 3.44 m), contrary count 6, ended STALE. Last close detection before the request 2.0, 1.0, 1.7, 2.6 s; largest gap between close detections 1.8 s (full-rate recording `detections.csv`) |
| `ev_fix_new3_rw_0003_ml_on` (`--batch fix_new3`) | completed, 620 s, returned to base | 2/2 rescued, 0 false rescues; last close detection 1.0 s and 0.8 s before the request; clue C-0001 `stale_at_release` (goal sent, closed UNRESOLVED); 4 failed goals. Full-rate recording failed (recorder started before the topic existed); ages come from memory |

Unit tests: 332 in the final run (327 right after this change: 310 before + 17 new; 5 more came from other work in resq_simulation). New tests fail on the old code (7 + 7 + 1; two guard tests pass on both).
One existing test (`test_verify_failure_allows_bounded_requeue`) was changed: its re-located record now says it was
seen only from far away (`last_close_seen=0`), which keeps its meaning under the new rule.

### Wedge measurement (plan step 0.2), original map, robot in the slot between blue_container and the north wall

Goal A (10.49, 4.51) then goal B (8.0, 2.0); five trials per launch. Variants were applied by mounting a modified copy of
`nav2_params.yaml` read-only; the values were read back from the running nodes (`ros2 param get`, costmap `info.resolution`).
Baseline: 4 of 5 trials stuck in each of two launches (one launch without contact sensor); the fifth freed the robot
after 0 s / 70.8 s. P1 (`failure_tolerance` 2.0 s): 0 of 5 freed. P1+P2 (local costmap 0.025 m): 0 of 5 freed.
No contact was sensed in any trial window (chassis and wheel guards only; the sensor was proven with a positive control).

Fix round 1 (age measured from the approach start instead of from arrival): in `runs/review_live_001` the genuine S-0002 was
accepted at 8.8 s after its only close sighting (0.63 m, during a Nav2 recovery spin). At 10.1 s the first rule sent it to
VERIFYING and STALE. New rule: accepted at any arrival time if the close sighting was made during the approach. Host
unit tests (mission manager): 83 passed. Not re-run in missions.
