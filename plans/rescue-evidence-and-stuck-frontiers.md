# Plan: rescue evidence, stuck frontiers, distance to people

Three runtime bugs found by the random-world runs.

- **Part 1 (steps A and B)**: false rescue, and time lost at stuck places. Implement and review this first.
- **Part 2 (step C)**: the robot drives too close to people. Separate change, started only after Part 1 is accepted.

This plan was written from source, logs and run files only. Nothing was executed. Claims about Nav2 internals marked
**[check]** come from general knowledge, not from this repo, and the coder confirms them first.

Rules that stay: no model training, no new dependencies, ROS-free cores with unit tests, thin nodes, the FSM never
blocks, one authority per fact, RESCUED only through the rescue adapter, no truth file in runtime code, one simulation
at a time, never touch containers named `*envsync*`, stop only containers you started.

---

## 1. Root causes

### Bug A: false rescue (S-0005 in `runs/ev_block_rw_0001_ml_on`)

1. `src/resq_mission_manager/resq_mission_manager/fsm.py:671`: on arrival the FSM asks for confirmation if
   `last_seen > approach_started`. It does not ask from how far away, or how long ago. S-0005 was last seen as a person
   at sim 602.0 from 3.84 m (confidence 0.47), about 15 s before arrival. It was never seen as a person from closer.
2. `fsm.py:275` has the same gap in VERIFYING: any detection after arrival counts, from any range.
3. Nothing uses contrary evidence. On the way in, YELLOW_TANK was detected at 0.98 from 3.10, 2.64 and 1.99 m, 0.45 m
   from the record. Memory (`memory_node.py:110-115`) files people and landmarks separately and never compares them.
4. `src/resq_perception/resq_perception/perception_node.py:147` with `vision.py:156`: the rule "three people seen here,
   so this blob is legs" counts person detections from any range. The far false detections therefore suppressed two of
   the tank sightings. The others passed only because the offset (0.42-0.45 m) was just over the 0.4 m radius.

### Bug B: time lost at stuck places

The brief says Nav2 could not reach the places. That is only part of it. There are two causes.

**B1. The robot itself was wedged (most of the lost time).** In `runs/rwe_default`, every goal that failed between sim
262 and 725 s started from the same pose, (10.25, 4.51): the 0.725 m slot between blue_container (y up to 4.2) and the
north wall (inner face 4.925). The planner errors name the start ("failed to plan from (10.25, 4.51)"), and after the
robot got out it drove normally. The same happened in `gen_dusk_001` (433-581 s, same slot) and in the block run at
(0.51, 9.97), beside the dropped box (passage 0.745 m).
- Entry: `src/resq_exploration/resq_exploration/frontier.py:101-107` (`has_clearance`) ignores unknown cells. The
  container's back edge was not mapped yet, so the goal (10.49, 4.51) passed. `explorer_node.py:388-396` never checks
  the goal again when the edge appears on the map.
- No exit: needed half width = radius 0.24 + costmap padding + one 0.05 m cell + pose noise, about 0.31-0.37 m. The slot
  offers 0.31-0.41 m. Lethal cells flicker in and out of the footprint, the controller gives up after
  `failure_tolerance: 0.3` s (`src/resq_bringup/config/nav2_params.yaml:28`), then spin and backup refuse
  ("Collision Ahead"), and the cycle repeats.
- Hang: the recovery loop keeps the Nav2 goal alive, so only the explorer's flat 90 s limit ends it
  (`explorer_node.py:372`). The failure is then booked on the target (`explorer_node.py:365,376`), so good frontiers
  are given up because of where the robot stood.

**B2. Some goals really are out of reach.** In the block run (-4.21, 10.65) cost about 90 s on its last try alone. From
(-2.80, 11.87) the planner failed there about ten times, then planned at once to another place. The goal is 0.26 m from
the green container's real side, and the pocket behind it is entered through gaps of 0.36 and 0.755 m. Our test accepts
it because `has_clearance` ignores unknown cells and `coverage.py:244-260` counts them as passable at 0.25 m.

**Order and text.** `explorer_node.py:229-238` plans camera views only when no frontier is usable at all, so a frontier
that already failed is retried before useful view goals. `explorer_node.py:271-272` reports counts only,
`mission_node.py:170` drops the detail, and `fsm.py:248` then says "no reachable frontiers".

**Temporary or permanent?** The block run shows both. The planner failed for about 54 s on the way to S-0004, and the
robot then got there. The box passage was passed slowly, but the pocket never opened. A few failures do not prove a
place is closed, so the retry round stays.

---

## 2. Design

### A. Evidence rule

| Item | Value | Why |
|---|---|---|
| Close person detection | camera to detection <= 2.5 m | Closest false person in all runs: 3.50 m (margin 1.0 m). Genuine rescues have logged detections at 0.61-1.62 m, two at 2.00 and 2.49 m (the log is throttled over all labels, so closer ones were hidden). At 2.5 m a standing person fills the frame, so detail is resolved. |
| Maximum age on arrival | 10 s | Logged gaps of genuine rescues: 0.7-4.3 s, and 6.1 and 8.9 s in the two throttled cases. S-0005: 15 s. |
| Contrary evidence | landmark detection, confidence >= 0.75, range 1.0-2.5 m, within 0.6 m of the record, no PERSON for that record in the same frame | S-0005 offset was 0.42-0.45 m. Below 1 m legs can look like a blob. |
| Contrary limit | 3 net frames refuse the rescue | +1 per contrary frame (cap 6), -1 per close person detection (floor 0). A real person beside a tank is detected in most frames, so the count stays near 0 and recovers quickly. |

- **Memory owns the facts.** `SurvivorRecord` gets `last_close_seen` and `contrary_count`. The FSM only compares them.
- **Too strict costs time, not a survivor.** Refusal goes to the existing VERIFYING, local spin, STALE path. A later
  detection still re-opens the record.
- Contrary evidence never stops an approach and never blocks `SURVIVOR_RESEEN`. Otherwise a person first seen from far
  away could be lost.
- After evidence was accepted once and the adapter refused on distance, the second try does not need new close evidence
  (the camera sees only legs there), but contrary >= 3 still refuses.
- **Legs rule:** person detections count only if they were made from at most 1.5 m further away than the blob is now.
  Far false persons then cannot hide a close landmark. Real legs at 0.8 m still have detections from under 2.3 m.
- Rejected: two or more close detections (`gen_003` S-0002 was first seen at 0.61 m, 0.7 s before arrival); changing
  the adapter.
- Left over: one false person detection from close up, on something that is not a landmark, would still be accepted.

### B. Stuck places

1. **Nav2 parameters, after measurement (step 0.2):** P1 `failure_tolerance` 0.3 to 2.0 s (the robot stands still while
   the controller reports a collision, so this adds no motion). Only if needed, P2 local costmap `resolution` 0.05 to
   0.025. Never reduce `robot_radius`.
2. **Re-check the active frontier goal** each second with the existing clearance rule. If the newest map shows an
   obstacle too close, drop the goal and pick again. No new threshold; a 0.9 m door keeps 0.45 m at its centre.
3. **No-progress limit:** less than 0.5 m moved in 40 s ends the goal as a failure (Nav2's progress checker takes 20 s,
   plus one spin and one wait). The 90 s total stays. Worst case for one motionless place: 2 rounds x 3 tries x 40 s =
   240 s instead of 540 s, with other work in between.
4. **Blame the robot, not the target:** if two different goals (0.8 m or more apart) fail in a row and the robot moved
   less than 0.3 m, it is stuck. Emit `ROBOT_STUCK` once, do not emit `ROUTE_BLOCKED` for these, and once the robot is
   1 m away forgive those failures. Each place is forgiven this way at most once, so exploration still ends.
5. **Order:** untried frontiers, then view goals (finite: 3 attempts per cell), then frontiers that failed before.
6. **Honest text:** the completion detail names each given-up place (x, y, tries, seconds spent) and where the robot was
   stuck. The FSM puts that detail in the return reason.
- Rejected: larger goal clearance or a slot filter (could drop real doors); a separate `cmd_vel` escape node; treating
  unknown cells as blocked (earlier review rounds showed it drops doorways).

### C. Distance to people (Part 2)

See section 5.

---

## 3. Part 1 steps

### Step 0. Measure first

0.1 **Baseline.** Run the unit tests and the simx cases (section 4) on the unchanged tree and keep the output. The test
count was 286; note the real one, other work is in progress.

0.2 **Wedge trial** on the original map, for P1 and P2. Start `scripts/launch_demo.sh wedge_<variant>_<n>`. When
exploration has started, `docker exec` into that container, stop only the `mission_node` process (the launch file has
no exit handler, so the rest stays up) and call `/resq/exploration/enable` with `false`. Send `navigate_to_pose` to
(10.49, 4.51), then to (8.0, 2.0) or another place you confirmed is open. Record the seconds from the second goal until
the robot is 1 m away. Five repeats per variant: baseline, P1, then P1+P2 only if P1 fails.
- Pass: median under 20 s, none over 60 s, no controller "loop rate" warnings beyond baseline.
- If the baseline does not wedge in 5 tries, say so and use the block run as the test instead.
- If neither variant passes, keep the parameters, do the explorer steps, and report it.

0.3 **Evidence at full rate.** During the block run of section 4, record `/resq/detections` without throttling
(`ros2 topic echo --csv` inside the container, into that run's directory). Before freezing 2.5 m and 10 s, list for each
genuine rescue the last close detection and its age on arrival. If any genuine gap is over 7 s, report before changing
the number.

### Step A1. `src/resq_interfaces/msg/SurvivorRecord.msg`
Add `builtin_interfaces/Time last_close_seen` (zero = never) and `uint32 contrary_count` at the end, each with a comment.

### Step A2. `src/resq_semantic_memory/resq_semantic_memory/memory.py`
- `SurvivorRecord`: add `last_close_seen: float = 0.0` and `contrary_count: int = 0`. Defaults keep old files loadable.
- `MemoryConfig`: add `close_range_m` 2.5, `contrary_min_range_m` 1.0, `contrary_radius_m` 0.6,
  `contrary_min_confidence` 0.75, `contrary_cap` 6.
- `associate_survivor`: for a new or updated record (not RESCUED), if the observation has an `observer` within
  `close_range_m`, set `last_close_seen` and lower `contrary_count` by 1, not below 0.
- New method `note_contrary(obs)`: apply the table in section 2 to the nearest record that is not RESCUED. "Same frame"
  means `record.last_seen == obs.stamp`; perception publishes people before landmarks with one stamp. Return the record
  if its count changed, else `None`.

### Step A3. `src/resq_semantic_memory/resq_semantic_memory/memory_node.py`
- `on_detection`: after the landmark update, call `note_contrary` and publish the survivor record if one is returned.
- `survivor_msg`: fill the two fields. `__init__`: read the new parameters.

### Step A4. `src/resq_mission_manager/resq_mission_manager/fsm.py`
- `MissionConfig`: add `person_evidence_max_age_sec` 10.0 and `max_contrary_count` 3.
- New helper `_evidence(now, since)` returning (ok, text). Missing fields mean no evidence; never fall back to
  `last_seen`. The text gives age and contrary count.
- `on_nav_result` (671): require close evidence no older than the limit and contrary below the limit. If
  `confirm_attempts > 0`, check only contrary. Otherwise go to VERIFYING as today, with the text in the reason.
- `_update_current` (275): require `last_close_seen >= arrival_time` and contrary below the limit.
- Put the text in the reasons of the confirmation request and of `VERIFY_FAILED`.

### Step A5. `src/resq_mission_manager/resq_mission_manager/mission_node.py`
Pass both fields in `on_survivor`; read the two parameters.

### Step A6. `src/resq_perception/resq_perception/vision.py` and `perception_node.py`
- `near_people`: people become (x, y, range). New arguments `blob_range` and `max_extra_range_m` 1.5; count only entries
  whose range is at most `blob_range + max_extra_range_m`.
- `perception_node.py:136,147`: store the range that `locate` returns and pass the blob's range.

### Step B1. `src/resq_bringup/config/tools/derive_params.py` and `src/resq_bringup/config/nav2_params.yaml`
Apply only what step 0.2 adopted, by the same hand edit in both files. Do not regenerate the YAML: the installed
defaults may have changed. Give the measured reason in a comment in `derive_params.py`.

### Step B2. `src/resq_exploration/resq_exploration/explorer_node.py`
The simulator and the tests build this node with `__new__` and replace `send`. **All new attributes therefore need
immutable class-level defaults, and per-goal state must be keyed on `(goal_xy, goal_sent_at)`, not set in `send`.**
- Parameter `stall_timeout_sec` 40.0.
- `check_active_goal`: (a) for a FRONTIER goal, if `has_clearance` at the goal cell no longer holds, call
  `blacklist.reached` (a repeat counts as a failure, so this is bounded), cancel and return; (b) add the no-progress
  limit. Log it as "goal timed out: no progress ...": `scripts/eval/score.py` counts `timed out`.
- One helper `goal_failed(xy, kind, reason)` for the failure branches of `on_goal_response`, `on_result` and
  `check_active_goal`. It does what each does now, and also tracks seconds and tries per place and the stuck rule.
- `step`: choose the first frontier with no failures. If there is none, try `plan_view`. Then take the failed ones. Once
  the robot is 1 m from the stuck pose, apply the one-time forgiveness.
- Completion text: keep "no usable frontier" and "given up" (tests read them). Append up to 5 given-up places and the
  stuck poses, then "and N more".

### Step B3. `fsm.py`, `mission_node.py`
- `on_exploration_complete(now, robot_xy, detail="")` stores the detail. `_next_task` (248) uses
  `exploration finished: <detail>` when there is one, else the present text. Clear it where `exploration_complete` is
  reset. Do not parse the string.
- `mission_node.on_event` (170) passes `msg.detail`.

### Step B4. `src/resq_bringup/config/resq.yaml`
Add the new parameters to `mission_manager`, `semantic_memory` and `frontier_explorer`, each with a short comment.

### Step T. Unit tests (write first; they must fail on the old code, except those marked *guard*)

`src/resq_mission_manager/test/test_fsm.py`. The helper `survivor()` gets `last_close_seen` (default: same as
`last_seen`) and `contrary_count=0`, so existing tests keep their meaning.
- S-0005 replay: last person detection 15 s before arrival from 3.84 m. No confirmation request; VERIFYING, then STALE.
- Evidence fresh but contrary count 3: refused. Count 2: accepted.
- A far detection during VERIFYING does not confirm; a close one does.
- *guard*: person first seen at 0.61 m, 0.7 s before arrival, is accepted.
- *guard*: after a distance refusal the second try needs no new close evidence.
- Records without the new fields are not accepted.
- Completion detail with a given-up place appears in the return reason, without "no reachable frontiers".

`src/resq_semantic_memory/test/test_memory.py`
- S-0005 sequence (23 persons down to 3.84 m, then tanks at 3.10, 2.64 and 1.99 m, then 2 Hz below 2.5 m):
  `last_close_seen` stays 0 and the count reaches 3.
- Real person 0.6 m from a tank, both detected in most frames: count stays below 3.
- Person detected only between 1.2 and 2.4 m: `last_close_seen` is set and stays.
- Person hidden by a tank, then visible: the count falls again.
- A RESCUED record is not changed by contrary evidence. *guard*: an old JSON file without the fields loads.

`src/resq_perception/test/test_vision.py`
- Three persons seen from 4 m do not suppress a blob at 2 m. Three seen from 2 m do suppress one at 0.8 m. Update the
  existing test at lines 191-194 to the new tuple.

`src/resq_exploration/test/test_explorer_node.py`
- A goal that hangs with a motionless robot ends after 40 s; a robot that keeps moving is not stopped before 90 s.
- A hanging frontier plus an open view goal: the view goal is sent before the second try.
- A new wall 0.2 m from the active goal: the goal is dropped, with no failure the first time.
- Two different goals fail at one pose: one `ROBOT_STUCK`, no `ROUTE_BLOCKED`; after 1 m of motion both are tried again;
  a second time they are not forgiven.
- One goal that fails repeatedly is not `ROBOT_STUCK`.
- *guard*: everything always fails: exploration still ends. *guard*: a door that opens later still gets its retry.
- The completion detail contains the coordinates of the given-up place.

### Step D. Documentation
- `docs/interfaces.md`: the two message fields, event `ROBOT_STUCK` (JSON: x, y, failed_goals), completion detail.
- `docs/assumptions_and_limitations.md`: evidence rule with margins and what is left over; legs rule; no-progress limit;
  order; stuck handling.
- `docs/troubleshooting.md:11`: the row still says `approach_started < last_seen`; correct it.
- `docs/architecture.md`: memory owns the person evidence.
- `docs/acceptance_matrix.md`: every run of section 4, including failures. `docs/evidence/README.md`: links.

---

## 4. Part 1 acceptance

Run from `/Users/anubhavkayal/iitb-26`. Report **every** result, whatever it is. A failed run stays in the table; a
repeat needs a new batch name.

1. `scripts/run_unit_tests.sh`: exit 0, no failures, count = baseline + new tests. Show that the new tests fail on the
   old code.
2. `scripts/build.sh`: exit 0.
3. simx, with `/private/tmp/claude-501/s/634390556977/scratchpad` as `S`:
   - `bash $S/rev3/runall.sh`, then `python3 $S/rev3/sum.py $S/rev3/out_*.txt`. Pass: **0 buildings with unmapped
     rooms** and every case `done=True`. Copy the old `out_*.txt` first and report the change in median time.
   - `cd $S/rev && python3 ../rev3/r3_term.py` and `python3 ../rev3/r3_term_nomove.py`. Pass: all `done True`. The case
     "same, all goals time out at 90 s" took t=1943 before; it should fall.
   - If the simulator needs a change to run, do not edit it silently: report it.
4. Original map: `scripts/launch_demo.sh fix_default`. The launch does not exit by itself: wait for
   `runs/fix_default/mission_summary.json`, then stop only that container. Pass: MISSION_COMPLETE, 2 of 2 rescued, no
   false rescue, no period over 120 s in which goals fail and the robot moves less than 0.5 m.
5. Seed 1 with the box: `python3 scripts/eval/run_batch.py --batch fix_block --seeds 1 --block-at 60`.
   Pass: `false_rescues` 0, 4 of 4 rescued, S-0005-like candidates end STALE or are never created.
   Report how the mission ended (time budget before) and the seconds spent on given-up places.
6. New seeds: `python3 scripts/eval/run_batch.py --batch fix_new --seeds 3,4,5`.
   Pass: `false_rescues` 0 in all. For every survivor that was detected but not rescued, quote the log lines and say
   whether the new rule refused it. One genuine refusal caused by the rule is a stop: report it, do not tune to that seed.
7. No truth in runtime code: the existing test for `truth.json` in `src/resq_*` passes.

Stop and report instead of adjusting thresholds if 5 or 6 fails.

---

## 5. Part 2: Bug C, distance to people

### Cause
Nothing in navigation knows where people are. Costmaps hold only LiDAR hits (`nav2_params.yaml:81-147`), so the legs
count as a thin obstacle and the 2 cm plate is invisible. In seed 1 the frontier at about (-4.21, 10.65) draws the robot
between survivor_2 (-2.53, 11.26) and the north wall: in the smoke run it passed (-2.35, 11.79), 0.56 m from the
person's centre. There was room: the wall's inner face is at y 12.43, so 0.86 m was possible. The estimate puts a wheel
0.045 m inside the plate edge in all three runs. These are SLAM poses, partly interpolated, not measured contacts.

### Required distance
Farthest plate corner from the person's centre 0.37 m + wheel reach 0.215 m = 0.59 m. **Stated minimum: robot centre
at least 0.60 m from a person, wherever a route that wide exists.** The stored position is the person's front surface
(0.1-0.2 m off; mean error 0.13 m), so planning aims for more.

### Design: a soft cost ring from memory
- `semantic_memory` publishes a small mask around every person it holds. Nav2's own `KeepoutFilter` adds it to the
  **global** costmap. Mask: 90 of 100 up to 0.65 m, falling linearly to 0 at 0.95 m, `-1` elsewhere.
- **Never 100, so never a hard block.** At 90 the planner pays about 4.7 times the normal cost per metre: it takes a
  detour of a few metres if there is one, and drives through if there is none. A person in a doorway or corridor
  therefore cannot seal it, and neither can a false or STALE record.
- **All records count, whatever their status.** STALE also means "not seen for 300 s", and that person may still stand
  there. A false record costs a small detour.
- **Bug B:** the explorer's reachability test uses `/map`, not the costmap, and the planner never sees these cells as
  occupied, so no frontier becomes unreachable. Paths may get a little longer.
- **Approach stays compatible:** goal 0.75 m from the record + 0.25 m goal tolerance = 1.00 m, inside the 1.2 m
  assistance radius. The second try at half that distance (0.375 m, `fsm.py:364`) would put a wheel on the plate. It
  becomes 0.65 m; + 0.25 m = 0.90 m, still inside 1.2 m. The adapter does not change.
- Clue viewpoints already need cost under 50 (`resolver_node.py:94`), so they move away from people by themselves.
- Rejected: marking people as obstacles (a false record could close a door); a filter on the local costmap (a soft cost
  changes nothing there, because the controller and recoveries react only to lethal cells); a second static layer (it
  may resize the global costmap).
- Not covered: in a passage with no wider route the robot still passes close; backup and spin recoveries ignore the
  ring; a person not detected yet has no ring.

### Steps
C0. **Check Nav2 first**, in the container: `ros2 interface show nav2_msgs/msg/CostmapFilterInfo`, the header
`keepout_filter.hpp` under `/opt/ros/jazzy/include`, then a live test with a hand-made mask. Confirm **[check]**:
(1) both topics are read as transient local; (2) values 1-99 become a scaled cost below 253; (3) `-1` leaves the cell
alone and a `0` might turn unknown into free; (4) a missing mask only warns and does not stop Nav2; (5) a changed or
removed ring appears in `/global_costmap/costmap` within about 3 s, also outside LiDAR range (the map updates every 2 s);
(6) the cost survives "clear costmap". If (2), (4) or (5) fails, stop and report; do not build another mechanism.

C1. New file `src/resq_semantic_memory/resq_semantic_memory/people_mask.py`, no ROS: people positions in, grid and
origin out (0.05 m cells, bounding box plus 1 m; a 1x1 grid of `-1` with no people). Where rings overlap, take the maximum.

C2. `memory_node.py`: publish `/resq/memory/people_mask` (`OccupancyGrid`) and `/resq/memory/people_mask_info`
(`CostmapFilterInfo`, type 0), both transient local. Once at start, then at most once per second and only if a person
was added or moved over 0.10 m. `package.xml`: add `nav2_msgs` (already in the image).

C3. `derive_params.py` and `nav2_params.yaml`: global costmap only, `filters: [people_filter]`, plugin
`nav2_costmap_2d::KeepoutFilter`, with the info topic. Same edit in both files.

C4. `fsm.py`, `mission_node.py`, `resq.yaml`: `min_person_distance_m` 0.65 as the lower limit of the retry distance.

C5. `explorer_node.py`, `coverage.py`: subscribe to `/resq/memory/survivors` (class-level default: empty tuple).
Frontier goals within 0.60 m of a person sort last through the existing `blocked` argument and are never removed. Pass
radius 0.60 - `clearance_m`, because `find_frontiers` adds the clearance. `plan_view` gets `avoid=()` and leaves out
view points within 0.60 m of a person, before the candidate limit is applied.

C6. Tests. Mask: below 100 everywhere, also where rings overlap; 90 at 0.5 m, 0 < value < 90 at 0.8 m, `-1` beyond 1 m;
a person in the middle of a 0.9 m door leaves no cell at 100; STALE and RESCUED people are included. FSM: the retry goal
is 0.65 m from the record. Explorer: a frontier beside a person is chosen last but is chosen; a view goal is not placed
beside a person.

C7. Docs: `docs/interfaces.md` (topics), `docs/safety_and_ethics.md` (distance, fallback, what is not covered),
`docs/assumptions_and_limitations.md`, `docs/architecture.md`, `docs/acceptance_matrix.md`.

### Part 2 acceptance
1. Section 4 items 1 to 3 again, same pass rules.
2. **Door not sealed (live):** set up as in step 0.2, then publish three PERSON detections in the middle of a doorway the
   robot has mapped, confirm the ring on the costmap, and send a goal through it. Pass: the goal succeeds.
3. `python3 scripts/eval/run_batch.py --batch people_block --seeds 1 --block-at 60` and
   `python3 scripts/eval/run_batch.py --batch people_new --seeds 1,3,4,5`. In each `.result.json`, `contact_estimate`:
   - `wheel_plate_passes` is 0 (before: 1 in each seed 1 run);
   - `min_body_clearance_m` is at least 0.05 for every survivor. For any lower value give pose and time and say whether a
     wider route existed. That number has an uncertainty of about 0.1 m, so state it as an estimate.
   - Cross-check with `python3 $S/rev_eval/plate.py <run ids>`, also on the three old runs.
4. Rescues and false rescues are no worse than in Part 1 on the same seeds. Report mission time and planner failures.
5. `scripts/launch_demo.sh people_default` on the original map: same pass rule as section 4 item 4.

---

## 6. Risks

| Risk | Handling |
|---|---|
| A genuine survivor is refused because the close view shows only legs | Spin and second approach remain; step 0.3 checks the real gaps; a refusal in the new seeds is a stop |
| P1 makes the robot wait 2 s longer at a real obstacle | It stands still meanwhile; the collision monitor is unchanged |
| P2 overloads the CPU | Only if P1 is not enough; compare loop-rate warnings |
| The 40 s limit cuts a slow but useful recovery | Counts as one of three tries; the retry round remains |
| Views before retries makes missions longer | simx times and mission times are compared |
| Quick random failures look like a stuck robot | The only effect is one extra chance per place |
| Keepout filter behaves differently in the installed Jazzy | C0 comes first and stops the work |
| Few runs | Results are descriptive; do not claim rates |

## 7. Not settled from files
- Whether P1 alone frees the robot (step 0.2).
- Full-rate person detections below 2.5 m (step 0.3); the logs are throttled.
- All **[check]** items (C0).
- Real wheel contact with a plate: the simulator does not record it, so only the pose estimate exists.

## 8. Out of scope
- Training or replacing models; detector thresholds; HSV ranges.
- `src/resq_rescue_adapter`, assistance radius, clue logic, `resq_ml_navigation`.
- Files of `plans/random-worlds-eval.md`: `src/resq_simulation`, `scripts/`, `src/resq_robot_description`, the launch
  file, world overlays. That work is in progress; its scorer is used as it is.
- `robot_radius`, planner or controller type, SLAM settings, frontier clearance 0.35, the retry round count.
- Slowing down near people, moving people, a second camera, sensing the plate.
- The viewer (the new fields and events are additions).
- Any constant fitted to a coordinate or seed named in this plan.
