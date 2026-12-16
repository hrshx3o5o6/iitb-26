# Plan: random worlds and evaluation

Goal: measured evidence of how RESQ behaves on worlds it was not tuned for, including its failures.

Implement after `plans/mission-generality.md` is merged. No training, no new dependencies. One simulation at a time.

## 0. Facts this plan relies on

| Fact | Where it comes from | Consequence |
|---|---|---|
| No world loads the Contact system | `generate_world.py` plugin list | A contact sensor is silent in `resq_disaster.sdf`. That file must stay byte-identical, so evaluation uses a separate copy of it (`resq_disaster_eval`) |
| The converter merges fixed-joint links into `base_footprint`. Merged collisions are named `base_footprint_fixed_joint_lump__<name>_collision`, and the Nth collision on the link gets suffix `_N` (the first has none) | sdformat 14 `parser_urdf.cc` | The sensor must list the merged names |
| If the sensor lists `base_link_collision`, the converter rewrites it to a name that does not exist. gz-sim skips unknown names without an error | same file; gz-sim 8 `Contact.cc` | A wrong name looks like "no collisions". A test and a live self-test are required |
| The Contact system publishes only while there is contact, at every physics step, with no rate limit | `Contact.cc` | A sensor on the wheels would publish at 250 Hz from floor contact. Do not put one there |
| Wheel collision spheres reach y = ±0.23 m; the chassis box only ±0.15 m | `resq.urdf.xacro` | A chassis-only sensor misses side scrapes. Step 4 adds wheel guards |
| Memory refuses a run directory that already has `semantic_memory.json` | `memory_node.py` | Interrupted runs must be moved aside before a rerun |
| 217 s of mission time took at most 433 s of wall time (`demo_014`) | run records | A 900 s mission can take about 30 min, so the wall limit is 45 min |

## 1. Files

Create:

| Path | Purpose |
|---|---|
| `src/resq_simulation/worlds/grid_check.py` | Geometry and reachability (numpy, cv2) |
| `src/resq_simulation/worlds/random_world.py` | Seeded generator and CLI |
| `src/resq_simulation/config/bridge_eval.yaml` | Contact topic bridge, evaluation only |
| `src/resq_simulation/test/test_random_world.py` | Generator and grid tests |
| `src/resq_simulation/test/test_contact_sensor.py` | Merged collision names; skipped if `xacro` or `gz` is missing |
| `src/resq_simulation/test/test_eval_tools.py` | Episodes, scorer, report and runner tests |
| `scripts/eval/contacts.py` | `ContactEpisodes` (no ROS) |
| `scripts/eval/contact_logger.py` | ROS node that writes `contacts.json` |
| `scripts/eval/contact_self_test.py`, `contact_self_test.sh` | Live check that the sensor works |
| `scripts/eval/spawn_blockage.py` | Mid-mission blockage |
| `scripts/eval/container_entry.sh` | Command run inside the mission container |
| `scripts/eval/run_batch.py` | Batch runner on the host, standard library only |
| `scripts/eval/score.py` | Scorer and report |
| `docs/evaluation.md`, `docs/safety_and_ethics.md` | Documentation |

Modify: `src/resq_simulation/worlds/generate_world.py` (refactor only), `src/resq_bringup/launch/resq_demo.launch.py`,
`src/resq_robot_description/urdf/resq.urdf.xacro`, `scripts/export_replay.py`, `README.md`, `docs/evidence/README.md`,
`docs/acceptance_matrix.md`.

Tests find sibling code by inserting `src/resq_simulation/worlds` and `<repo>/scripts/eval` into `sys.path`, using paths
relative to the test file. `run_unit_tests.sh` picks up `src/resq_simulation/test` without changes.

## 2. Steps

Run `scripts/run_unit_tests.sh` after each step. It must pass each time.

### Step 1. Prerequisite check

Read `docs/interfaces.md` and `src/resq_bringup/config/resq.yaml` as mission-generality left them. Confirm:

- `clue_resolver.landmark_types` lists all 8 labels.
- `target_rescues: 0` means unknown count.
- The directional relations accept a target within 30 degrees of the axis. If the accepted half-angle is smaller, set
  `SECTOR_DEG` (step 3) to that half-angle minus 10.
- A clue radius of `0` means "use the relation's default".

If either of the first two is false, stop and report it. If the last is false, write INSIDE clues with radius 3.0 instead of 0.

### Step 2. Refactor `generate_world.py`

Extract the world template from `world()` into this function. `world()` calls it with the current literals.

```python
def render_world(name, parts, ambient, background, diffuse, direction, plugins="") -> str
```

- `plugins` is inserted directly after the Sensors plugin line. The default adds no characters, not even a newline.
- Leave the constants, `box`, `cylinder` and `__main__` unchanged; `export_replay.py` uses the constants.
- Test: `generate_world.world()` equals the committed `resq_disaster.sdf` byte for byte.

### Step 3. Grid check and generator

**`grid_check.py`**

```python
@dataclass(frozen=True)
class Rect: x: float; y: float; sx: float; sy: float; yaw: float = 0.0   # full sizes
@dataclass(frozen=True)
class Disc: x: float; y: float; r: float
class Grid:  # Grid(xmin, ymin, xmax, ymax, res=0.05); .shape, .X, .Y (cell centres), .cell(x, y) -> (row, col) | None
def distance_to(shape, X, Y) -> np.ndarray               # exact distance to the edge, 0 inside
def free_mask(grid, shapes, inflate) -> np.ndarray       # True where distance > inflate for every shape
def component(grid, mask, xy) -> np.ndarray              # cells 4-connected to xy (cv2); all False if xy is not free
def geodesic(grid, mask, xy) -> tuple[np.ndarray, np.ndarray]   # 8-connected Dijkstra: distance (inf), predecessor index
def line_clear(shapes, a, b) -> bool                     # sampled every 0.05 m
def ring_hits(grid, reach, shapes, centre, radius, n=16) -> int # bearings that are reachable and have a clear line
```

**Constants in `random_world.py`**

`ROBOT_INFLATE = 0.30` (0.24 m Nav2 robot radius plus 0.06 m margin), `SURVIVOR_R = 0.30`, `SECTOR_DEG = 30`,
`MAX_ATTEMPTS = 300`, `TIME_LIMIT = 900.0`, `GENERATOR_VERSION = 1`.

**API**

```python
def generate(seed: int, lighting: str | None = None) -> WorldSpec
def baseline() -> WorldSpec            # resq_disaster geometry from the generate_world constants
def check(spec) -> list[str]           # problems; empty means valid
def clue_true(relation, target_xy, landmark_xy, radius_m, rooms, margin=0.0) -> bool
def blockage_site(spec, rng) -> dict | None
def to_sdf(spec) -> str
def to_mission_yaml(spec) -> str
def to_truth(spec) -> dict
def write_outputs(spec, out_dir) -> dict   # keys: sdf, mission, truth
```

`WorldSpec` is a dataclass: name, seed, attempt, lighting, sun_direction, family, orientation_deg, bounds, rooms, walls,
doors, obstacles (debris and pillars), landmarks, survivors, clues, blockage.

**Determinism.** The only random source is `random.Random(f"resq-world-v1:{seed}:{attempt}")`. Try attempts from 0 and
return the first for which `check` is empty. Raise `RuntimeError` after `MAX_ATTEMPTS`. Round coordinates to 2 decimals
when they are placed. Never iterate over a set.

**One attempt, in this order**

1. Family: `spine` (probability 0.7; corridor half-width from 0.9, 1.0, 1.1, 1.2) or `hall` (half-width from 1.6, 1.8,
   2.0, plus two pillars of radius 0.25 m and height 2 m on the centreline, one with x in 3-5 and one with x in 7-9).
2. Envelope before rotation: x from -1.5 to -1.5 + L, L from 12.0 to 14.0 in 0.5 steps. North and south room depth each
   from 3.5, 4.0, 4.5.
3. 1 to 3 rooms per side, 3 to 5 in total, each at least 3.0 m wide; redraw the cuts until that holds. With 4 or more
   rooms, seal one at random with probability 0.5 (no doors, nothing inside).
4. Doors: each unsealed room has one corridor door, width from 0.9, 1.0, 1.1, 1.2, with its centre at least 0.9 m from
   the room's side walls. Rooms at least 5 m wide get a second door with probability 0.4, centres at least 2 m apart.
   Each pair of adjacent unsealed rooms gets a connecting door with probability 0.4.
5. Survivors: `rng.randint(2, 5)`, in unsealed rooms only, never in the corridor. Centre at least 0.7 m from wall
   centrelines, 2.0 m from each other, 2.5 m from base, 1.0 m from door centres. Yaw is a multiple of 45 degrees.
6. Rank survivors by walking distance from base (farthest first). There are `n // 2` clues, for the `n // 2` farthest.
   For each, place one landmark in the same room, 1.2 to 2.4 m away.
7. Add landmarks in any unsealed room or the corridor until there are `max(n_clues, rng.randint(2, 4))`. Labels are
   distinct draws from the 8 allowed.
   - Tank: cylinder, radius 0.28-0.38 m, height 0.9-1.2 m.
   - Container: box 0.9-1.3 x 0.5-0.7 m, height 0.6-0.7 m, yaw 0 or 90 degrees.
   - Centre at least 0.65 m from walls, 1.5 m from base and other landmarks, 1.0 m from doors and survivors.
   - RGB: RED `0.8 0.05 0.05`, BLUE `0.05 0.15 0.8`, GREEN `0.05 0.6 0.1`, YELLOW `0.85 0.75 0.05`.
8. Debris: 2 to 5 boxes (sides 0.3-0.8 m, height 0.4-0.6 m, any yaw) or cylinders (radius 0.2-0.3 m, height 0.4-0.6 m).
   Centres at least 0.9 m from doors, 1.0 m from base, 0.9 m from survivors and landmarks.
9. Rotate all geometry about the origin by 0, 90 or 270 degrees. The robot always starts at the origin facing +X, so it
   may start facing a wall.
10. Clue text, after rotation. For each clue target and the landmark placed for it, list the relations in `NEAR, BESIDE, INSIDE, NORTH_OF, SOUTH_OF, EAST_OF, WEST_OF` that are true with
    margin, and pick one at random.
    - NEAR: radius 3.0, true distance at most 2.5.
    - BESIDE: radius 2.0, true distance at most 1.5.
    - Directional: radius 3.0, true distance at most 2.5, within `SECTOR_DEG` of the axis.
    - INSIDE: radius 0, same room.
    - The 0.5 m margin covers the robot storing surface points rather than centres.
    - BEHIND is omitted because it depends on the observer.

A placement that fails after 50 draws ends the attempt.

**Lighting**

| Preset | ambient | background | sun diffuse |
|---|---|---|---|
| day | 0.6 0.6 0.6 | 0.7 0.7 0.75 | 0.9 0.9 0.9 |
| dim | 0.45 0.45 0.45 | 0.45 0.45 0.5 | 0.65 0.65 0.65 |
| dusk | 0.3 0.3 0.3 | 0.2 0.2 0.25 | 0.4 0.4 0.4 |

Chosen uniformly unless given. Sun direction is (±0.3, ±0.2, -0.9) with random signs.

**`check(spec)`** rebuilds the grid from the final geometry and reports a problem unless all of these hold:

- The base cell is free at `ROBOT_INFLATE`.
- Every survivor has at least 4 of 16 bearings at 0.75 m (the approach standoff) that are reachable from base with a clear
  line to the survivor. Ignore the survivor's own disc in the line test.
- Every landmark has at least 4 of 16 such bearings at 1.3 m (the clue viewpoint distance).
- The spacing and wall rules from items 5 and 7 hold.
- Landmark labels are unique and every clue is true.
- The clue targets are still the farthest survivors on the full grid, in the same order.

`generate` enforces `check`. The baseline world is exempt: its tank stands closer to a wall than item 7 allows.

**Why the clues stay useful in any rescue order.** The adapter releases clue k after the kth rescue, whoever that is. The
robot goes to the nearest known survivor first, so far survivors tend to be rescued last. Far-first order with only `n // 2`
clues means clue k is out of date only if one of the farthest survivors was already among the first k rescues. For a random
order that chance is k/n, and no fixed order can avoid it completely. Each clue stays true about its place, and the scorer
reports stale clues separately. The number of clues also does not reveal the number of survivors.

**`blockage_site(spec, rng)`**

- Walk the shortest path from base to each survivor and take a point every 0.5 m, at least 2.0 m from base and 1.2 m from
  survivors.
- At each point try a wide box (0.3 m along the path, 1.0 m across) and a small box (0.5 x 0.5 m). Height 0.6 m.
- A candidate passes if, with the box added, every survivor still passes its check, and every previously reachable cell
  more than 1.2 m from the box centre is still reachable. This means the robot cannot be trapped either.
- Pick a random passing wide box, else a random passing small box, else `None`.
- Result: `{"x", "y", "yaw", "sx", "sy", "sz", "kind": "wide"|"small"}`.

**Outputs** for `--seed 1`: `rw_0001.sdf`, `rw_0001.mission.yaml`, `rw_0001.truth.json`. With a lighting override the name
is `rw_0001_dusk`. The baseline is `resq_disaster_eval`, with the published clue, the same time limit and target 0.

- SDF: from `render_world` with the Contact plugin line
  `<plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>`. The world name equals the file name.
  Keep the green base marker, as in the original world.
- Mission overlay, exactly these keys:

```yaml
# Published mission brief. No survivor, landmark or room positions.
mission_manager:
  ros__parameters:
    mission_timeout_sec: 900.0
    target_rescues: 0
rescue_adapter:
  ros__parameters:
    clues: ["SURVIVOR,RED_TANK,NORTH_OF,3.0"]
```

- Truth: `json.dumps(..., indent=1, sort_keys=True)` of all `WorldSpec` fields plus `schema: 1`, `generator_version` and
  `base: [0, 0]`. Survivors are named `survivor_1`...; landmark names are lower-case labels such as `red_tank`. Each clue
  has `text`, `target`, `landmark_type`, `relation`, `radius_m`.

CLI: `random_world.py (--seed N | --baseline) --out DIR [--lighting day|dim|dusk]`. Prints the three paths.

**Tests (`test_random_world.py`)**

1. The baseline SDF text is byte-identical (step 2).
2. The same seed twice gives identical text for all three outputs; seeds 1 and 2 differ.
3. Seeds 1-30 each have an empty `check`. Recompute separately in the test: survivor spacing at least 2.0 m, unique
   labels, and clue truth from the truth file. The SDF parses as XML, has one Contact plugin, and includes every survivor.
4. Over seeds 1-30, every lighting preset, both families, every orientation and every count 2-5 occurs.
5. The overlay parses to exactly the keys above, and the clue count is `n // 2`.
6. Grid: a 0.5 m gap blocks and a 0.9 m gap passes; a rotated rectangle's distance is correct to 0.01 m; a survivor in a
   sealed room makes `check` report a problem.
7. `clue_true`: one true and one false case per relation, including a point 45 degrees off axis.
8. Seeds 1-5: adding the blockage keeps `check` free of reachability problems. In a hand-made world whose only room has
   one door, no wide box is placed in that door.
9. No file in `src/resq_*` outside `resq_simulation` contains `truth.json` or `resq_eval`.

If a seed finds no valid world, raise `MAX_ATTEMPTS`. Do not loosen a threshold.

### Step 4. Contact sensor

In `resq.urdf.xacro`:

- Name the `base_link` collision `chassis`. Directly after it add collisions `guard_left` and `guard_right`: boxes of
  0.13 x 0.082 x 0.10 m at (0, ±0.191, 0.06) in `base_link`. They cover the wheels without touching the floor. Add a
  comment giving the reason.
- Add `<gazebo reference="base_link">` with sensor `eval_bumper`, type `contact`, topic `/resq_eval/contacts`, and these
  three collisions:
  - `base_footprint_fixed_joint_lump__chassis_collision`
  - `base_footprint_fixed_joint_lump__guard_left_collision_1`
  - `base_footprint_fixed_joint_lump__guard_right_collision_2`
- Add a comment: evaluation only, no runtime node reads this.

`bridge_eval.yaml`: one entry, ROS and Gazebo topic `/resq_eval/contacts`, `ros_gz_interfaces/msg/Contacts` from
`gz.msgs.Contacts`, `GZ_TO_ROS`. Do not add it to `bridge.yaml` or to any launch file.

`test_contact_sensor.py`: run `xacro`, then `gz sdf -p`, and parse the result. Every collision the sensor lists must exist
on the sensor's own link. No listed name may contain `caster` or `wheel`. Both casters must still have friction `mu` 0.

`contacts.py`:

```python
class ContactEpisodes:
    def __init__(self, robot="resq", ignore=("ground",), gap_sec=1.0)
    def add(self, t: float, pairs: list[tuple[str, str]]) -> None
    def episodes(self) -> list[dict]   # model, start, end, robot_collision
```

The model is the part of a collision name before the first `::`. One episode is contact with one model with no gap longer
than `gap_sec`. Pairs without exactly one robot side are ignored.

`contact_logger.py --out FILE`: sim-time node. Every 2 s and at shutdown it atomically writes `{"schema": 1,
"sensor_advertised", "messages", "last_update_sim_sec", "episodes"}`. `sensor_advertised` becomes true when
`gz topic -i -t /resq_eval/contacts` shows a publisher. Try every 5 s until it does. The flag separates "no contacts" from
"not measured".

`contact_self_test.sh` starts a container named `resq_eval_selftest` with `sim.launch.py` on the baseline evaluation world,
the evaluation bridge and `contact_self_test.py`, then removes that container. The Python part uses `/odom` and `/cmd_vel`:

1. Spin for 5 s and drive 0.2 m forward. Expect 0 episodes; this shows the floor does not count.
2. Spawn a 0.1 x 0.1 x 0.5 m post 0.5 m ahead, centred 0.225 m to the left. Drive forward at 0.15 m/s for 5 s. Expect an
   episode whose `robot_collision` contains `guard_left`.
3. Spawn a 0.3 x 1.0 x 0.5 m box 0.7 m behind. Reverse at 0.15 m/s for 5 s. Expect an episode with that box.

It prints `PASS` or `FAIL` for each and exits 1 on any failure.

### Step 5. Launch overlay

In `resq_demo.launch.py` add argument `mission_overlay`, default `""`. Create the seven RESQ nodes inside an
`OpaqueFunction`, with parameters `[mission_config] + ([overlay] if overlay else []) + ([extra] if extra else [])`.

- A non-empty path that does not exist raises an error naming the path.
- The overlay uses the same node keys as `resq.yaml`, so its values win.
- With the default, the parameter list is the same as today. Nothing else in the file changes.

### Step 6. Blockage script

`spawn_blockage.py --truth FILE --at SEC --out FILE`, run inside the mission container:

- Read only `name` and `blockage` from the truth file. If `blockage` is null, write `{"status": "no_site"}` and exit.
- Wait until sim time reaches `SEC`. Then wait up to 60 s of sim time for the robot (TF `map` to `base_footprint`) to be at
  least 1.2 m from the site. If it never is, write `skipped_robot_near`.
- Spawn the static box `eval_blockage` through `/world/<name>/create`, as `obstacle_test.py` does. Write `spawned` with
  the sim time and geometry, or `spawn_failed` with the output.

### Step 7. Batch runner

`container_entry.sh RUN_ID WORLD OVERLAY [BLOCK_AT TRUTH]`: source ROS and the workspace, start the evaluation bridge, the
contact logger and (if asked) the blockage script in the background, then `exec ros2 launch resq_bringup
resq_demo.launch.py` with the mission id, world and overlay. Outputs go to `/ws/runs/RUN_ID/`.

`run_batch.py --batch NAME --seeds 1,2,5-8 [--baseline] [--variants ml_on,ml_off] [--lighting L] [--block-at SEC]
[--wall-limit 2700] [--dry-run] [--report-only]`. Default variant: `ml_on`.

1. Check that the YOLO and ML model files exist. If any running container uses image `resq:jazzy`, print its name and exit
   3. Never stop it.
2. Write `runs/eval/NAME/batch.json` with the settings, git commit and dirty flag. When resuming, all settings except the
   seeds must match, otherwise exit 2.
3. Run `scripts/build.sh`. Generate missing worlds into `runs/eval/NAME/worlds/` through `scripts/dev.sh`.
4. The run id is `ev_<batch>_<world>_<variant>`. Reverse the variant order on every second seed.
5. Write the run's overlay next to the worlds: the mission overlay, plus for `ml_off` the block
   `frontier_explorer: / ros__parameters: / ml_penalty_weight: 0.0`. The classifier still runs, so CPU load is the same.
6. Skip a run that has a result. If it has an outcome but no result, only score it. If its run directory exists without an
   outcome, rename the directory to `<run_id>.interrupted<k>` and record that in the outcome.
7. `docker run -d --name resq_eval_<batch> --label resq.eval=<run_id>` with the same mounts as `dev.sh`. A leftover
   container with this exact name and label may be removed first.
8. Every 5 s check for `mission_summary.json` (`completed`; wait 8 s more), a stopped container (`crashed`), or the wall
   limit (`timeout`).
9. In a `finally` block, also on Ctrl-C: `docker stop -t 20`, save `docker logs` to `mission.log`, then `docker rm` this
   container only.
10. Write `results/<run_id>.outcome.json` before scoring: outcome, wall seconds, commit, variant, world, blockage,
    interruptions. After Ctrl-C write no outcome, so the run is repeated.
11. Copy the truth file into the run directory only now, after the mission has ended. Score the run. After the last run,
    build the report.

There is no option to rerun a failed run. Use a new batch name, so failures cannot be replaced.

### Step 8. Scorer and report

`score.py run --run DIR --truth FILE --outcome FILE --out FILE` and `score.py report --batch-dir DIR`. Both run inside the
container through `dev.sh`. The logic is in pure functions: `match_survivors`, `score_run`, `map_coverage`, `wilson`,
`aggregate`, `to_markdown`.

| Field | Definition |
|---|---|
| `rescued` / `survivors_total` | RESCUED records matched one-to-one to true survivors, nearest pair first, within 1.0 m |
| `false_rescues` | RESCUED records with no match, including a second record for the same person |
| `position_error_m` | Distance for each match; mean and maximum |
| `survivors_detected` | True survivors with any survivor record within 1.0 m |
| `false_landmarks` | CONFIRMED landmarks with no true landmark of that type within 1.2 m |
| `clues` | Per truth clue: final status, reason, and one of `not_released`, `stale_at_release`, `target_rescued_after`, `target_not_rescued`. Rescue times come from `RESCUE_CONFIRMED` events. The kth released clue is truth clue k; if its type or relation differs, record `mismatch` |
| `returned_to_base`, `final_distance_to_base_m`, `elapsed_sec` | From the summary; based on the robot's own SLAM pose |
| `collisions` | Episode count, seconds, models, and contacts with `survivor_*`. `null` if `contacts.json` is missing or `sensor_advertised` is false, never 0 |
| `nav_failures` | `navigation.failed` from the summary, plus the count of `[EXPLORE]` log lines containing `failed (status` or `timed out` |
| `map_coverage` | Of the true floor cells connected to base (no inflation), the share saved as free (254) in `map.pgm` |
| `mission_success` | Outcome `completed`, all survivors rescued, no false rescues, returned to base. Collisions are reported separately |

A crashed or timed-out run still gets a result from whatever files exist, with `mission_success: false`. Missing inputs give
`null`, not an exception.

`report.json` and `report.md` contain:

- A table with one row per run, including failures and their outcome.
- A table per variant: n runs, n completed, pooled rescues as k/N, success and return as k/n with a 95% Wilson interval,
  false rescues, collisions with the number of runs measured, mean position error, median time of completed runs, mean
  coverage, clue outcomes.
- With both variants: per-seed differences for rescues, time and collisions, with the number of pairs. State that the sample
  is descriptive; make no significance claim.
- Interruptions, and a warning if results come from more than one commit or from a dirty tree.

**Tests (`test_eval_tools.py`)**, on small hand-made files in `tmp_path`:

1. Episodes: contacts 0.5 s apart are one episode and 1.5 s apart are two; ground is ignored; the robot name may be on
   either side.
2. Matching: 0.9 m matches and 1.1 m does not; two records for one person give one rescue and one false rescue.
3. Clues: all four outcome classes and `mismatch`.
4. A run with no files is a failure with nulls. Missing contacts give `null`.
5. Coverage: full, half and empty maps give 1.0, 0.5 (±0.02) and 0.0, with a non-zero map origin.
6. `wilson(0, 2)` and `wilson(2, 2)` stay within 0-1; `wilson(5, 10)` is about (0.237, 0.763).
7. A report with one success, one crash and one timeout shows n = 3 and all three rows.
8. Runner, with `subprocess` replaced by a fake: the seed parser handles `1,2,5-8`; finished runs are skipped; a foreign
   `resq:jazzy` container gives exit code 3 and no `stop` or `rm` call; Ctrl-C stops only the named container.

In `export_replay.py`, if the run directory has `truth.json`, take the true positions from it; otherwise behave as now.
Without this the viewer would show the fixed world's positions for a generated run.

### Step 9. Documentation

`docs/evaluation.md`: how worlds are generated, what is and is not published to the robot, metric definitions, commands for
one world, a batch, the ablation and a blockage, where results are, and limits: simulator only, one person model, flat
floors, unique landmark types, guards miss an object that touches only a wheel's front edge, base return is self-reported,
small n.

`docs/safety_and_ethics.md`: claim only what the code does, and cite the file for each claim.

- Survivors are simulated; the adapter is a labelled simulation and not an emergency system.
- Inference runs on the local CPU through ONNX Runtime. Camera frames are not saved or sent anywhere. Confirm this in
  `perception_node.py` before writing it.
- The confirmation gate and why `RESCUED` has only one path.
- Time budget, return buffer and `SAFE_STOP`. State that `SAFE_STOP` means no further goals are sent; it is not a hardware
  emergency stop.
- Detection limits: pretrained COCO model, tested here on a single standing adult figure. Performance across skin tones,
  ages, body positions, wheelchairs, clothing and occlusion has not been measured, so a person can be missed. The map must
  never be read as proof that an area is empty.
- Oversight: an operator can watch live and stop the run with Ctrl-C. There is no pause or remote takeover.

Update the README (evaluation section, new test count, honesty note) and the evidence README. In
`docs/acceptance_matrix.md` add a "Generated worlds" section holding only measured results, with n. Leave `architecture.md`,
`interfaces.md` and `assumptions_and_limitations.md` to mission-generality.

## 3. Acceptance

Run in order. Before step 4, `docker ps` must show no container using `resq:jazzy`.

| # | Command | Pass |
|---|---|---|
| 1 | `scripts/run_unit_tests.sh` | Exit 0. All tests from before this plan still pass; the contact sensor test ran and was not skipped |
| 2 | `python3 src/resq_simulation/worlds/generate_world.py && git diff --exit-code src/resq_simulation/worlds/resq_disaster.sdf` | Exit 0 |
| 3 | `scripts/build.sh` | Exit 0 |
| 4 | `scripts/eval/contact_self_test.sh` | Three `PASS` lines, exit 0 |
| 5 | `scripts/launch_demo.sh rwe_default`, then stop `resq_demo` once the summary exists | Mission reaches a terminal state with no overlay, as before |
| 6 | `python3 scripts/eval/run_batch.py --batch smoke --seeds 1` | One result file; `collisions` is not null; `mission.log` shows the overlay's clue after the first rescue, if there was one |
| 7 | `python3 scripts/eval/run_batch.py --batch accept --seeds 1,2` | `report.md` shows n = 2 with two rows; no container is left |
| 8 | Repeat command 7 | Finishes without starting a mission |
| 9 | `python3 scripts/eval/run_batch.py --batch block --seeds 1 --block-at 60` | `blockage.json` has a status, and the report shows it |

A failed mission does not fail acceptance 6, 7 or 9. A wrong, missing or hidden record does. Report failed missions as they
are, and do not change runtime nodes or generator thresholds to make a seed pass.

Copy the `accept` batch to `docs/evidence/eval_accept/`: `report.md`, `report.json`, `results/`, and for each run the
summary, memory, contacts and truth files, plus `mission.log` filtered as `docs/evidence/README.md` describes.

Optional, on the user's decision because it is ten missions: `--batch ablation --seeds 1-5 --variants ml_on,ml_off`.

## 4. Out of scope

- Runtime nodes and `resq.yaml`. If evaluation exposes a runtime bug, report it.
- `resq_disaster.sdf`, Nav2 and SLAM parameters, the viewer, the Docker image.
- Training or tuning any model, or tuning anything to particular seeds.
- Duplicate landmark types, BEHIND clues, moving people, stairs, several robots.
- Containers this tooling did not start.

## 5. Risks

- **Clue semantics.** The generator assumes the relation rules checked in step 1. If mission-generality changes them later,
  `clue_true` must change too.
- **Green base marker.** It is the same colour as GREEN landmarks and could be detected as one. `false_landmarks` will show
  it; the fix belongs to perception.
- **Containers seen end-on** can look as narrow as tanks. Expect label errors; they are a real finding.
- **CPU load** causes Nav2 timeouts on this host (`demo_012` to `demo_014`), so some failures may come from the machine.
  Keep it idle during batches.
- **Time.** Unknown survivor count means full exploration, so runs will be longer than the demo.
