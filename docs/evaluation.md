# Evaluation on generated worlds

Goal: measured evidence of how RESQ behaves on worlds it was not tuned for, including its failures. Everything here
is simulation-side tooling (`src/resq_simulation`, `scripts/eval`). No runtime node reads any of it.

## How worlds are generated

`src/resq_simulation/worlds/random_world.py` builds a world from an integer seed. The only random source is
`random.Random("resq-world-v1:<seed>:<attempt>")`; attempts are tried from 0 and the first one that passes `check`
is used (up to 300). The same seed gives the same three files, byte for byte.

- **Layout.** A corridor with 3 to 5 rooms on its sides, one of two families: `spine` (a corridor 1.8 to 2.4 m wide)
  or `hall` (3.2 to 4.0 m wide, with two pillars on the centreline). Rooms are at least 3 m wide, have one door
  (0.9 to 1.2 m) onto the corridor, sometimes a second one and sometimes a door to the next room. With 4 or more
  rooms one may be sealed (no door, nothing inside). The whole building is turned by 0, 90 or 270 degrees; the robot
  always starts at the origin facing +X, so it may start facing a wall.
- **Contents.** 2 to 5 survivors (the standing-person model) in unsealed rooms, 2 to 4 landmarks with distinct labels
  from the 8 allowed (tanks are cylinders, containers are boxes), 2 to 5 pieces of debris. Lighting is `day`, `dim`
  or `dusk`.
- **Clues.** One clue for each of the `n // 2` survivors that are farthest from base by walking distance, each about
  a landmark in the same room. The relation is drawn from those that are true with a 0.5 m margin (the robot stores
  surface points, not centres). `BEHIND` is left out because it depends on the observer.
- **Validity (`check`).** Every survivor has at least 4 of 16 approach bearings at 0.75 m that are reachable from base
  with a clear line; every landmark the same at 1.3 m; spacing and wall rules hold; labels are unique; every clue is
  true; the clue targets are the farthest survivors in order. Reachability uses a 0.30 m inflated grid (0.24 m Nav2
  robot radius plus 0.06 m). No threshold is tuned to a seed; if a seed finds no world, the attempt limit is raised.
- **Blockage site.** For the optional mid-mission blockage, a box that keeps every survivor reachable and cannot trap
  the robot, or none (`blockage: null`).

`resq_disaster_eval` is the fixed `resq_disaster` world with the contact plugin added and the same published clue.
`resq_disaster.sdf` itself stays byte-identical and has no contact plugin.

## What is published to the robot, and what is not

Three files per world:

| File | Contents | Who reads it |
|---|---|---|
| `<name>.sdf` | The world, including the Contact plugin | The simulator |
| `<name>.mission.yaml` | Time limit 900 s, `target_rescues: 0` (unknown count), the clue texts | The launch file, as an overlay after `resq.yaml` |
| `<name>.truth.json` | Every position (survivors, landmarks, rooms, doors, debris, blockage site) | The scorer and the replay exporter, after the mission has ended |

The overlay holds no survivor, landmark or room position. The truth file is copied into the run directory only after
the mission has ended. The only program that reads it during a mission is `scripts/eval/spawn_blockage.py`, which
reads the world name and the blockage box and nothing else. A test checks that no file in `src/resq_*` outside
`resq_simulation` mentions `truth.json` or `resq_eval` (the xacro names the bumper topic and is not Python).

## The contact sensor

The robot description has a contact sensor `eval_bumper` on `base_link` that lists the chassis and two wheel guards
(boxes that cover the wheel spheres, which reach 0.08 m further out than the chassis, without touching the floor).
The URDF converter merges the link into `base_footprint` and renames the collisions, so the sensor lists the merged
names; a wrong name is skipped without an error and looks like "no collisions", so there is a unit test of the names
and a live self-test. The Contact system publishes on `<contact><topic>`, not on the sensor's own `<topic>`.
`bridge_eval.yaml` bridges `/resq_eval/contacts`; it is started only by the evaluation scripts. The sensor is on
nothing the robot reads.

`scripts/eval/contact_self_test.sh` starts the simulator on the baseline evaluation world in the container
`resq_eval_selftest`, spins and creeps on bare floor (expects no episode), drives into a post beside the left guard
(expects an episode with `guard_left`) and reverses into a box (expects an episode with that box). It prints `PASS`
or `FAIL` for each and exits 1 on any failure. Run it before trusting any collision count.

## Metrics

| Metric | Definition |
|---|---|
| `rescued` / `survivors_total` | RESCUED records matched one-to-one to true survivors, nearest pair first, within 1.0 m |
| `false_rescues` | RESCUED records with no match, including a second record for the same person |
| `position_error_m` | Distance of each match; mean and maximum |
| `survivors_detected` | True survivors with any survivor record within 1.0 m |
| `false_landmarks` | CONFIRMED landmarks with no true landmark of that type within 1.2 m |
| `clues` | Per truth clue: final status and reason, `clue_directed_goal_sent` (the mission summary's `revisit_goal_sent` for that clue; `null` without a summary); the run also has `clue_directed_states_entered` (whether `REVISITING_LANDMARK` or `SEARCHING_CLUE_REGION` was entered at all), plus one of `not_released`, `stale_at_release` (the target was already among the rescues before the clue was released), `target_rescued_after`, `target_not_rescued`, or `mismatch` (the kth released clue differs in type or relation from truth clue k) |
| `returned_to_base`, `final_distance_to_base_m`, `elapsed_sec` | From the mission summary, so based on the robot's own SLAM pose |
| `collisions` | **Sensed contacts only**: episodes (contact with one model with no gap over 1 s), seconds, models, contacts with `survivor_*`, on the chassis (6 cm up) and the two wheel guards (7 cm up). Nothing lower than about 6 cm is sensed: wheels, casters and the survivor model's 2 cm collision plate (0.5 x 0.35 m) cannot trigger it. `null` if `contacts.json` is missing or the sensor was never seen advertising: not measured is never 0 |
| `contact_estimate` | **An estimate, not a measurement.** From the recorded SLAM poses (linearly interpolated; median spacing 3.0 s, but gaps up to 60 to 83 s occur, both reported per run; pose uncertainty about 0.1 m) and the true survivor plates and legs. Per survivor: the smallest gap between a wheel or caster and the 2 cm plate (`wheel_over_plate` if it reaches 0); the smallest gap between the robot outline (chassis plus wheel guards, 0.464 m wide) and the **0.30 m keep-out disc** the generator keeps around a person (a keep-out zone, not the body); and the smallest gap to the **modelled legs and feet** (within 0.215 m of the centre, covering 6 to 40 cm height only). The disc gap is negative inside the zone. The leg gap is clipped and never below 0: 0 means the robot outline overlaps the modelled legs, and `legs_overlap` (per run and per survivor, `null` without poses) says so explicitly `null` if poses are missing |
| `nav_failures` | `navigation.failed` from the summary plus `[EXPLORE]` log lines with `failed (status` or `timed out`; `null` without a summary |
| `map_coverage` | Of the true floor cells connected to base (no inflation), the share saved as free (254) in `map.pgm` |
| `mission_success` | Outcome `completed`, all survivors rescued, no false rescues, returned to base. Collisions are reported separately |

Failed, crashed and timed-out missions are results: they stay in every table. A run that is missing files gets
`null` fields and `mission_success: false`. Pooled rescues are summed over every run whose truth is known; a run
with no memory file counts 0 rescued of its survivors and is counted in "runs without a memory file". Every run the
batch planned appears in the report: attempted runs that could not be scored show `not_scored`, worlds that could not
be generated `world_generation_failed` (both count in n), and runs never started are listed as not run. The report shows "planned N, attempted n". The runner
exits 4 if any world could not be generated, any run could not be scored, or any container never started
(`infrastructure_failure`); the scorer's own `report` exits 0 unless it breaks. A leftover container is removed only if its
name is exactly `resq_eval_<batch>` and its label starts with `ev_`; a refused `docker run` stops and removes nothing. A container that never started is
`infrastructure_failure`, not `crashed`. `outcome.json` also holds `diff_sha`, a hash of the working-tree diff
(for runs made after this was added; the three batches here predate it), because the commit alone does not identify the tested code.

## Commands

All from the repository root; the batch runner runs on the host and starts one container at a time
(`resq_eval_<batch>`). It refuses to start if any other container uses the `resq:jazzy` image.

```bash
# the contact sensor works (do this first)
scripts/eval/contact_self_test.sh

# one world, by hand
scripts/dev.sh python3 src/resq_simulation/worlds/random_world.py --seed 3 --out runs/eval/manual     # prints three paths
scripts/dev.sh python3 src/resq_simulation/worlds/random_world.py --baseline --out runs/eval/manual
scripts/launch_demo.sh my_run world:=/ws/runs/eval/manual/rw_0003.sdf mission_overlay:=/ws/runs/eval/manual/rw_0003.mission.yaml

# a batch (builds, generates worlds, runs one mission per world and variant, scores, reports)
python3 scripts/eval/run_batch.py --batch accept --seeds 1,2
python3 scripts/eval/run_batch.py --batch accept --seeds 1,2        # again: skips finished runs, rebuilds the report
python3 scripts/eval/run_batch.py --batch X --seeds 1-5 --baseline --lighting dusk
python3 scripts/eval/run_batch.py --batch X --seeds 1-3 --dry-run   # list the runs only
python3 scripts/eval/run_batch.py --batch X --report-only

# ablation of the ML penalty (ten missions; the classifier still runs, only its weight is 0)
python3 scripts/eval/run_batch.py --batch ablation --seeds 1-5 --variants ml_on,ml_off

# a box that appears 60 s into the mission
python3 scripts/eval/run_batch.py --batch block --seeds 1 --block-at 60
```

There is no option to rerun a failed run: use a new batch name, so a failure cannot be replaced. An interrupted run
(Ctrl-C) writes no outcome and is repeated when the batch is started again, its old directory renamed to
`<run>.interrupted<k>`. Starting a batch again with different settings (other than the seeds) exits with code 2.

## Where results are

| Path | What |
|---|---|
| `runs/eval/<batch>/batch.json` | Settings, git commit, dirty flag |
| `runs/eval/<batch>/worlds/` | The three files per world, and each run's overlay |
| `runs/eval/<batch>/results/` | `<run>.outcome.json` (outcome, wall seconds, interruptions), `<run>.result.json` (scores) |
| `runs/eval/<batch>/report.md`, `report.json` | One row per run, a table per variant (pooled rescues, success and return with 95% Wilson intervals, false rescues, collisions with the number of runs measured, coverage, clue outcomes), per-seed differences for the ablation |
| `runs/ev_<batch>_<world>_<variant>/` | The mission's own files, plus `contacts.json`, `blockage.json`, `truth.json`, `mission.log` |

Committed copies: `docs/evidence/eval_accept/`, `eval_smoke/` and `eval_block/` (the only failed mission, with `blockage.json`). Measured results are in
`docs/acceptance_matrix.md` ("Generated worlds").

## Limits

- Simulator only. Nothing here says how the robot behaves on hardware.
- One person model (a standing adult), flat floors, no stairs, moving people or other robots.
- Landmark types are unique within a world; duplicates and `BEHIND` clues are not generated.
- **The contact count is not a collision count.** It covers the chassis and the two guards only. Wheels and casters,
  and the survivor model's 2 cm collision plate, are below the sensed height. The scorer therefore adds the pose-based
  `contact_estimate`. In all three rw_0001 runs it puts a wheel over survivor_2's plate (gap -0.045 m: right wheel
  in smoke and accept 1, left wheel in the block run), and the sensed count was still 0. Gaps to the 0.30 m keep-out
  disc were -0.042, -0.112, +0.069 and -0.017 m (smoke, accept 1, accept 2, block); gaps to the modelled legs were
  0.064, 0.002, 0.150 and 0.067 m, with `legs_overlap` false in all four. All four are above 0, but accept 1's 0.002 m
  is within the 0.1 m uncertainty, so contact cannot be ruled out. The modelled legs cover 6 to 40 cm height only. The leg gaps are about 0.02 m smaller than an
  unrounded mesh calculation gives (0.085, 0.021, 0.168, 0.093) because the scorer uses 0.03 m cells that round the
  legs outward; the disc gaps agree exactly. Read "0 sensed contacts" as "no contact on the chassis or guards",
  nothing more. The guards also miss an object that touches only the front edge of a wheel.
- **Clues were not followed in these runs.** `clue_directed_goal_sent` was false for every clue in all four
  generated-world missions, and no run entered `REVISITING_LANDMARK` or `SEARCHING_CLUE_REGION`: exploration had
  already reached each target before the clue was acted on. "Clue RESOLVED" there means the target was rescued
  inside the clue region, not that the clue steered the robot. By contrast `revisit_goal_sent` is true for the clue
  in every fixed-world run in the evidence (`demo_004` to `demo_014`) and in `rwe_default`. Generated-world results
  therefore say little about clue following.
- **The clue count leaks a little.** With `n // 2` clues the survivor count is one of two values (2c or 2c + 1).
  No runtime node uses this (`target_rescues` is 0, unknown) and none can: the clue count reaches only the adapter.
- The block run: the box appeared at 60 s on the route to the north rooms. Soon after, the explorer chose the goal
  (-0.01, 8.54), just beyond the box; the planner failed three times to plan to it, the controller repeatedly stopped with
  "collision ahead", and the goal timed out (`mission.log`, first `FRONTIER goal timed out` about 91 s after the
  choice). The nearest recorded pose of the robot centre to the box edge is 0.33 m (t = 812 s, SLAM pose). The
  mission ended through the time budget (`EXPLORING -> RETURNING_TO_BASE` at t = 780 s), not because exploration
  finished, and took 854 s of mission time against 600-620 s without the box.
- Return to base is self-reported: it uses the robot's SLAM pose, not the simulator's.
- Map coverage is measured against the true floor with no inflation, so cells next to walls count against the map
  even when the robot could not have mapped them better.
- A mission takes 600 to 900 s of mission time. Measured wall time was 10.8 to 15.2 min per mission on the 8 GB host
  (45 min is only the runner's limit), and CPU load causes Nav2 timeouts (`docs/evidence/README.md`, `demo_012` to `demo_014`), so some failures may come from the machine.
- Small n: results are descriptive. No significance claim is made.
