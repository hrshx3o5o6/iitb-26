# SparkX-style rescue rover: a demo that runs on a Mac

A self-contained simulator and rescue-mission stack, written in Python (numpy, OpenCV, matplotlib). It runs
natively on Apple Silicon with no ROS, no Docker and no GPU, and it plays a complete 15-minute mission in
about 30 seconds of wall time.

It is a **proxy** for the SparkX Disaster Response Challenge, not the official simulator. The rules it follows
and the simplifications it makes are listed below. Nothing here is copied from the competition's private files.

## Quick start

```bash
cd sparkx_mac_demo
python3 -m venv .venv && ./.venv/bin/pip install -r requirements.txt

# live console: the map builds up in front of you, with the event log (about 2 min at speed 8)
./.venv/bin/python live_console.py --seed 1001 --size small --difficulty normal --lighting smoky

./.venv/bin/python run_mission.py --seed 1001 --size medium --difficulty hard --lighting smoky   # no screen, artefacts only
./.venv/bin/python train_classifier.py          # rebuild the person classifier (about 3 s)
./.venv/bin/python -m pytest -q tests           # 24 tests, about 75 s
```

Options: `--size small|medium|large` (78 × 78 m, 117 × 82 m, 117 × 117 m), `--difficulty easy|normal|hard`,
`--lighting day|afternoon|dusk|smoky`, `--speed N` (console only: simulated seconds per real second).

### Live console

The console shows only what the rover knows: the map it has built (`█` wall, `·` unknown, blank free), its own
position `@`, the survivors it has located `S`, candidates `?`, markers `^`, fire hazards `▒`, the clue search
circle `o` and the base `B`. Next to the map: the mission state, time left, score, pose and speed. Below: the
live event log from the team and the referee. True positions of people are never drawn until found.

## Layout

| Path | What | Who may import it |
|---|---|---|
| `sim/` | ground-truth world, sensor rendering, rover kinematics, referee | simulator only |
| `team/` | perception, memory, localisation, planning, mission FSM | team code |
| `team/interfaces.py` | the only data types that cross the boundary (`Pose`, `LidarScan`, `CameraFrame`, `Detection`, `Hint`) | both |
| `run_mission.py` | the loop: sensors → team → robot → referee; `TeamAPI` is the only door the team has to the referee | glue |
| `train_classifier.py` | builds `data/candidates.csv`, trains `models/person_logreg.json`, writes `models/metrics.json` | offline |
| `report.py` | draws `mission.png` | output |
| `tests/` | rules, geometry, clue maths, classifier, end-to-end, and an import-isolation test | |

`tests/test_isolation.py` fails if any file under `team/` imports `sim`. That is how the demo enforces the rule that
team code never reads ground truth.

## How one mission runs

Each 0.1 s step:

1. **Odometry** (`sim/robot.py`): wheel odometry with a small bias, and a gyro yaw rate with a small bias.
2. **Lidar** at 5 Hz: 360 beams, 12 m range, 1 cm noise (`sim/sensors.py`).
3. **Camera** at 5 Hz: 320×256 thermal (kelvin), RGB and depth, 87° field of view, rendered from geometry with a z-buffer.
   Markers are real ArUco `DICT_4X4_100` tags, drawn with `cv2.aruco.generateImageMarker`.
4. **Team step** (`team/stack.py`):
   - dead reckoning: distance from wheels, heading from the gyro;
   - lidar scan matching against the occupancy grid (two-stage, likelihood field), which corrects the estimate;
   - occupancy grid (log-odds, 0.25 m) and camera-coverage grid;
   - perception: thermal blobs → features → trained logistic regression → survivor; fire = saturated blobs; markers = ArUco;
   - memory fusion, clue search circles, planning (A* with inflation and fire keepouts), pure pursuit;
   - mission FSM: EXPLORE / LOOK / INVESTIGATE / DWELL / RECOVER / RETURN / DONE.
5. **Referee** (`sim/referee.py`) judges every report, runs the clock, lets the robot touch things and scores the run.

## What the team is given, and what it is not

The team receives sensor frames, lidar scans, wheel odometry, gyro rate, the public mission info, clues on
rescue, and the referee's answers to `report_survivor`, `publish_clues`, `submit_record`, `end_mission` and `status`.
It never receives world geometry, survivor positions, decoy positions or the true pose.

## Rules implemented (SparkX v1.6, the parts the demo exercises)

- Rescue report needs: mission running, robot still for 2 s, un-rescued person within 2 m with a clear line of sight,
  reported position within 1 m, one report per 3 s. The position error is measured **relative to the rover's own
  estimate**, as the official rules do, so map drift does not count.
- Rejected report −25 (−50 from the 4th). Mannequins and heat decoys are rejected.
- Confirmed rescue +100, accuracy bonus +20 at 0 m falling to 0 at 1 m.
- Clue: released by a rescue, points to a different person, names a marker and a bearing/distance. Clue bonus +50
  if the search circle was published before the target was seen, the target is inside the circle, and the rover
  had not been within 8 m of it before the clue existed.
- Late report −20 (charged at the end), idle −10 per 60 s without 0.5 m of movement, collision −10, touching a person −50,
  fire −2/s inside the hazard radius.
- Return +100 for `EndMission` inside the 3 m base zone with at least one rescue; +5 per full minute left when all are rescued and home.
- Survivors are at least 7 m apart. The team uses this: a detection within 6 m of a rescued person is that person again.
- Clue targets are hidden inside blocks (not visible from any street); releasers are visible survivors.

## Simplifications (say these before someone asks)

| Area | Demo | Competition |
|---|---|---|
| World | generated city, three crossing streets each way, inner blocks with 1–3 buildings, markers at junctions and midpoints (21), blockages, fires that cannot cut the streets, aftershock rubble that appears mid-run, clue relations (beside, near, north/south/east/west of) | 3-D city, burnt cars, meshes and textures, 2–3× richer gaps, organizer seeds |
| Lidar | 2-D, 360 beams | 3-D Ouster OS1, collapsed by `pointcloud_to_laserscan` |
| Camera | one geometry for thermal, RGB and depth, no pitch, no distortion | three sensors, 15 Hz / 9 Hz |
| Thermal | warm blobs ≥ 300.5 K, fire ≥ 620 K | same physical facts, real sensor noise |
| Heat decoys | drums and lockers at 304–313 K, in smoky worlds only | same idea, more objects |
| Mannequins | drawn person-shaped, ambient temperature, so **thermal never sees them** (the team has no mannequin detector) | the same objects, but also in RGB |
| Localisation | wheel distance + gyro + lidar scan matching; **no loop closure, no SLAM back end** | SLAM Toolbox + EKF |
| Map score | approximation: coverage × wall precision × free precision | official formula, 0.3 m tolerance |
| Semantic score | approximation of the official formula | official |
| Classifier data | labelled from simulator ground truth, 30 training worlds, 10 validation worlds | would need real or richer data |
| ML kit | numpy + JSON model (level 1 in the rules), no pickle | same |

## Sizes, difficulty and lighting

Taken from the public SparkX spec (`docs/RULES.md` section 1). Implemented in `sim/world.py`.

| Size | Arena | Time | Survivors (normal) | Heat sources (smoky) |
|---|---|---|---|---|
| small | 78 × 78 m | 15 min | 5 | 6 |
| medium | 117 × 82 m | 20 min | 7 | 10 |
| large | 117 × 117 m | 25 min | 9 | 14 |

| Difficulty | Survivors | Mannequins | Fires | Blockages | Aftershocks | Time |
|---|---|---|---|---|---|---|
| easy | −1 | 1 | 1 | 0 | 0 | — |
| normal | ±0 | 2 | 3 | 1 | 1 | — |
| hard | +1 | 3 | 5 | 2 | 2 | +5 min |

Generator rules that come from the spec: fires never cut a street (the base must still reach 90% of the open
ground); survivors are at least 7 m apart and reachable; hidden clue targets sit inside blocks; visible survivors
release the clues. Lighting `dusk` and `afternoon` are accepted but change nothing yet.

## Model and evaluation

`train_classifier.py` renders frames from viewpoints 4–10 m from every survivor, mannequin and decoy, runs the blob
detector and labels each warm blob by the nearest entity within 1.5 m.

- Train: 30 worlds (seeds 1000–1029), 885 blobs, 500 survivors.
- Validation: 10 unseen worlds (seeds 2000–2009), 301 blobs, 165 survivors.
- **Full model (thermal + colour + shape): 100 % accuracy on validation.**
- **Thermal-only model: 80 % accuracy, 36 false positives, 24 misses.** Heat decoys are warm and person-sized,
  so thermal alone cannot separate them. The colour and skin-tone features do.

Caution: 100 % on simulated validation is optimistic. Real data will be harder, and the simulator has no burnt
cars (330–360 K) to act as hard negatives.

## Results

### Current generator (sizes, difficulty, lighting), one run per world

| world | rescued | rejected | contacts | end | score |
|---|---|---|---|---|---|
| small / normal / smoky, seed 1000 | 5/5 | 0 | — | base | 643 |
| small / hard / day, seed 1003 | 4/6 | 0 | — | base | 570 |
| small / easy / day, seed 1007 | 4/4 | 0 | — | base | 640 |
| medium / normal / smoky, seed 1004 | 4/7 | 2 | — | time limit | 409 |
| medium / hard / smoky, seed 1006 | 6/8 | 0 | — | outside base | 687 |
| large / normal / smoky, seed 1005 | 5/9 | 6 | — | outside base | 359 |
| large / hard / smoky, seed 1001 (earlier build) | 10/10 | 0 | — | outside base | 942 |

Known issues, in order of impact:
- Rejected reports on large worlds: the rover still reports people it sees at the edge of the 2 m zone.
- Early "no frontiers" returns on some medium worlds; large worlds still end outside base in most runs.
- Robot touches people and heat sources now and then (−50 each); the planner margin is 0.65 m, which trades
  contacts against narrow-passage access.
- Localisation drifts 1–7 m over long missions (no loop closure).

### Older batch (60 m world, before sizes were added): `runs/batch_smoky_summary.txt`

| world | rescued | rejected reports | clue bonus | end | score |
|---|---|---|---|---|---|
| 1000 | 4/4 | 0 | 0 | in base | 545 |
| 1001 | 4/4 | 0 | +50 | in base | 605 |
| 1002 | 4/4 | 0 | 0 | outside base | 438 |
| 1003 | 4/4 | 0 | 0 | in base | 520 |
| 1004 | 4/4 | 0 | 0 | in base | 527 |
| 1005 | 4/4 | 2 | 0 | time limit | 299 |
| 1006 | 4/4 | 0 | 0 | outside base | 522 |
| 1007 | 4/4 | 0 | 0 | outside base | 442 |
| 1008 | 3/4 | 0 | 0 | in base (early, 368 s) | 490 |
| 1009 | 3/4 | 0 | 0 | in base | 527 |

Mean score 491.5. Without heat decoys (`runs/batch_normal_summary.txt`, 3 worlds): mean 513.0.

**Known weak spots, from the runs:**
- Localisation drifts: RMSE 0.7 to 7.4 m over a 15-minute mission, with no loop closure. Reports still succeed
  because they are judged relative to the rover's own estimate, but the map and the marker-based search circles
  inherit the drift. Search circles still landed well: across 16 circles in the batch the median distance from
  centre to target was 1.2 m, and 15 of 16 contained the target.
- The return bonus is lost when drift leaves the team thinking it is home while the truth is outside the 3 m zone
  (3 of 10 runs).
- Clue bonus is rare (1 in 10): the hidden target is often found by ordinary exploration before its clue exists,
  so the rule correctly gives no bonus.
- Exploration coverage can miss a survivor (1008, 1009). Full coverage of blocks needs more look-spins.
- A few wall collisions per run, because the planner trusts the drifted map.

## Files written per run

`runs/<name>/events.log` (team and referee, time-ordered), `summary.json` (score breakdown, localisation RMSE,
candidates, clue status), `detections.csv`, `map.npz` (team grid, truth path, entities), `mission.png`.
