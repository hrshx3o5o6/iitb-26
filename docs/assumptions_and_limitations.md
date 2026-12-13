# Assumptions and limitations

## Assumptions (organizer details not yet known)

| Topic | Assumption | Where to change it |
|---|---|---|
| Rescue confirmation API | Unknown, so `LocalSimulationRescueAdapter` stands in. It is labelled `LOCAL_SIMULATION` everywhere and confirms when the TF robot pose is within `assistance_radius_m` (1.2 m) of the perception-derived survivor position. | `resq_rescue_adapter/adapter.py` (`OrganizerRescueAdapter`), `rescue_adapter.adapter` param |
| Assistance radius | 1.2 m | `resq.yaml`: `rescue_adapter.assistance_radius_m`, `mission_manager.assistance_radius_m` |
| Mission time limit | 900 s sim time, with a 120 s return buffer | `mission_manager.mission_timeout_sec`, `return_buffer_sec` |
| Clue source | Configured clue list, released in rescue order, only after confirmation: `SURVIVOR,RED_TANK,BESIDE,2.5` | `rescue_adapter.clues` |
| Clue vocabulary | Structured fields only. Relations `NEAR`/`BESIDE`/`INSIDE`, landmark types `RED_TANK`/`BLUE_CONTAINER`, target `SURVIVOR`. No natural-language parsing. | `resolver.py` |
| `INSIDE` | Room rectangles from the world layout, given as config. If no room contains the landmark, `UNSUPPORTED`. | `clue_resolver.rooms` |
| `BESIDE` vs `NEAR` | Both are distance tests. `BESIDE` defaults to 1.5 m, `NEAR` to 2.5 m; an explicit clue radius overrides either. No architectural adjacency is inferred. | `clue_resolver.default_*_radius_m` |

## Engineering approximations

- **Survivor position** is the depth-camera point at the centre of the YOLO box:
  the median of the nearest depth cluster (within 0.35 m of the 10th percentile)
  in the inner 50 % of the box. That is the person's front surface, not their
  centre, which biases it ~0.1–0.2 m toward the robot.
- **Partly hidden people are discarded, not located.** If the nearest cluster
  covers under 30 % of the sampled pixels, depth cannot tell a person's edge in
  front of a wall from an object in front of a person, so no position is
  published. A survivor mostly behind rubble is found only once more of them is
  visible.
- **Landmark position** is likewise a surface point, not the object centre.
- **Landmark detection** is HSV colour segmentation with area, aspect and fill
  filters. It assumes the fixed baseline lighting and distinct red/blue
  materials of `resq_disaster.sdf`. Blue clothing on a survivor produced
  low-confidence `BLUE_CONTAINER` blobs; the 0.5 candidate floor and the
  3-observation / 0.65-confidence confirmation gate keep these out of memory as
  confirmed landmarks.
- **Person detection** uses pretrained YOLO11n (COCO, AGPL-3.0, Ultralytics)
  through ONNX Runtime on CPU at 2 Hz. It was not trained on this world. At
  close range the 0.36 m-high camera sees only legs, so survivor verification
  accepts a detection made *during* the approach (spec Section 9.4).
- **Deduplication** is spatial only: nearest same-class record within 0.8 m.
  An observation that is equally close to two records is logged as ambiguous
  and merged into neither. There is no appearance-based re-identification.
- **Route memory** is a list of Nav2 attempts and outcomes plus visited poses.
  A blocked region is recorded only after Nav2 fails a goal twice on the current
  costmap. It is marked `temporarily_blocked` and never erases map knowledge.
- **ML classifier** (RandomForest, 18 LiDAR-sector features per candidate
  action) is trained on a 2D geometric simulator, not on Gazebo scans. Labels
  come from swept clearance along a 1 m motion primitive against ground-truth
  geometry, used offline only. It scores accuracy 0.887 and macro F1 0.854 on
  held-out worlds. It only biases frontier utility; Nav2 keeps collision
  authority. `RESTRICTED` is the weakest class (recall ~0.65).
- **Exploration** is greedy frontier selection (size − 0.5 × distance). It is
  not guaranteed to find survivors in any particular order. A second survivor
  can be found by exploration before any clue points to it; the clue is then
  resolved only if a rescue lands inside its radius while it is active.
- **Clue search** visits viewpoints on the current costmap around the
  remembered landmark, then explores frontiers clipped to the clue region
  (radius + 1.5 m) for at most 180 s before marking the clue UNRESOLVED.
- **Single-sighting survivor candidates** are approached to check them.
  Confirmation still needs a fresh detection, and a candidate that is not
  re-detected after a bounded local search becomes STALE.
- **SLAM loop closure is disabled.** Simulated wheel odometry is accurate after
  the wheel-collision fix; in a long featureless corridor a wrong closure costs
  more than the drift it removes over a 15-min mission.
- **Perception skips frames** while the robot turns faster than 0.3 rad/s
  (image/TF timing risk). Nav2 search spins are limited to 0.2 rad/s so they
  still produce frames.

## Platform limitations

- The development host is an 8 GB M3 Mac. Everything runs in one arm64 Ubuntu 24.04
  container with ~4 GB RAM and CPU-only rendering. Cameras render at ~5 Hz
  instead of the configured 10 Hz.
- MPPI was swapped for Regulated Pure Pursuit to keep the controller loop on time.
- SLAM Toolbox occasionally logs "queue is full" scan drops under load, and
  perception occasionally discards a detection when TF at the image stamp is
  not yet available. Both are logged; no coordinates are invented.
- GUI (Gazebo client, RViz) is optional and not exercised in the automated runs.

## Not implemented (out of MVP scope or deferred)

- An organizer adapter beyond the placeholder: its API is unknown.
- `SetMissionMode` pause/resume service (optional in the spec). Ctrl-C aborts
  the mission and saves state.
- A `--resume` mode. Every launch starts a new mission record and refuses an
  existing run directory.
- A world variant with two red tanks for live ambiguity testing. Ambiguity is
  covered by unit tests of the resolver and FSM.
