# Assumptions and limitations

## Assumptions (organizer details not yet known)

| Topic | Assumption | Where to change it |
|---|---|---|
| Rescue confirmation API | Unknown, so `LocalSimulationRescueAdapter` stands in. It is labelled `LOCAL_SIMULATION` everywhere and confirms when the TF robot pose is within `assistance_radius_m` (1.2 m) of the perception-derived survivor position. | `resq_rescue_adapter/adapter.py` (`OrganizerRescueAdapter`), `rescue_adapter.adapter` param |
| Assistance radius | 1.2 m | `resq.yaml`: `rescue_adapter.assistance_radius_m`, `mission_manager.assistance_radius_m` |
| Mission time limit | 900 s sim time. The reserve for the drive home is `max(120 s, distance_to_base / 0.14 m/s)`: 0.22 m/s nominal speed divided by 1.6 for detours. Only the time-budget return is final | `mission_manager.mission_timeout_sec`, `return_buffer_sec`, `return_speed_mps` |
| Clue source | Configured clue list, released in rescue order, only after confirmation: `SURVIVOR,RED_TANK,BESIDE,2.5` | `rescue_adapter.clues` |
| Clue vocabulary | Structured fields only. Relations `NEAR`, `BESIDE`, `INSIDE`, `NORTH_OF`, `SOUTH_OF`, `EAST_OF`, `WEST_OF`, `BEHIND`; landmark types `{RED,BLUE,GREEN,YELLOW}_{TANK,CONTAINER}`; target `SURVIVOR`. No natural-language parsing. Map +Y is north unless `north_offset_deg` says otherwise. | `resolver.py`, `clue_resolver.north_offset_deg` |
| Survivor count | Unknown (`target_rescues: 0`): the mission explores until nothing reachable is left unexplored and unseen, or the time budget ends it. | `mission_manager.target_rescues` |
| `INSIDE` | The room is segmented from the live map around the landmark (walls, doorways narrower than 1.35 m split rooms). If no room can be separated (open hall, merged space, no map), the region is a circle of the clue radius (default 2.5 m) and the basis says so. | `clue_resolver.doorway_max_width_m`, `rooms.py` |
| `BEHIND` | The far side of the landmark from where the camera was when the landmark was first observed. An organiser may mean something else. | `resolver.py` |
| `BESIDE` vs `NEAR` | Both are distance tests (directional relations add a 60° cone, default radius 3 m). `BESIDE` defaults to 1.5 m, `NEAR` to 2.5 m; an explicit clue radius overrides either. No architectural adjacency is inferred. | `clue_resolver.default_*_radius_m` |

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
- **Landmark detection** is HSV colour segmentation (one mask per colour: red, blue, green, yellow) with area, fill,
  aspect and, when depth is measurable, depth-shape filters: tanks must be curved, containers flat if narrower than
  1.3 times their height. A blob gets a label only if exactly one of tank/container accepts it, so a colour-only
  blob of ambiguous aspect gets none. A dim band (V 40-69) asks for more saturation than normal light, so dim
  scenes are not rejected outright and grey, brown and dark cloth stay excluded (checked on synthetic images and in a finished
  dim-light run, `gen_dusk_002`, which rescued 2 of 2 and resolved the clue). Blobs cut by the image side or narrower than 0.45 m are dropped. A landmark is also
  dropped if it lies inside a person box, near three earlier person sightings (legs at close range), or less than
  0.15 m above the floor (the green base marker). Blue clothing on a survivor produced low-confidence blobs; the
  0.5 candidate floor and the 3-observation / 0.65-confidence confirmation gate keep these out of memory.
  Tanks are assumed taller than wide.
- **Person detection** uses pretrained YOLO11n (COCO, AGPL-3.0, Ultralytics)
  through ONNX Runtime on CPU at 2 Hz. It was not trained on this world. At
  close range the 0.36 m-high camera sees only legs, so survivor verification
  accepts a detection made *during* the approach (spec Section 9.4).
- **Deduplication** is spatial only: nearest same-class record within 0.8 m.
  An observation that is equally close to two records is logged as ambiguous
  and merged into neither. There is no appearance-based re-identification.
- **Route memory** is a list of Nav2 attempts and outcomes plus visited poses, an audit log: a failed route
  affects decisions only through the blocked region derived from it. A blocked region is recorded after Nav2 fails
  a goal twice, or a survivor approach is given up. It is `temporarily_blocked` for 120 s, or until a mission-manager goal
  (approach, revisit, return) inside it succeeds (explorer goals emit no `NAV_RESULT`, so they never clear it), and never erases map knowledge. Consumers only reorder goals by it.
- **ML classifier** (RandomForest, 18 LiDAR-sector features per candidate
  action) is trained on a 2D geometric simulator, not on Gazebo scans. Labels
  come from swept clearance along a 1 m motion primitive against ground-truth
  geometry, used offline only. It scores accuracy 0.887 and macro F1 0.854 on
  held-out worlds. It only biases frontier utility; Nav2 keeps collision
  authority. `RESTRICTED` is the weakest class (recall ~0.65).
- **Exploration** is greedy frontier selection (size − 0.5 × distance). It is
  not guaranteed to find survivors in any particular order. When no frontier is left, the explorer plans a bounded
  number of camera views (at most 90 ray casts per choice, 3 attempts per cell) so that reachable space the LiDAR
  cleared is also looked at, and only then reports completion. Frontier goals that fail repeatedly back off (30 s,
  60 s, ... up to 240 s); after 3 failures a frontier is given up so it cannot hold exploration until the time budget. Failures can come from
  load or TF delays, so before reporting completion every given-up frontier gets one more set of tries after a 45 s
  pause (`given_up_retry_rounds`, 1 by default); what is still given up is counted in the `EXPLORATION_COMPLETE`
  detail. A frontier's goal moves along the frontier after a failure, and view-goal failures are counted apart from
  frontier failures.
- **Residual frontiers** are not chased. A frontier is skipped if it is not reachable from the robot, or if the unknown area
  behind it is under 0.5 m2 (neither the robot nor a person fits). Reachable means: through cells that are not
  occupied, with unmapped cells counted as passable (Nav2 plans through them, and a door seen at a grazing angle
  leaves unknown cells between its free strips); a pocket closed by occupied cells (debris, a wall) stays unreachable.
  A thin unknown band is not skipped when it separates the robot from a mapped, navigable patch of 0.5 m2 or more
  (a doorway between two mapped rooms). A real doorway or unexplored room is kept. Leftover
  frontiers with negative utility are visited nearest first. The skipped counts are in the `EXPLORATION_COMPLETE`
  detail, and unmapped area beyond them is never counted as seen.
- **Clue search** visits up to 3 viewpoints (relevant side first) on the current costmap around the remembered
  landmark, then explores frontiers and plans camera views inside the clue region for at most 180 s. A clue closes
  `RESOLVED` when a survivor is rescued inside the region (or was rescued before the clue arrived and the region
  is viewed with nobody else recorded there), otherwise `UNRESOLVED` with the camera coverage in the reason. The time
  budget ends any search.
- **Single-sighting survivor candidates** are approached to check them.
  Confirmation still needs a fresh detection, and a candidate that is not
  re-detected after a bounded local search becomes STALE.
- **SLAM loop closure is disabled.** Simulated wheel odometry is accurate after
  the wheel-collision fix; in a long featureless corridor a wrong closure costs
  more than the drift it removes over a 15-min mission.
- **Perception skips frames** while the robot turns faster than 0.3 rad/s
  (image/TF timing risk). Nav2 search spins are limited to 0.2 rad/s so they
  still produce frames.

## Limits of the mission logic

- **Evidence before a rescue request (false-rescue rule).** Camera-to-person range of a detection up to 2.5 m counts as
  close. The mission asks the adapter for a confirmation only if the newest close person detection is no older than 10 s
  before the approach started (so a detection made during the approach counts however long the drive, a recovery spin or a
  turn took; arrival time does not matter) (in VERIFYING: made after arrival) and the contrary count is below 3. Contrary evidence is a landmark
  detection with confidence >= 0.75, seen from 1.0 to 2.5 m, within 0.6 m of the survivor record, in a frame with no
  person for that record (+1, cap 6; -1 per close person detection). Margins from the logged runs: the closest false
  person was 3.44 m (limit 2.5 m, margin 0.94 m); genuine rescues had logged detections at 0.61-1.62 m and gaps of 0.7-8.9 s
  (limit 10 s); the false one had 15 s. A refusal goes to VERIFYING, one local spin, then STALE; any later detection
  re-opens the record, but only for the two approach cycles the mission allows per survivor. After a distance refusal by the adapter, the second try needs no new close evidence (only legs are
  visible there) but is still refused at contrary >= 3. Contrary evidence never stops an approach. Left over: one false
  person detection from close up on something that is not a landmark would still be accepted, and a tank can also be
  accepted falsely if it is seen as a person from within 2.5 m. A genuine survivor whose
  close view shows only legs and who was last seen from beyond 2.5 m is refused and only re-opened by a later close detection.
- **Known limits of the evidence rule (reviewed, not changed).** The contrary range is measured on the landmark, not on
  the person record. The legs rule (`near_people`) can still suppress a landmark blob next to a real person when the
  detections were made from a similar range. After a person was hidden behind a tank, the contrary count recovers only
  with close person detections.
- **Legs rule.** A colour blob is dropped as "legs" only if three PERSON detections lie within 0.4 m and were made from at
  most 1.5 m further away than the blob is now, so far false detections cannot hide a close landmark.

- **Seen is not the same as empty.** A person in view can still be missed by the detector. Coverage only says the camera looked.
- **Low obstacles block coverage**, although the camera may see over them. This errs towards looking again.
- **At very close range** only legs are visible, so a cell next to the robot may count as seen without a usable view.
- **Rooms.** Doors wider than about 1.3 m do not separate rooms, and corridors narrower than about 1.4 m are not found as rooms. Both lead to a merged region or the stated circle fallback. Debris against a corridor wall can split it and make the region too small.
- **BEHIND** depends on the robot's first view of the landmark.
- **Shape labels** assume tanks taller than wide.
- **Active frontier goal is re-checked and watched for progress.** Each second the explorer re-applies the frontier
  clearance rule (0.35 m, occupied cells only) to the goal cell on the newest map. If it fails, the goal is dropped and
  another is chosen; the first drop records an arrival, not a failure (a repeat at the same place counts as one, so
  it is bounded). A goal also ends as a failure ("goal timed out: no progress") if the robot moved under 0.5 m in 40 s
  (`stall_timeout_sec`, `stall_min_move_m`); the 90 s total stays. Not covered: view goals (they already need mapped
  free cells with 0.35 m distance) and the approach path to the goal; checking the path would risk dropping real doorways.
  This does not free a robot that is already wedged: it only avoids choosing goals inside a gap the map shows as too narrow.
- **Time.** An unknown survivor count plus coverage makes missions longer. In large buildings the time budget, not full coverage, will end them. Measured runs in the default world used 643 s (`gen_001`) and 616 s (`gen_002`) of the 900 s sim-time budget, and
  the dim-light run `gen_dusk_002` 585 s; all three ended by themselves with 2 of 2 rescued.
- **CPU.** View planning is bounded by design (`candidates_per_patch`, `max_patches`) and measured at 40-210 ms per choice on synthetic 15x11 to 50x40 m buildings, on the explorer's single thread. If Nav2 timeouts rise, lower `candidates_per_patch` first. No acknowledge timeouts were seen in `gen_001`.
- **The 60 % rule at an outer wall.** A region that reaches an outer wall of the building contains unmapped cells
  (the outside) that count against the seen share, so "viewed" may never reach 60 % there. A clue that was already
  rescued before it arrived then cannot close early on coverage: the search runs to its end and the clue closes
  `UNRESOLVED` with the coverage text, which lists the unmapped area. A survivor rescued inside the region after the
  clue arrives still closes it `RESOLVED`.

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
