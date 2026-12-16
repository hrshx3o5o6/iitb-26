# Plan: mission-generality

Make the mission logic work in buildings, and with survivor counts, it was not tuned for.
Owned here: the runtime nodes and their tests, `src/resq_interfaces`, `src/resq_bringup/config/resq.yaml`, and three docs.
`plans/random-worlds-eval.md` is implemented afterwards. Its prerequisite check (its step 1) is met by this plan.

Priority order: 1 stop too early; **9 camera coverage** (added late, ranks second); 2 rooms; 3 satisfaction; 4 relations;
5 landmarks; 6 blocked regions; 7 clues about people already rescued; 8 dimming.

## 1. Design decisions (do not reopen)

| Topic | Decision |
|---|---|
| Relation geometry | The resolver is the only authority. It rasterises the region where the relation holds and returns it in `ResolveClue`. The FSM only looks points up in it |
| Camera coverage | Perception is the authority for "a frame was searched for people from this pose". The explorer is the authority for "these cells have been seen", and publishes a coverage grid. The FSM reads that grid |
| Blocked regions | Memory is the authority, including expiry. It publishes only the active ones. The explorer and resolver only reorder by them |
| Finished exploring | No usable frontier **and** no worthwhile unseen patch, or the time budget ends it |
| Returning | Every return is interruptible except the time-budget return |
| BEHIND | On the far side of the landmark from where the camera was when the landmark was first observed |
| Clue statuses | Unchanged vocabulary. The viewer only knows `RESOLVED` and `UNRESOLVED` as end states; the reason text carries the detail |
| `routes` | Stay an audit log. A failed route affects decisions only through the blocked region derived from it |

Dusk-run failure this plan must fix (`runs/audit_dusk`): LiDAR cleared all frontiers in the survivor's room while the camera
pointed elsewhere, so the clue closed as "clue region explored". The survivor at (5.0, -2.6) was found about 50 s later by chance.
Four corridor spins had used about 200 s before that.

## 2. Files

Create:

| Path | Content |
|---|---|
| `src/resq_interfaces/msg/BlockedRegion.msg`, `BlockedRegionArray.msg` | Active blocked regions |
| `src/resq_exploration/resq_exploration/coverage.py`, `test/test_coverage.py` | Camera coverage and view planning, ROS-free |
| `src/resq_clue_resolver/resq_clue_resolver/rooms.py`, `test/test_rooms.py` | Room segmentation, ROS-free |
| `src/resq_mission_manager/resq_mission_manager/region.py`, `test/test_region.py` | Region and coverage lookups, ROS-free |

Modify: in `src/resq_interfaces`, `CMakeLists.txt`, `package.xml`, `msg/{LandmarkRecord,SemanticDetection,RescueClue}.msg`,
`srv/ResolveClue.srv`; `fsm.py`, `mission_node.py`; `resolver.py`, `resolver_node.py`; `frontier.py`, `explorer_node.py`;
`vision.py`, `perception_node.py`; `memory.py`, `memory_node.py`; their tests; the `package.xml` of the clue resolver, exploration
and mission manager packages; `resq.yaml`; `docs/architecture.md`, `docs/interfaces.md`, `docs/assumptions_and_limitations.md`.

The rescue adapter needs no code change: it passes relation and landmark strings through, and the resolver validates them.

## 3. Steps

Run `scripts/run_unit_tests.sh` after every step. It must pass each time (97 tests at the start).

### Step 1. Interfaces

- `BlockedRegion.msg`: `float64 x`, `float64 y`, `float32 radius_m`, `builtin_interfaces/Time stamp`, `string reason`.
- `BlockedRegionArray.msg`: `std_msgs/Header header`, `resq_interfaces/BlockedRegion[] regions`.
- `LandmarkRecord.msg`, append: `bool first_observer_valid`, `geometry_msgs/Point first_observer` (camera position in `map` at the
  first observation).
- `SemanticDetection.msg`, append: `geometry_msgs/Point observer_position` (camera position in `map` at the image stamp).
- `RescueClue.msg`: add constants `NORTH_OF`, `SOUTH_OF`, `EAST_OF`, `WEST_OF`, `BEHIND`; update comments.
- `ResolveClue.srv` response, append:
  - `nav_msgs/OccupancyGrid region`: 100 = relation holds, 0 = it does not; frame `map`
  - `string region_basis`: for example `within 2.5 m of L-0001`
  - `geometry_msgs/Point focus_center`, `float32 focus_radius_m`: circle that encloses the region
- Add `nav_msgs` to `CMakeLists.txt` (`find_package` and `DEPENDENCIES`) and `package.xml` (`<depend>`). Register both messages.

Run `scripts/build.sh`. It must exit 0.

### Step 2. Unknown survivor count and interruptible return (`fsm.py`, `mission_node.py`)

- `target_rescues <= 0` means unknown. Helper `_target_met()`: `target_rescues > 0 and len(rescued) >= target_rescues`.
  The dataclass and node defaults stay 2, so existing tests keep their meaning. `resq.yaml` sets 0 in step 10.
- `_next_task` order: (1) pending survivors; (2) if `_target_met()`, return to base with reason
  `all objectives complete (N rescues)`, interruptible; (3) active clue; (4) clue queue; (5) explore; (6) return with reason
  `no reachable frontiers and no remaining tasks`, interruptible. Drop the old `not self.deferred_clues` condition:
  `_return_to_base` already closes open clues with a reason. It must now also clear `resolution` and `search_goals`.
- Only the time-budget return passes `interruptible=False`.
- `on_survivor` while returning: ignore if the return is not interruptible or `now >= deadline(robot_xy)`. Otherwise approach.
- `on_clue`: set `received_at` here with `setdefault(now)`. While returning: if interruptible and the target is not met, stop
  exploration and process the clue. Otherwise emit `SET_CLUE_STATUS UNRESOLVED`, reason `mission returning: <return_reason>`.
- On a confirmed rescue set `exploration_complete = False`. The explorer re-reports completion after about 8 s if nothing is left.
- Distance-aware reserve: `deadline(robot_xy=None)` uses
  `reserve = max(return_buffer_sec, distance_to_base / return_speed_mps)`. New config `return_speed_mps = 0.14`: nominal
  0.22 m/s divided by 1.6 for detours. A missing or non-finite pose uses `return_buffer_sec`. The time-budget reason prints the reserve used.

New tests in `test_fsm.py`:

1. Target 0: after 2 and 3 rescues the state is `EXPLORING`, not returning.
2. Target 0: exploration complete leads to a return; a survivor seen then is approached; after the rescue, exploration resumes.
3. Target 2: a third survivor seen on the way home is approached, then the robot returns again.
4. Target 2 met, then a clue arrives while returning: closed `UNRESOLVED`, still returning.
5. Target 0: a clue arriving during a no-frontier return is processed.
6. Reserve: timeout 900, buffer 120. At 28 m from base `tick` returns at t=700 and not at t=699. At the base it returns at t=780.

### Step 3. Camera coverage core (`coverage.py`)

Reuse `GridInfo`, `Blacklist`, `has_clearance` and `find_frontiers` from `frontier.py`. Use numpy and cv2; add
`python3-opencv` to the exploration `package.xml`.

```
@dataclass CoverageConfig:
    resolution_m=0.1; half_extent_m=40.0; free_threshold=25; occupied_threshold=65
    hfov_rad=1.2; edge_margin_rad=0.05; person_range_m=5.0
    ray_step_m=0.05; max_unknown_run=3; recent_view_sec=6.0
    min_unseen_area_m2=0.5; min_unseen_width_m=0.3
    robot_clearance_m=0.25; reach_margin_m=0.45; view_clearance_m=0.35
    view_spacing_m=0.5; max_patches=3; candidates_per_patch=30
    min_view_gain_m2=0.3; max_view_attempts=3

@dataclass ViewGoal: x, y, yaw, gain_m2, cells            # cells = predicted lattice cells (row, col arrays)

class CameraCoverage(cfg, centre_xy=(0.0, 0.0)):
    views: int; last_view_stamp: float
    add_view(x, y, yaw, stamp, grid=None, info=None) -> None
    on_map(grid, info, now) -> None
    seen_at(x, y) -> bool
    classify(grid, info, robot_xy, frontiers) -> (np.ndarray int8, GridInfo)
    plan_view(grid, info, robot_xy, scope=None, blacklist=None, now=0.0) -> Optional[ViewGoal]
    record_attempt(goal) -> None
    stats(scope=None) -> (seen_m2, unseen_m2, open_m2)     # from the last classify result
```

**Storage.** `seen` (bool) and `attempts` (uint8) are fixed arrays in a world-aligned 0.1 m lattice of 80 x 80 m around the start
pose, so SLAM moving the map origin does not matter. Ignore cells outside it.

**Marking a view.** Cast rays across `hfov_rad - 2 * edge_margin_rad`, at most 0.02 rad apart, sampling every 0.05 m up to
`person_range_m`. Compute all samples as arrays, not in a Python loop. A ray stops at the first occupied cell, or after
`max_unknown_run` unknown samples in a row (thin unknown streaks between laser rays do not block it). Mark only free cells before the stop.
The map lags the camera by up to 2 s, so keep views from the last `recent_view_sec` and cast them again in `on_map`.

**Reachable space.** Navigable = free and at least `robot_clearance_m` from occupied cells (`cv2.distanceTransform`), limited to the
connected component at the robot, or the nearest navigable cell within 0.5 m. Reachable = free cells within `reach_margin_m` of that
component. This excludes specks of free space beyond walls.

**Classes in the published grid:**

| Value | Meaning |
|---|---|
| 100 | Reachable and seen |
| 0 | Unseen, in a patch worth visiting |
| 1 | Unseen sliver, ignored |
| 2 | Unseen after `max_view_attempts` tries, given up |
| 50 | Cell of a usable frontier (unmapped space beyond it) |
| -1 | Anything else |

A patch is worth visiting if, after a 3 x 3 cell morphological opening (0.3 m), an 8-connected component still covers
`min_unseen_area_m2`. Everything else unseen is a sliver. Set given-up cells aside before forming patches.

`stats`: seen = value 100; unseen = values 0, 1, 2; open = values 0, 2, 50. All in m2, limited to the scope circle if given.

**Choosing a view:**

1. Take the `max_patches` patches nearest the robot that have cells in scope. The anchor is the patch cell nearest its centroid.
2. Candidates are navigable cells on a `view_spacing_m` lattice with `view_clearance_m` clearance, at least 0.5 m from the anchor
   and not blacklisted. Keep the `candidates_per_patch` nearest each anchor.
3. For each candidate cast 360 degrees once (120 rays, range `person_range_m - 0.5`). For 12 headings 30 degrees apart, count the
   value-0 in-scope cells inside `hfov_rad - 2 * edge_margin_rad - 0.1`.
4. Return the candidate and heading with the largest `gain_m2 / (distance_m + 1.0)`, requiring `gain_m2 >= min_view_gain_m2`.
   Return `None` if there is none.

At most 90 casts per choice, only when a new goal is needed. This is bounded on purpose.

**Termination.** After each view goal, reached or failed, `record_attempt` adds 1 to every predicted cell that is still unseen. Cells
at `max_view_attempts` become class 2 and stop attracting goals, so the number of view goals is finite.

Tests in `test_coverage.py`:

1. Open room, one view: a cell 3 m ahead is seen. Cells 3 m behind, 6 m ahead, and 45 degrees off axis are not.
2. A wall blocks the view; cells behind it stay unseen. Same for an unknown band 0.3 m thick. A one-cell unknown streak does not block.
3. A view cast before its area is mapped marks nothing. After `on_map` within 6 s it does; after 10 s it does not.
4. A map whose origin shifts by (-1.37, -0.62) keeps the same world cells seen.
5. A 0.2 m wide unseen strip is class 1. A 1 x 1 m unseen patch is class 0.
6. Free cells in a closed room the robot cannot reach are -1.
7. `record_attempt` three times without new views: the cells become class 2 and `plan_view` returns `None`.
8. **Dusk reproduction**, below.

Dusk reproduction. Grid at 0.05 m, everything inside the walls mapped, unknown outside. Walls are 0.15 m thick. Corridor
x[-1.5, 12.5] y[-1, 1]. Room C x[3, 12.5] y[-5, -1] with one door x[6.0, 6.9]. An occupied disc of radius 0.15 m at (5.0, -2.6).
Views as (x, y, yaw):

- full spins (yaw every 0.3 rad) at (3.35, 0.44), (2.96, -0.48), (5.18, 0.44), (5.56, -0.48)
- single views (5.69, -0.45, -0.31), (6.22, -0.65, -0.74), (6.48, -1.18, -1.41), (6.43, -1.83, -1.74), (6.30, -2.47, -1.81),
  (5.69, -2.31, 2.52), (5.44, -2.82, -1.90)

With robot (5.44, -2.82) and scope (4.26, -0.48, 2.5), assert:

- `find_frontiers(..., focus=scope)` returns `[]`: the old rule would have finished here.
- `seen_at(4.7, -2.6)` is False, and `stats(scope)` open area is at least 0.5 m2.
- `plan_view` returns a goal. Loop: move the robot to the goal, `add_view`, `record_attempt`, `classify`. It ends with `None`
  within 12 goals, and then `seen_at(4.7, -2.6)` is True.

### Step 4. Connect coverage: perception, explorer, mission

**Perception.** After the yaw-rate check, look up the camera transform once at the image stamp; drop the frame if it fails. Use that
transform for every detection (`tf2_geometry_msgs.do_transform_point`), and set `observer_position` from its translation.
Add to `vision.py` `optical_yaw(qx, qy, qz, qw) -> float`, the map heading of the optical +z axis:
`atan2(2 * (qy * qz - qw * qx), 2 * (qx * qz + qw * qy))`.

After `detector.detect` returns, publish the camera pose on `/resq/perception/views` (`geometry_msgs/PoseStamped`, frame `map`, image
stamp, yaw from `optical_yaw`, depth 20). Publish nothing for skipped frames, or if the person model is missing: those frames were not
searched for people.
Test: quaternion (-0.5, 0.5, -0.5, 0.5) gives yaw 0. The same rotated by +90 degrees about map z gives pi/2.

**Frontier bookkeeping (`frontier.py`).** An unreachable frontier currently keeps exploration alive forever, because completion ignores
the cooldown. Extend `Blacklist`, keeping its constructor:

- `add`: the nth failure within `separation_m` blocks for `duration_sec * 2**(n - 1)`, at most 240 s.
- `failures(x, y) -> int`: failures recorded within `separation_m`, never expiring.
- `reached(x, y, now)`: the second arrival within `separation_m` of an earlier one counts as a failure, because the frontier did not clear.

Tests: one failure expires after 30 s and the second after 60 s; `failures` counts; a second `reached` blocks.

**Explorer.**

- Subscribe to the views. Keep the latest map as an array, converted once per map message, and call `on_map` there.
- Focus message: accept `[x, y, frontier_radius]` or `[x, y, frontier_radius, view_radius]`. With 3 values both radii are equal.
- `step()` without an active goal: choose a frontier as now. If none is available and `coverage.views > 0`, call `plan_view` with the
  view circle as scope, or no scope without a focus. Do this during frontier cooldown too. With `views == 0` keep the frontier-only
  behaviour.
- Send a view goal with the planned yaw, and publish event `VIEW_GOAL` with position, yaw and gain. Track `goal_kind`
  (`FRONTIER` or `VIEW`).
- View goal active: cancel it once 80 % of its cells are seen. Do not apply the "goal area now mapped" rule.
- View goal reached: wait until a view stamped after arrival exists, or 3 s pass, then call `record_attempt`. The robot must not drive
  off before a frame is processed. On failure or timeout: blacklist, then `record_attempt`.
- Nothing left = no goal can be chosen, and every remaining frontier has at least `max_frontier_failures` (3) failures. Count
  `empty_checks` as now, then raise the existing events. Their detail is
  `no usable frontier; camera saw {p}% of reachable space, {u} m2 unseen`, for the focus circle or overall. With no views:
  `camera coverage unknown`.
- Every 2 s, if the map or the views changed and whether or not exploration is enabled, run `classify` and publish
  `/resq/exploration/coverage` (`OccupancyGrid`, latched, depth 1).

**FSM and mission node.** `region.py`:

```
@dataclass RegionMask: resolution, origin_x, origin_y, cells (bool array [row, col])
    contains(x, y) -> bool
@dataclass CoverageStats: seen_m2, unseen_m2, open_m2;  property seen_fraction
class CoverageView(grid int8 array, resolution, origin_x, origin_y)
    stats(region: Optional[RegionMask] = None) -> CoverageStats
```

- `MissionLogic.coverage: Optional[CoverageView] = None`, set by the node on each coverage message. Add `python3-numpy` and
  `nav_msgs` to the mission `package.xml`.
- `_coverage_text(region) -> str`: `camera saw 62% of the region (7.4 m2 unseen)`, or `camera coverage unknown`.
- `_focus_reason` becomes `{why}; viewpoints reached|unreachable; {coverage text}; no survivor detected`. The region is
  `(self.resolution or {}).get("region")`. Change the `why` from `clue region explored` to `clue region search finished`.
- The no-frontier return reason gains `; {overall coverage text}`.
- New config `clue_spin_viewpoints: int = 8`. After that many viewpoint spins for a clue, drop the remaining viewpoints and start the
  focus search. `resq.yaml` uses 1: coverage-driven views replace blind spins that take over 30 s each.
- `SET_EXPLORATION_FOCUS` data gains `view_radius`. It is the region radius; for `INSIDE` it is the frontier radius, since the room
  may not be fully mapped. The node sends 4 values.
- Mission summary gains `target_rescues` and `camera_coverage` (`seen_fraction`, `unseen_m2`, or null).

The 180 s focus timeout and the mission deadline still end any search, so coverage can never hold the robot past its budget.

Keep the state text `exploring unmapped part of clue region (r=X.X m)` exactly: `scripts/export_replay.py` parses it.

FSM tests: an `UNRESOLVED` reason contains the percentage when coverage is set and `camera coverage unknown` when not; with
`clue_spin_viewpoints=1`, one spin leads straight to the focus; the deadline returns the robot while the focus is still running.

### Step 5. First-observer record (`memory.py`, `memory_node.py`)

- `Observation` gains `observer: Optional[Tuple[float, float]] = None`. `LandmarkRecord` gains `observer_x`, `observer_y`
  (`Optional[float] = None`), set only when the record is created.
- The schema version stays 1: the change is additive and old files load with `None`.
- The node fills the observer from the detection, and fills the two new `LandmarkRecord.msg` fields.

Tests: later observations do not change the observer; save and load round-trips it; a record without the keys loads as `None`.

### Step 6. Rooms from the live map (`rooms.py`)

```
@dataclass RoomConfig: doorway_max_width_m=1.35; landmark_clear_m=0.6; wall_join_m=0.35; furniture_max_extent_m=1.5
    grow_m=1.0; seed_snap_m=0.75; min_area_m2=1.5; max_area_m2=60.0; tolerance_m=0.15
@dataclass RoomMask: resolution, origin_x, origin_y, cells, area_m2;  contains(x, y)
find_room(grid, resolution, origin_x, origin_y, seed_xy, cfg) -> Tuple[Optional[RoomMask], str]   # (room, reason)
```

1. Occupied = value >= 65. Close gaps with a `wall_join_m` kernel, because distant walls are dotted.
2. Connected components with a bounding box under `furniture_max_extent_m` are furniture. Remove them from the walls.
3. Passable = free cells (<= 25) closed with a 5 x 5 kernel, plus the filled hulls of furniture, minus walls.
4. Copy the walls and erase them within `landmark_clear_m` of the seed. Use this copy only for the distance transform, so a landmark
   standing against a wall does not split its own room. The radius is below half of `doorway_max_width_m`, so it cannot open a wall.
5. Core = passable and farther than `doorway_max_width_m / 2` from those walls. Label it with 8-connectivity.
6. Grow all cores together through passable cells for `grow_m`, one cell per iteration. The first label to arrive keeps the cell.
   Two masks are enough: the candidate room and all others.
7. The room is the label of the nearest labelled cell within `seed_snap_m` of the seed. To settle step 6, pick the core nearest the seed
   by growing, not by straight-line distance, which could cross a wall.
8. Reject it (`None` plus a reason) if there is no label, or the area is outside `min_area_m2` to `max_area_m2`.
9. Dilate the result by `tolerance_m` to allow for survivor position bias.

Tests on synthetic 0.05 m grids with 0.15 m walls:

1. Two 4 x 4 m rooms joined by a 1.0 m door: the seed's room contains its own centre and corners, not the other centre.
2. Repeat with door widths 0.9 and 1.2 m.
3. A 1.65 m wide corridor with a room off it, seed in the corridor: the corridor is returned and the room centre is not in it.
4. A 0.7 m wide tank against the wall of a 1.85 m corridor, seed on its surface: both corridor ends are in the region.
5. A 0.5 m box in the middle of a room does not split it.
6. A dotted wall (every third cell occupied) still separates the rooms.
7. A 10 x 10 m open hall returns `None`, reason mentions the area. An all-unknown map returns `None`.

### Step 7. Relations and region output (`resolver.py`, `resolver_node.py`)

Relations: `NEAR`, `BESIDE`, `INSIDE`, `NORTH_OF`, `SOUTH_OF`, `EAST_OF`, `WEST_OF`, `BEHIND`.

| Relation | Holds when | Default radius |
|---|---|---|
| NEAR, BESIDE | Distance <= radius | 2.5, 1.5 m (unchanged) |
| Directional | Distance <= radius and bearing within 60 degrees of the axis | 3.0 m |
| BEHIND | As directional; axis points from the first observer position through the landmark | 3.0 m |
| INSIDE | In the room found by `find_room`. Fallback: distance <= the clue radius, else the NEAR default | room, or 2.5 m |

- North is map +Y rotated counter-clockwise by `north_offset_deg` (default 0). East is north minus 90 degrees.
- BEHIND is defensible because it uses the robot's recorded viewpoint and invents no "front" for a symmetric object. Without an
  observer, return `UNSUPPORTED` with that reason.
- The INSIDE fallback is a plain circle and says so. `region_basis` = `within 2.5 m of L-0001 (room not separable: <reason>)`.
- As today, distances ignore walls. The baseline clue depends on that.

API changes:

- `ResolverConfig` gains `default_direction_radius_m=3.0`, `direction_half_angle_deg=60.0`, `north_offset_deg=0.0`,
  `viewpoint_min_separation_m=1.5`, `max_search_viewpoints=3`. `landmark_types` defaults to all 8 labels.
- `LandmarkView` gains `observer: Optional[Tuple[float, float]] = None`.
- Delete `Room`. `resolve(clue, landmarks, now, cfg, room_finder=None)`, where `room_finder(x, y)` returns `(RoomMask or None, reason)`.
- `Resolution` gains `heading_rad: Optional[float]` and `basis: str`. `room` holds the `RoomMask`.
- `relation_satisfied(relation, landmark_xy, point_xy, radius_m, room=None, heading_rad=None, half_angle_rad=math.radians(60))`.
  `INSIDE` with `room=None` uses the radius.
- `rasterize_region(clue, res, cfg, resolution=0.1) -> (cells, origin_x, origin_y)` calls `relation_satisfied` at every cell centre of
  the region's bounding box. This is the runtime use of that function.
- `enclosing_circle(...)`: for NEAR, BESIDE and the fallback, exactly the landmark and radius. Otherwise the cell centroid and the
  largest distance from it to a region cell.
- `search_viewpoints(center, robot_xy, cfg, is_free, in_region=None, is_blocked=None)`. Sort by
  `(is_blocked, not in_region, distance to robot)`. Then keep poses at least `viewpoint_min_separation_m` apart, up to
  `max_search_viewpoints`. Relevant side first, others as fallback.

Node: subscribe to `/map` (latched) and pass `find_room` on the latest map as `room_finder`. With no map the fallback applies. Fill the new
response fields, and add the basis to `reason`. Remove the `rooms` parameter and `_room`. Add `python3-numpy` and `python3-opencv` to
`package.xml`.

New tests: each compass relation accepts its axis and 50 degrees off, rejects 70 degrees off and the opposite side; a 90 degree north
offset turns NORTH_OF into map -X; BEHIND with observer (0, 0) and landmark (4, 0) accepts (5.5, 0) and rejects (2.5, 0); BEHIND without an
observer is `UNSUPPORTED`; viewpoints put the relevant side first and blocked ones last; every true raster cell satisfies the relation.

Changed tests in `test_resolver.py`:

- `test_inside_without_rooms_unsupported`: rename to `test_inside_without_room_uses_bounded_fallback`. Now `REGION_READY`, radius 2.5,
  basis contains `room not separable`.
- `test_inside_with_room`: use a `RoomMask` and `room_finder` in place of the rectangle.
- The import line drops `Room`.

### Step 8. Satisfaction and clues about people already rescued (`fsm.py`)

The resolution dict gains `region: RegionMask`, `basis: str`, `focus: (x, y, r)`. `_focus_clue_region` uses `focus` in place of
target and radius.

State to add: `rescued_at: Dict[sid, {"xy", "t"}]`; `credited: Dict[sid, clue_id]`; `known: Dict[sid, rec]`, updated first in
`on_survivor`; `refreshing: bool`.

**Rule.** Consider rescued survivors whose position is in the region. Exclude the clue's own source survivor, and anyone already credited
to another clue.

| Case | Result |
|---|---|
| One was rescued at or after the clue's `received_at` | `RESOLVED`: `survivor S rescued {basis}`. Credit S |
| One was rescued before it, the region is viewed, and no unrescued person is recorded there | `RESOLVED` at once: `S was already rescued {basis} before this clue arrived; {coverage}; no other person seen`. Credit S |
| One was rescued before it, but the region is not viewed | Keep searching. Apply the row above as soon as it becomes true |
| Search ends and the region is still not viewed | `UNRESOLVED`: `{focus reason}; S, rescued before this clue, is in the region but another person cannot be ruled out` |
| Nobody matches | Search as usual, then `UNRESOLVED` with the focus reason |

- Viewed = coverage is known and `stats(region).open_m2 < viewed_max_open_m2` (new config, 0.5). Given-up cells and usable frontiers count
  as open, so an area the camera never saw blocks early closing.
- Unrescued person recorded = any `known` record in the region whose status is neither `RESCUED` nor `STALE`.

**Where it runs.** `_try_close_clue(now)` is called on `REGION_READY` before navigating, after a confirmed rescue, after each
`SEARCH_SPIN`, and in `_next_task` before continuing an active clue. `_end_unfound(why)` replaces the direct `UNRESOLVED` call at the end
of the focus. It tries the rule first.

**INSIDE refresh.** The room grows as it is mapped. For `INSIDE`, ask the resolver again (a) after a confirmed rescue that did not close
the active clue, and (b) once per clue when the viewpoints are used up, before the focus starts. Reuse `PROCESSING_CLUE` with
`refreshing=True`. On `REGION_READY` replace only `region`, `basis` and `focus`, and keep `search_goals`. On any other status, or a
reply timeout, keep the old region. Then call `_next_task`.

`_next_task` needs one more branch: an active clue with a resolution, no search goals and no focus calls `_focus_clue_region`.

`revisit_goal_sent` starts False and becomes True when the first revisit goal is sent.

**Landmark retries.** `on_landmark_update(now, landmark_type="", landmark_id="")`. Re-resolve only if a deferred clue has that type and
the id is not among its known ambiguous candidates. Empty strings keep the old behaviour. The node passes both. This stops exploration
being restarted every 3 s by unrelated landmarks.

Existing test change: the helper `ready()` in `test_fsm.py` gains `region` (disc of radius 2 at (6, 4)), `basis` and
`focus=(6.0, 4.0, 2.0)`. No existing assertion changes.

New tests:

1. A directional region rejects a rescue inside the radius on the wrong side. The clue stays active.
2. Already rescued and viewed: closed without any `NAVIGATE` to a viewpoint.
3. Already rescued, coverage has 2 m2 open: the search runs. After coverage improves and the spin ends, it closes `RESOLVED`.
4. As 3, coverage never improves: `UNRESOLVED`, reason says another person cannot be ruled out.
5. Coverage unknown: never closed early.
6. Only the source survivor is in the region: normal search. Likewise for a survivor credited to another clue.
7. An `UNREACHABLE` survivor in the region prevents early closing.
8. INSIDE: a rescue outside the old region but inside the refreshed one gives `RESOLVED`. A refresh timeout keeps the old region.
9. A landmark of another type does not trigger a re-resolve.

### Step 9. Landmarks, dimming, blocked regions

**Labels (`vision.py`).** One mask per colour, shared by its tank and container class. A blob gets a label only if exactly one class
accepts it, so a blob can never have two labels.

| Colour | Hue | Min S, normal (V 70-255) | Min S, dim (V 40-69) |
|---|---|---|---|
| RED | 0-10 and 170-180 | 120 | 150 |
| YELLOW | 20-35 | 120 | 150 |
| GREEN | 45-85 | 120 | 150 |
| BLUE | 100-130 | 150 | 150 |

The dim band asks for more saturation, because dark greys and browns have unstable hue. The tank in `runs/start_view.png` is about
BGR (26, 24, 110): scaling brightness keeps its saturation near 200, so it passes down to about 40 %.

| Class | Aspect (w/h) | Depth shape, when measurable |
|---|---|---|
| TANK | 0.3-0.95 | Curved |
| CONTAINER | 0.6-3.5 | Flat if aspect < 1.3; not checked above |

- Curvature: median depth of the blob's own pixels in three vertical bands (5-15 %, 45-55 %, 85-95 % of the width; middle half of the
  height). Value = (mean of the outer bands - centre) / half-width in metres. Curved means >= 0.2: an upright cylinder gives about
  0.4 and a flat face 0. Fewer than 5 valid pixels in a band means not measurable.
- Not measurable: aspect alone decides. Both classes accept 0.6-0.95, so such a blob gets no label.
- Drop blobs touching the left or right image border (width unknown), and blobs narrower than `min_width_m` (0.45 m).
- `HsvClass` gains `shape: str = ""` (`CYLINDER`, `BOX`, or no check) and `min_width_m: float = 0.45`.
- `detect_color_landmarks(bgr, classes=DEFAULT_HSV_CLASSES, kernel_px=5, depth_m=None, fx=None)`. Without depth, skip the width and
  curvature checks.

**False landmarks (perception node).** Handle people before landmarks in each frame, then drop a landmark if:

1. it lies inside a person box (existing rule);
2. it is within 0.4 m of at least 3 earlier PERSON detections in `map` (keep the last 200). This covers close range, where only the legs
   are visible and YOLO finds nobody. Function `near_people(xy, people, radius_m=0.4, min_count=3)`;
3. its map height is below `landmark_min_height_m` (0.15). The rescue base is a flat **green** 1 x 1 m floor marker and would
   otherwise become a `GREEN_CONTAINER`.

Grey walls fail the saturation test. Parameters: `hsv_<COLOR>_ranges` once per colour, shape filters still per label.

Add the six new colours to `LANDMARK_COLORS` in `memory_node.py`.

Tests in `test_vision.py`:

1. Each of the 8 labels from a synthetic blob with matching depth. A colour-only image of aspect 0.8 gets no label.
2. A flat, half-hidden container of aspect 0.7 is a CONTAINER, not a TANK. A curved blob of aspect 1.1 gets no label.
3. The red tank colour above is found at 100, 60 and 45 % brightness, and not at 25 %.
4. Nothing is found at 100, 60 or 45 % brightness for wall grey BGR (184, 191, 191), debris brown (77, 90, 102), floor (128, 140, 140),
   or dark cloth (60, 45, 40).
5. A blob touching the side border, or 0.35 m wide, is dropped.
6. `near_people` needs 3 sightings within 0.4 m.
7. A floor marker 1 to 2 m ahead with a 0.36 m high camera: `robust_depth` and `back_project` give a height below 0.15 m. A 0.7 m tall
   container at 2 m gives more.

No existing vision test needs to change.

**Blocked regions.**

- `MemoryConfig.blocked_region_expiry_sec = 120.0`. `active_blocked_regions(now)` returns entries that are still
  `temporarily_blocked` and younger than that. Nothing is deleted.
- `clear_blocked_regions(x, y, stamp)` sets status `cleared` on active entries containing the point. Call it on a successful `NAV_RESULT`.
- The memory node publishes `/resq/memory/blocked_regions` (latched) every 2 s and on change.
- The explorer raises `ROUTE_BLOCKED` (JSON `x`, `y`, `radius_m` 0.5, `reason`) on the second failure at one place. The FSM raises it
  when it gives up on a survivor approach, using the failed goal.
- `find_frontiers(..., blocked: Sequence[Tuple[x, y, radius]] = ())`: a frontier goal within `radius + clearance_m` is sorted after all
  unblocked ones and noted `recently blocked`. It is never removed. A penalty would not work: utilities range from about 1 to over 60.
- The resolver passes `is_blocked` to `search_viewpoints`.

Tests: active, expired and cleared regions in memory, with the record kept; a blocked larger frontier sorts after a smaller one, and
first again without the region; FSM give-up emits `ROUTE_BLOCKED`.

### Step 10. Configuration (`resq.yaml`)

- `mission_manager`: `target_rescues: 0   # 0 = unknown count`, `return_speed_mps: 0.14`, `clue_spin_viewpoints: 1`,
  `viewed_max_open_m2: 0.5`. Declare each in the node.
- `frontier_explorer`: `max_frontier_failures: 3`, `camera_hfov_rad: 1.2`, `person_range_m: 5.0`, `min_unseen_area_m2: 0.5`,
  `min_view_gain_m2: 0.3`, `max_view_attempts: 3`.
- `perception`: `landmark_min_height_m: 0.15`.
- `semantic_memory`: `blocked_region_expiry_sec: 120.0`.
- `clue_resolver`: all 8 `landmark_types`; delete `rooms` and its comment; add `default_direction_radius_m: 3.0`,
  `direction_half_angle_deg: 60.0`, `north_offset_deg: 0.0`, `viewpoint_min_separation_m: 1.5`, `max_search_viewpoints: 3`,
  `doorway_max_width_m: 1.35`.
- Leave `rescue_adapter.clues` and `ml_penalty_weight` as they are.

### Step 11. Full run, then docs

Run acceptance (section 4) first, so the docs state measured behaviour. Then update:

- `architecture.md`: coverage in the diagram and design rules, mission flow steps 2 and 7-11, interruptible return, package map.
- `interfaces.md`: new topics, message and service fields, relation table, blocked-region lifecycle, `VIEW_GOAL`, wider use of
  `ROUTE_BLOCKED`, coverage grid values, 4-value focus message.
- `assumptions_and_limitations.md`: replace the `INSIDE`, clue vocabulary and landmark rows, the time-limit row, and the route-memory
  and clue-search notes. Add the limits in section 6.

## 4. Acceptance

| # | Command | Pass |
|---|---|---|
| 1 | `scripts/run_unit_tests.sh` | Exit 0. More than 97 tests. Only the existing tests named in steps 7 and 8 changed |
| 2 | `scripts/build.sh` | Exit 0 |
| 3 | `grep -rn "room_a\|room_b\|room_c" src/resq_*/resq_* src/resq_bringup/config` | No output |
| 4 | `scripts/launch_demo.sh gen_001` | See below |

For the full run, check first with `docker ps` that no simulation is running. Wait for `runs/gen_001/mission_summary.json`, then stop only
`resq_demo`. Full exploration takes longer than the old demo. `demo_014` ran at about 0.6 of real time, so a mission that uses its
900 s can take about 25 minutes. Passing means:

- `final_state` is `MISSION_COMPLETE` and `returned_to_base` is true.
- Both survivors are rescued, each once, and no third record is `RESCUED`.
- `return_reason` is not `all objectives complete`.
- `camera_coverage` is not null. If exploration ended by itself, the log has `EXPLORATION_COMPLETE` with a coverage percentage.
- C-0001 ends `RESOLVED`, or `UNRESOLVED` with a reason that states coverage.
- `semantic_memory.json` has no landmark other than `RED_TANK` and `BLUE_CONTAINER`, so the green base marker was ignored. The `RED_TANK`
  record has an observer position.

If it fails, report it and diagnose. Do not tune thresholds to this world. If Nav2 acknowledge timeouts appear, rerun once on an idle
machine and report both runs.

Optional: repeat with the dusk world that exposed the coverage failure, via
`world:=/ws/<path inside the repo>`. Do not commit that world.

## 5. Out of scope

- `src/resq_simulation`, `src/resq_robot_description`, `scripts/`, launch files, world overlays (random-worlds-eval owns them).
- The viewer, the Docker image, Nav2 and SLAM parameters.
- Training or fine-tuning any model; new dependencies.
- Retrying `UNREACHABLE` survivors; choosing between ambiguous landmarks; appearance-based re-identification.
- The organizer adapter.

## 6. Risks and limits to document

- **Seen is not the same as empty.** A person in view can still be missed by the detector. Coverage only says the camera looked.
- **Low obstacles block coverage**, although the camera may see over them. This errs towards looking again.
- **At very close range** only legs are visible, so a cell next to the robot may count as seen without a usable view.
- **Rooms.** Doors wider than about 1.3 m do not separate rooms, and corridors narrower than about 1.4 m are not found as rooms. Both
  lead to a merged region or the stated fallback. Debris against a corridor wall can split it and make the region too small.
- **BEHIND** depends on the robot's first view. An organiser may mean something else.
- **Shape labels** assume tanks taller than wide. The generated worlds meet this.
- **Time.** Unknown count plus coverage makes missions longer. In large buildings the time budget, not full coverage, will end them.
- **CPU.** Work is bounded by design but not yet measured. If Nav2 timeouts rise, lower `candidates_per_patch` first.
- **Other plan.** It accepts directional targets within 30 degrees and assumes radius 0 means the default. Both hold. Its green-marker
  and end-on-container risks are handled in step 9.
