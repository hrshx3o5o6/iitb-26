# Demo script (3–5 minutes)

## Before starting

```bash
scripts/setup_environment.sh        # once
scripts/fetch_person_model.sh       # once (host)
docker rm -f resq_demo 2>/dev/null  # clean slate
```

- World: `resq_disaster.sdf`, fixed layout and fixed ML seed (42). No random placement.
- Each mission writes to a fresh `runs/<mission_id>/`. The memory node refuses an existing one.
- Headless is the default. For visuals, run on a Linux host with a display:
  `ros2 launch resq_bringup resq_demo.launch.py headless:=false rviz:=true mission_id:=demo`.
  RViz shows the SLAM map, costmaps, scan, plan, frontiers, semantic markers and the perception debug image.

## Run

```bash
scripts/launch_demo.sh demo_live                               # terminal 1: full mission + log
docker exec -it resq_demo bash -lc 'source /ws/install/setup.bash; ros2 topic echo /resq/mission_state'   # terminal 2
```

## Narration, mapped to what the log shows

| # | Say | Point at (log / artifact) |
|---|---|---|
| 1 | "The robot starts at the base with no map and explores by choosing frontiers on the live SLAM map." | `[MISSION] Exploration started (no prior map)`, `[EXPLORE] N frontiers; chose (x, y) utility=…` |
| 2 | "A trained RandomForest scores each candidate direction from the LiDAR; it biases frontier choice, but Nav2 keeps collision authority." | `[ML] FORWARD=SAFE(0.01) TURN_LEFT=BLOCKED(0.98) …`, `EXPLORATION_DECISION … ML …` |
| 3 | "The camera finds the red tank; after three consistent observations it becomes a confirmed landmark with a map position." | `[PERCEPTION] RED_TANK candidate … map=(4.26,-0.51)`, `[MEMORY] LANDMARK_CONFIRMED L-0001` |
| 4 | "YOLO finds a person; memory merges repeated frames into one survivor record." | `[MEMORY] SURVIVOR_LOCATED S-0001 (0.86, 3.78)` |
| 5 | "The mission interrupts exploration, approaches, and re-checks the camera detection." | `EXPLORING -> APPROACHING_SURVIVOR`, `… camera re-detected survivor during approach` |
| 6 | "Rescue is only confirmed through the adapter; here it is the labelled local simulation adapter." | `[RESCUE] Confirmed: LOCAL-SIM-CONF-0001 (SIMULATED: robot within assistance radius (0.99 m))` |
| 7 | "Only now is the structured clue released." | `[CLUE] Released C-0001: BESIDE RED_TANK (radius 2.5 m) after LOCAL-SIM-CONF-0001` |
| 8 | "The resolver retrieves the tank record that was stored *before* the clue." | `[MEMORY] Landmark L-0001 retrieved; first seen t=…s (revision …)`, `CLUE_RESOLVED_TO_LANDMARK {… "landmark_predates_clue": true …}` |
| 9 | "Nav2 plans back to the remembered region using the current costmap; viewpoints were filtered on that costmap." | `PROCESSING_CLUE -> REVISITING_LANDMARK`, `[NAV] REVISIT goal …`, resolver reason `k/8 viewpoints free on current costmap` |
| 10 | "At each viewpoint it rotates slowly and looks; a second survivor is found by the camera." | `SEARCHING_CLUE_REGION`, `[NAV] SEARCH_SPIN`, `SURVIVOR_LOCATED S-0002` |
| 11 | "Second rescue confirmed; the clue is resolved because the survivor is within 2.5 m of the tank." | `Confirmed: LOCAL-SIM-CONF-0002`, `CLUE_STATUS C-0001 RESOLVED` |
| 12 | "All objectives done; it returns to base." | `-> RETURNING_TO_BASE: all objectives complete`, `-> MISSION_COMPLETE: returned to base` |
| 13 | "Everything is saved and can be audited." | `scripts/collect_demo_evidence.sh demo_live` (landmarks, survivors, clues, routes, revisit evidence, map) |

## Questions the run answers from its own records

| Question | Where |
|---|---|
| What has it explored? | `map.pgm`, `visited_poses` |
| Which landmarks, where? | `landmarks[]` (pose, confidence, observation count, first seen) |
| Which survivors detected / actually rescued? | `survivors[]` (`status`, `confirmation_id`) |
| Unresolved clues? | `clues[]` (`status`, `reason`, history) |
| Why the next location? | `[EXPLORE] … utility … [notes]`, `EXPLORATION_DECISION`, `STATE_TRANSITION` reasons |
| Which old memory record caused the revisit? | `mission_summary.json → revisit_evidence` (landmark id, `memory_reference_revision`, `landmark_first_seen` < `clue_received_at`) |
| Were current obstacles re-checked? | viewpoint costmap filter in the resolver reason; Nav2 planning on the live costmap; `ROUTE_BLOCKED` events |
| Did it return to base? | `mission_summary.json → returned_to_base`, `final_distance_to_base_m` |

Only show what the log shows. If a step does not happen in the live run, say so.
