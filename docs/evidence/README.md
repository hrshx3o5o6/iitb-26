# Run evidence

Trimmed copies of the runs cited in `docs/acceptance_matrix.md` (the full `runs/` directory is gitignored).

- `mission.log`: launch output filtered to RESQ-tagged lines (`[MISSION]`, `[MEMORY]`, `[CLUE]`, `[RESCUE]`,
  `[NAV]`, `[EXPLORE]`, `[ML]`, `[PERCEPTION]`) plus every WARN/ERROR line and process exits. Gazebo, Nav2 and
  SLAM INFO output is dropped; nothing is edited or reordered.
- `mission_summary.json`, `semantic_memory.json`: unchanged, as written by the mission and memory nodes.
- `map.png` + `map.yaml`: the saved occupancy map, converted from PGM (same pixels; `map_server` reads PNG).
- `*.txt`: output of the live check scripts (`check_rescue_gating.py`, `obstacle_test.py`, `tf2_echo`).

| Run | What it shows |
|---|---|
| `demo_004` | First full success after the odometry fix: 2 rescues, return to base |
| `demo_005` | Full success; afterwards the partial and full obstacle tests (A04, A19) and the gating check on the same stack |
| `demo_006` | Clue-led rescue: clue region search finds and rescues survivor 2, clue RESOLVED; TF chain capture |
| `demo_007` | Clue-led rescue again; a mixed-depth single sighting investigated and marked STALE, never rescued |
| `demo_008` | Live spoofed-rescue and unknown-id check (rejected); 1 rescue (survivor 2 lost to dropped frames) |
| `demo_009` | 1 rescue: survivor 2 seen during a no-tasks return and ignored (fixed) |
| `demo_010` | All review fixes: 2 rescues in 224 s, clue-led, C-0001 RESOLVED, no skipped-frame windows |
| `demo_011` | Repeat with all review findings closed: 2 rescues in 214 s, clue-led, C-0001 RESOLVED |
| `evidence_ambiguous_phantom` | Two candidate RED_TANK records: clue deferred as AMBIGUOUS, not silently resolved |
| `evidence_slam_loop_closure` | Loop closure on a drifted map: planner failures, ROUTE_BLOCKED, timeout return, SAFE_STOP |
| `evidence_odom_slip` | Odometry fault (13% rotation under-report): misplaced records; live A11/A13/A14 gating check |
| `evidence_async_deadlock` | A review-cycle regression: rescue confirmation service never replied (fixed in 311eae9) |
