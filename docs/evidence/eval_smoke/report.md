# Evaluation report: batch smoke

## Runs

Runs: planned 1, attempted 1.

| run | world | variant | outcome | rescued | false rescues | detected | false landmarks | clues (outcome, clue-directed goal) | sensed contacts (chassis, guards) | est. wheel passes over plates (min gap m to 0.30 m keep-out disc / to legs; pose spacing) | nav failures | returned | time s | coverage | blockage | success |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ev_smoke_rw_0001_ml_on | rw_0001 | ml_on | completed | 4/4 | 0 | 4 | 0 | target_rescued_after (no goal), target_rescued_after (no goal) | 0 (none) | 1 of 4 (disc -0.042, legs 0.064, legs overlap: no; poses 3.0 s median, 68.0 s max apart) | 3 | True | 616.6 | 0.96 | - | yes |

## Variant ml_on

- runs: n = 1 (planned 1), completed 1
- survivors rescued (pooled over runs with known truth; a run with no memory file counts 0): 4/4; runs without a memory file: 0
- mission success: 1/1 (95% Wilson 0.21-1.00)
- returned to base: 1/1 (95% Wilson 0.21-1.00)
- false rescues: 0
- sensed contact episodes (chassis and wheel guards only; nothing lower than about 6 cm is sensed): 0 in 1 of 1 runs measured
- ESTIMATED wheel/caster passes over survivor plates (from SLAM poses, not sensed): 1 survivor-passes in 1 run(s) with poses
- survivors detected: 4; false landmarks: 0; failed navigation goals: 3 (0 run(s) not measured)
- clues released: 2; with a clue-directed goal sent: 0
- mean position error of rescued survivors: 0.06 m
- median mission time of completed runs: 616.6 s
- mean map coverage: 0.96
- clue outcomes: not_released 0, stale_at_release 0, target_rescued_after 2, target_not_rescued 0, mismatch 0

## Warnings

- some runs were made from a dirty working tree
