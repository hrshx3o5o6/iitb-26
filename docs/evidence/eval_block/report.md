# Evaluation report: batch block

## Runs

Runs: planned 1, attempted 1.

| run | world | variant | outcome | rescued | false rescues | detected | false landmarks | clues (outcome, clue-directed goal) | sensed contacts (chassis, guards) | est. wheel passes over plates (min gap m to 0.30 m keep-out disc / to legs; pose spacing) | nav failures | returned | time s | coverage | blockage | success |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ev_block_rw_0001_ml_on | rw_0001 | ml_on | completed | 4/4 | 1 | 4 | 0 | target_rescued_after (no goal), target_rescued_after (no goal) | 0 (none) | 1 of 4 (disc -0.017, legs 0.067, legs overlap: no; poses 3.0 s median, 83.0 s max apart) | 7 | True | 853.7 | 0.97 | spawned | no |

## Variant ml_on

- runs: n = 1 (planned 1), completed 1
- survivors rescued (pooled over runs with known truth; a run with no memory file counts 0): 4/4; runs without a memory file: 0
- mission success: 0/1 (95% Wilson 0.00-0.79)
- returned to base: 1/1 (95% Wilson 0.21-1.00)
- false rescues: 1
- sensed contact episodes (chassis and wheel guards only; nothing lower than about 6 cm is sensed): 0 in 1 of 1 runs measured
- ESTIMATED wheel/caster passes over survivor plates (from SLAM poses, not sensed): 1 survivor-passes in 1 run(s) with poses
- survivors detected: 4; false landmarks: 0; failed navigation goals: 7 (0 run(s) not measured)
- clues released: 2; with a clue-directed goal sent: 0
- mean position error of rescued survivors: 0.08 m
- median mission time of completed runs: 853.7 s
- mean map coverage: 0.97
- clue outcomes: not_released 0, stale_at_release 0, target_rescued_after 2, target_not_rescued 0, mismatch 0

## Warnings

- some runs were made from a dirty working tree
