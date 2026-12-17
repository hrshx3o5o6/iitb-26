# Evaluation report: batch accept

## Runs

Runs: planned 2, attempted 2.

| run | world | variant | outcome | rescued | false rescues | detected | false landmarks | clues (outcome, clue-directed goal) | sensed contacts (chassis, guards) | est. wheel passes over plates (min gap m to 0.30 m keep-out disc / to legs; pose spacing) | nav failures | returned | time s | coverage | blockage | success |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| ev_accept_rw_0001_ml_on | rw_0001 | ml_on | completed | 4/4 | 0 | 4 | 0 | target_rescued_after (no goal), target_rescued_after (no goal) | 0 (none) | 1 of 4 (disc -0.112, legs 0.002, legs overlap: no; poses 3.0 s median, 63.0 s max apart) | 3 | True | 600.6 | 0.97 | - | yes |
| ev_accept_rw_0002_ml_on | rw_0002 | ml_on | completed | 2/2 | 0 | 2 | 0 | target_rescued_after (no goal) | 0 (none) | 0 of 2 (disc 0.069, legs 0.150, legs overlap: no; poses 3.0 s median, 60.0 s max apart) | 1 | True | 622.7 | 0.97 | - | yes |

## Variant ml_on

- runs: n = 2 (planned 2), completed 2
- survivors rescued (pooled over runs with known truth; a run with no memory file counts 0): 6/6; runs without a memory file: 0
- mission success: 2/2 (95% Wilson 0.34-1.00)
- returned to base: 2/2 (95% Wilson 0.34-1.00)
- false rescues: 0
- sensed contact episodes (chassis and wheel guards only; nothing lower than about 6 cm is sensed): 0 in 2 of 2 runs measured
- ESTIMATED wheel/caster passes over survivor plates (from SLAM poses, not sensed): 1 survivor-passes in 2 run(s) with poses
- survivors detected: 6; false landmarks: 0; failed navigation goals: 4 (0 run(s) not measured)
- clues released: 3; with a clue-directed goal sent: 0
- mean position error of rescued survivors: 0.13 m
- median mission time of completed runs: 611.7 s
- mean map coverage: 0.97
- clue outcomes: not_released 0, stale_at_release 0, target_rescued_after 3, target_not_rescued 0, mismatch 0

## Warnings

- some runs were made from a dirty working tree
