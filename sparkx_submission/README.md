# SparkX team solution

The four team files for the SparkX Disaster Response Challenge kit
(https://github.com/airootinfinity/SparkXRelease layout, `sparkx_ws/src/sparkx_team/`), plus a dev launcher.

| File | What it does |
|---|---|
| `src/sparkx_team/sparkx_team/perception.py` | Thermal + colour + depth to map-frame detections: survivors (trained logistic regression, plain-number JSON), fires, ArUco markers. TF at the image time stamp. |
| `src/sparkx_team/sparkx_team/memory.py` | Fuses detections into one record per object; publishes `/team/semantic_map` and fire keep-out rings; `resolve()` turns a clue into a search area. |
| `src/sparkx_team/sparkx_team/mission.py` | State machine on Nav2: explore (frontiers on `/map`), look-spin, approach, hold still, report, clue search, return, end. |
| `src/sparkx_team/config/team.yaml` | Tunable numbers (`demo: false`). |
| `src/sparkx_team/models/person_logreg.json` | Level-1 model (numpy, JSON). **Trained on the Mac simulator, not on kit data: it must be retrained.** |
| `tools/run_dev.sh` | Dev run on the practice world: clean start, wait for sensors and map, then start the clock. |

## Deploy to a kit checkout

```bash
cp -r src/sparkx_team/* /path/to/sparkx_ws/src/sparkx_team/
cd /path/to/sparkx_ws && colcon build --packages-select sparkx_team --symlink-install
bash tools/run_dev.sh <run_name>       # needs the kit installed under /root/SparkXRelease
```

## Status (first runs on the kit, practice_small_day)

Working: exploration and navigation (Nav2 goals succeed, no collisions), mission start, referee API calls.

Known problems, in the order found:

1. Perception crashed at start-up on OpenCV 4.6 (`cv2.aruco.DetectorParameters()` segfaults). Fixed with
   `DetectorParameters_create()`; not yet re-run end to end.
2. No fire avoidance reaction: one run lost the robot inside a fire zone (health 0). Needs an escape behaviour
   and earlier fire detection (depends on 1).
3. The survivor model was trained on another simulator. Retrain on kit captures
   (`ros2 run sparkx_bringup dataset_capture` with `gt_bbox_camera:=true`).
4. The practice launch starts the mission clock 25 s after launch whether or not the sensors are up;
   `tools/run_dev.sh` starts it only when `/map` is live.

Rules respected: only the four files plus `models/` (data only); no ground truth at run time; no pickles.
