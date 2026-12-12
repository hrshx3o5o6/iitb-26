#!/usr/bin/env bash
# Launch the full RESQ mission headless in the container.
#   scripts/launch_demo.sh [mission_id] [extra launch args...]
# Artifacts: runs/<mission_id>/ (semantic_memory.json, map.pgm/.yaml, mission_summary.json, mission.log)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MISSION_ID="${1:-run_$(date -u +%Y%m%d_%H%M%S)}"
shift || true
[ -f "$ROOT/src/resq_perception/models/yolo11n.onnx" ] || { echo "missing person model: run scripts/fetch_person_model.sh" >&2; exit 1; }
if [ ! -f "$ROOT/src/resq_ml_navigation/models/traversability_rf.joblib" ]; then
  "$ROOT/scripts/dev.sh" python3 src/resq_ml_navigation/training/train_model.py
fi
"$ROOT/scripts/build.sh" >/dev/null
mkdir -p "$ROOT/runs/$MISSION_ID"
RESQ_CONTAINER="${RESQ_CONTAINER:-resq_demo}" "$ROOT/scripts/dev.sh" \
  ros2 launch resq_bringup resq_demo.launch.py mission_id:="$MISSION_ID" "$@" 2>&1 | tee "$ROOT/runs/$MISSION_ID/mission.log"
