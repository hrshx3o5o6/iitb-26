#!/usr/bin/env bash
# Command run inside the mission container by run_batch.py. Evaluation only.
#   container_entry.sh RUN_ID WORLD_SDF OVERLAY_YAML [BLOCK_AT_SEC TRUTH_JSON]
# Paths are container paths (the repo is mounted at /ws). Outputs go to /ws/runs/RUN_ID/.
set -o pipefail   # not -u: the ROS setup scripts read unset variables
RUN_ID="$1"; WORLD="$2"; OVERLAY="$3"; BLOCK_AT="${4:-}"; TRUTH="${5:-}"
source /opt/ros/jazzy/setup.bash
[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash
cd /ws
RUN="/ws/runs/$RUN_ID"
mkdir -p "$RUN"
# Contact bridge and logger: evaluation only, no runtime node reads them.
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=/ws/src/resq_simulation/config/bridge_eval.yaml \
  -p use_sim_time:=true > "$RUN/bridge_eval.log" 2>&1 &
python3 /ws/scripts/eval/contact_logger.py --out "$RUN/contacts.json" > "$RUN/contact_logger.log" 2>&1 &
if [ -n "$BLOCK_AT" ]; then
  python3 /ws/scripts/eval/spawn_blockage.py --truth "$TRUTH" --at "$BLOCK_AT" --out "$RUN/blockage.json" \
    > "$RUN/spawn_blockage.log" 2>&1 &
fi
exec ros2 launch resq_bringup resq_demo.launch.py mission_id:="$RUN_ID" world:="$WORLD" mission_overlay:="$OVERLAY"
