#!/usr/bin/env bash
# Live check of the evaluation contact sensor: simulator on the baseline evaluation world, no mission nodes.
#   scripts/eval/contact_self_test.sh
# Prints PASS or FAIL for three checks and exits 1 on any failure. Container name: resq_eval_selftest.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
NAME=resq_eval_selftest
if busy="$(docker ps --filter ancestor=resq:jazzy --format '{{.Names}}')" && [ -n "$busy" ]; then
  echo "refusing to start: running container(s) use resq:jazzy: $busy" >&2
  exit 3
fi
OUT="$ROOT/runs/eval/selftest"
rm -rf "$OUT" && mkdir -p "$OUT"
"$ROOT/scripts/dev.sh" python3 /ws/src/resq_simulation/worlds/random_world.py --baseline --out /ws/runs/eval/selftest >/dev/null || exit 2
trap 'docker rm -f "$NAME" >/dev/null 2>&1' EXIT
RESQ_CONTAINER="$NAME" "$ROOT/scripts/dev.sh" bash -c '
set -u
cd /ws
pids=()
ros2 launch resq_simulation sim.launch.py world:=/ws/runs/eval/selftest/resq_disaster_eval.sdf headless:=true > /ws/runs/eval/selftest/sim.log 2>&1 & pids+=($!)
ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=/ws/src/resq_simulation/config/bridge_eval.yaml -p use_sim_time:=true > /ws/runs/eval/selftest/bridge_eval.log 2>&1 & pids+=($!)
python3 /ws/scripts/eval/contact_logger.py --out /ws/runs/eval/selftest/contacts.json > /ws/runs/eval/selftest/logger.log 2>&1 & pids+=($!)
python3 /ws/scripts/eval/contact_self_test.py --contacts /ws/runs/eval/selftest/contacts.json
status=$?
kill "${pids[@]}" 2>/dev/null
exit $status'
status=$?
echo "contact self-test exit status $status (logs in runs/eval/selftest)"
exit $status
