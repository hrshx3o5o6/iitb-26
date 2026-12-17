#!/usr/bin/env bash
# One command for the live demo on the Mac:
#   scripts/demo_live.sh [mission_id]
# Opens the viewer, starts the RESQ mission in Docker, and opens two Terminal windows:
#   - the mission log, filtered to state transitions and rescues
#   - the ROS state topic (/resq/mission_state)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MISSION_ID="${1:-demo_live}"
VIEWER_URL="http://127.0.0.1:5173/#${MISSION_ID}"

command -v docker >/dev/null || { echo "docker not found" >&2; exit 1; }
docker info >/dev/null 2>&1 || { echo "Docker is not running. Start Docker Desktop or OrbStack first." >&2; exit 1; }
docker images -q resq:jazzy | grep -q . || { echo "image resq:jazzy missing: run scripts/setup_environment.sh" >&2; exit 1; }
[ -d "$ROOT/viewer/node_modules" ] || (cd "$ROOT/viewer" && npm install)

# Viewer dev server (skip if already up)
if ! curl -s -o /dev/null http://127.0.0.1:5173/; then
  (cd "$ROOT/viewer" && nohup npm run dev -- --host 127.0.0.1 --port 5173 > "$ROOT/viewer/dev.log" 2>&1 &)
  sleep 5
fi

# Mission in Docker, with the live bridge for the viewer
# Clear any previous mission container, so the bridge port is free
docker rm -f resq_demo >/dev/null 2>&1 || true
pkill -f "launch_demo.sh" 2>/dev/null || true
sleep 2

(cd "$ROOT" && nohup scripts/launch_demo.sh "$MISSION_ID" rosbridge:=true > "$ROOT/runs/${MISSION_ID}.console.log" 2>&1 &)
mkdir -p "$ROOT/runs/$MISSION_ID"
for _ in $(seq 1 60); do
  docker ps --format '{{.Names}}' | grep -q '^resq_demo$' && break
  sleep 2
done

osascript >/dev/null <<OSA
tell application "Terminal"
  activate
  do script "cd '$ROOT' && echo 'MISSION LOG (state transitions and rescues)' && for i in \$(seq 1 60); do [ -f 'runs/$MISSION_ID/mission.log' ] && break; sleep 1; done && tail -f 'runs/$MISSION_ID/mission.log' | grep --line-buffered 'STATE_TRANSITION\\|RESCUE_\\|MISSION_SUMMARY'"
  do script "echo 'ROS STATE TOPIC' && docker exec -it resq_demo bash -lc 'source /ws/install/setup.bash; ros2 topic echo /resq/mission_state'"
end tell
OSA

open "$VIEWER_URL"
echo "Demo running: mission '$MISSION_ID'."
echo "Viewer: $VIEWER_URL (press Connect on the Live tab)."
echo "Stop the mission with: docker stop resq_demo"

# Wait for the live bridge, so the viewer's Live tab can connect straight away
for _ in $(seq 1 60); do nc -z 127.0.0.1 9090 2>/dev/null && { echo "Live bridge ready on ws://127.0.0.1:9090"; break; }; sleep 3; done
