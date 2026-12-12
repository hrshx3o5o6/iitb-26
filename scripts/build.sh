#!/usr/bin/env bash
# colcon build inside the container. Extra args are passed to colcon.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "$ROOT/scripts/dev.sh" bash -c 'source /opt/ros/jazzy/setup.bash && cd /ws && colcon build --symlink-install --event-handlers console_direct- "$@"' _ "$@"
