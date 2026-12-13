#!/usr/bin/env bash
# Run a command inside the RESQ ROS 2 Jazzy container with the repo mounted at /ws.
#   scripts/dev.sh                 -> interactive shell
#   scripts/dev.sh <cmd...>        -> run command (ROS + workspace overlay sourced)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${RESQ_IMAGE:-resq:jazzy}"
NAME="${RESQ_CONTAINER:-}"
TTY_FLAGS=(-i)
[ -t 0 ] && [ -t 1 ] && TTY_FLAGS=(-it)
mkdir -p "$ROOT/.cache/gz"
EXTRA=(-v "$ROOT/.cache/gz":/root/.gz)
[ -n "$NAME" ] && EXTRA+=(--name "$NAME")
[ -n "${RESQ_PUBLISH:-}" ] && EXTRA+=(-p "$RESQ_PUBLISH")
if [ $# -eq 0 ]; then
  exec docker run --rm "${TTY_FLAGS[@]}" "${EXTRA[@]}" -v "$ROOT":/ws -w /ws "$IMAGE" bash
fi
exec docker run --rm "${TTY_FLAGS[@]}" "${EXTRA[@]}" -v "$ROOT":/ws -w /ws "$IMAGE" \
  bash -c 'source /opt/ros/jazzy/setup.bash; [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; exec "$@"' _ "$@"
