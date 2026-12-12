#!/usr/bin/env bash
# Run every package's ROS-free unit tests with pytest inside the container.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "$ROOT/scripts/dev.sh" bash -c '
set -e
status=0
for pkg in /ws/src/resq_*/; do
  [ -d "$pkg/test" ] || continue
  echo "== $(basename "$pkg")"
  (cd "$pkg" && python3 -m pytest -q -p no:cacheprovider test/) || status=1
done
exit $status'
