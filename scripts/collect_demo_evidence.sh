#!/usr/bin/env bash
# Summarise a finished run from its own artifacts: scripts/collect_demo_evidence.sh <mission_id>
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUN="$ROOT/runs/${1:?usage: collect_demo_evidence.sh <mission_id>}"
[ -f "$RUN/semantic_memory.json" ] || { echo "no semantic_memory.json in $RUN" >&2; exit 1; }
python3 - "$RUN" <<'PY'
import json, os, sys
run = sys.argv[1]
mem = json.load(open(os.path.join(run, "semantic_memory.json")))
summary_path = os.path.join(run, "mission_summary.json")
summary = json.load(open(summary_path)) if os.path.exists(summary_path) else {}
print(f"mission {mem['mission_id']}  revision {mem['revision']}  updated {mem['updated_at']}")
print("\nLandmarks:")
for lm in mem["landmarks"]:
    print(f"  {lm['id']} {lm['type']:15s} ({lm['pose']['x']:.2f}, {lm['pose']['y']:.2f}) {lm['status']:9s} "
          f"conf={lm['confidence']:.2f} obs={lm['observation_count']} first_seen={lm['first_seen']:.1f}s rev={lm['created_revision']}")
print("\nSurvivors:")
for s in mem["survivors"]:
    print(f"  {s['id']} ({s['pose']['x']:.2f}, {s['pose']['y']:.2f}) {s['status']:22s} obs={s['observation_count']} "
          f"confirmation={s.get('confirmation_id')}")
print("\nClues:")
for c in mem["clues"]:
    print(f"  {c['clue_id']} {c['spatial_relation']} {c['landmark_type']} from {c['source_survivor_id']} "
          f"received t={c.get('received_at', 0):.1f}s -> {c['status']} ({c.get('reason', '')})")
routes = mem["routes"]
print(f"\nNavigation attempts: {len(routes)} ({sum(r['outcome'] == 'SUCCEEDED' for r in routes)} succeeded), "
      f"blocked regions: {len(mem['blocked_regions'])}, visited poses: {len(mem['visited_poses'])}")
print(f"Map saved: {os.path.exists(os.path.join(run, 'map.pgm'))}")
if summary:
    keys = ("final_state", "elapsed_sec", "confirmed_rescues", "navigation", "returned_to_base",
            "final_distance_to_base_m", "revisit_requirement_satisfied", "revisit_evidence", "return_reason")
    print("\nMission summary:\n" + json.dumps({k: summary.get(k) for k in keys}, indent=2))
PY
