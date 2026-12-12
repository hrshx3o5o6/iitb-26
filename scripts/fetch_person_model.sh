#!/usr/bin/env bash
# Export the pretrained Ultralytics YOLO11n (COCO) detector to ONNX for the perception node.
# Weights are AGPL-3.0 (Ultralytics). Runs on the host; needs `pip install ultralytics`.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$ROOT/src/resq_perception/models/yolo11n.onnx"
[ -f "$OUT" ] && { echo "already present: $OUT"; exit 0; }
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
cd "$WORK"
python3 -c "from ultralytics import YOLO; YOLO('yolo11n.pt').export(format='onnx', imgsz=640, opset=12)"
mkdir -p "$(dirname "$OUT")"
mv yolo11n.onnx "$OUT"
echo "wrote $OUT"
