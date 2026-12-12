#!/usr/bin/env bash
# Build the ROS 2 Jazzy + Gazebo Harmonic + Nav2 + SLAM Toolbox image (docker/Dockerfile).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
docker build -t "${RESQ_IMAGE:-resq:jazzy}" "$ROOT/docker"
