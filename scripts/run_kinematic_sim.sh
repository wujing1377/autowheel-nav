#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAP_DIR="${1:-$ROOT/maps/real_a2c181}"
shift || true
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
set -u
cd "$ROOT"
exec ros2 launch autowheel_bringup kinematic_sim.launch.py \
  "repo_root:=$ROOT" \
  "map_dir:=$MAP_DIR" \
  "$@"
