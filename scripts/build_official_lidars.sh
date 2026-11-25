#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODELS=("$@")
if (($# == 0)); then MODELS=(c16 n10); fi
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
set +u
source /opt/ros/jazzy/setup.bash
set -u
for model in "${MODELS[@]}"; do
  case "$model" in c16|n10) ;; *) printf 'Unknown lidar: %s\n' "$model" >&2; exit 2 ;; esac
  source_dir="$ROOT/src/third_party/lslidar_$model"
  state="$ROOT/.cache/official_lidars/$model"
  [[ -f "$source_dir/lslidar_driver/package.xml" && -f "$source_dir/lslidar_msgs/package.xml" ]] || {
    printf 'Official %s source is missing: %s\n' "$model" "$source_dir" >&2; exit 1;
  }
  mkdir -p "$state"
  cd "$ROOT"
  colcon --log-base "$state/log" build --symlink-install \
    --base-paths "$source_dir/lslidar_msgs" "$source_dir/lslidar_driver" \
    --build-base "$state/build" --install-base "$state/install" \
    --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
 done
