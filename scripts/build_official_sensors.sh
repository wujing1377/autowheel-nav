#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODELS=("$@")
if (($# == 0)); then MODELS=(h30 g60); fi
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
export PYTHONNOUSERSITE=1
set +u
source /opt/ros/jazzy/setup.bash
set -u
for model in "${MODELS[@]}"; do
  case "$model" in
    h30)
      source_dir="$ROOT/src/third_party/yesense_h30"
      packages=("$source_dir/serial_ros2" "$source_dir/yesense_ros2/yesense_interface" "$source_dir/yesense_ros2/yesense_std_ros2")
      ;;
    g60)
      source_dir="$ROOT/src/third_party/wheeltec_g60"
      packages=("$source_dir/nmea_msgs" "$source_dir/nmea_navsat_driver")
      python3 -c 'import serial, tf_transformations' || {
        printf 'G60 requires python3-serial and ros-jazzy-tf-transformations.\n' >&2; exit 1;
      }
      ;;
    *) printf 'Unknown sensor: %s\n' "$model" >&2; exit 2 ;;
  esac
  for package in "${packages[@]}"; do
    [[ -f "$package/package.xml" ]] || { printf 'Missing package: %s\n' "$package" >&2; exit 1; }
  done
  state="$ROOT/.cache/official_sensors/$model"
  mkdir -p "$state"
  cd "$ROOT"
  colcon --log-base "$state/log" build --symlink-install \
    --base-paths "${packages[@]}" --build-base "$state/build" --install-base "$state/install" \
    --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
 done
