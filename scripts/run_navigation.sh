#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE="$1"
CALIBRATION="$2"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
set +u
# shellcheck disable=SC1090
source "/opt/ros/$ROS_DISTRO/setup.bash"
# shellcheck disable=SC1091
source "$ROOT/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$ROOT/log/ros}"
ARGS=(ros2 launch nav_car_bringup bringup.launch.py
  mode:=localization use_nav:=true use_octomap:=false use_map_server:=true
  map_path:="${BASE}.pcd" grid_path:="$BASE" grid_yaml:="${BASE}.yaml")
if [[ -n "$CALIBRATION" ]]; then ARGS+=(calibration:="$CALIBRATION"); fi
if [[ "${NAV_CAR_HEADLESS:-0}" == 1 ]]; then
  ARGS+=(gazebo_gui:=false use_rviz:=false)
fi
setsid "${ARGS[@]}" &
LAUNCH_PID=$!
cleanup() {
  python3 "$ROOT/scripts/nav2_shutdown.py" 2>/dev/null || true
  if [[ -n "${NAV_CAR_WEB_PID:-}" ]]; then kill "$NAV_CAR_WEB_PID" 2>/dev/null || true; fi
  kill "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
}
trap cleanup EXIT
wait "$LAUNCH_PID"
