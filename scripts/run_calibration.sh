#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUTPUT="$1"
SPACE="$2"
AUTO_MODE="${3:-false}"
REQUIRE_WARMUP="${4:-true}"
FULL_GRID="${5:-false}"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
set +u
# shellcheck disable=SC1090
source "/opt/ros/$ROS_DISTRO/setup.bash"
# shellcheck disable=SC1091
source "$ROOT/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$ROOT/log/ros}"
export NAV_CAR_KINEMATIC=0
mkdir -p "$ROS_LOG_DIR" "$(dirname "$OUTPUT")"
GAZEBO_GUI="${NAV_CAR_GAZEBO_GUI:-true}"
USE_RVIZ="${NAV_CAR_RVIZ:-false}"
if [[ "${NAV_CAR_HEADLESS:-0}" == 1 ]]; then
  GAZEBO_GUI=false
  USE_RVIZ=false
fi
ros2 launch nav_car_bringup bringup.launch.py \
  mode:=calibration use_rviz:="$USE_RVIZ" use_nav:=false use_octomap:=true use_map_server:=false \
  gazebo_gui:="$GAZEBO_GUI" autosave_interval:=0.0 \
  spawn_x:=24.0 spawn_y:=3.0 spawn_yaw:=0.0 \
  map_path:=/tmp/nav_car_calib_session.pcd \
  grid_path:=/tmp/nav_car_calib_session \
  grid_yaml:=/tmp/nav_car_calib_session.yaml &
LAUNCH_PID=$!
cleanup() {
  if [[ -n "${NAV_CAR_WEB_PID:-}" ]]; then kill "$NAV_CAR_WEB_PID" 2>/dev/null || true; fi
  kill "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
  rm -f /tmp/nav_car_calib_session.pcd /tmp/nav_car_calib_session.pgm /tmp/nav_car_calib_session.yaml
}
trap cleanup EXIT
ready=0
for _ in $(seq 1 40); do
  if ros2 topic echo /ndt/pose_with_covariance --once --timeout 2 >/dev/null 2>&1; then
    ready=1
    break
  fi
done
[[ "$ready" == 1 ]] || { echo "NDT pose did not start; calibration cannot continue" >&2; exit 1; }

CALIB_ARGS=(
  -p use_sim_time:=true
  -p output_path:="$OUTPUT"
  -p max_segment_distance:="$SPACE"
  -p require_warmup:="$REQUIRE_WARMUP"
  -p auto_push:="$AUTO_MODE"
  -p auto_start:="$AUTO_MODE"
)
if [[ "$FULL_GRID" == true ]]; then
  CALIB_ARGS+=(
    -p duties:="0.1,-0.1,0.2,-0.2,0.3,-0.3,0.4,-0.4,0.5,-0.5,0.6,-0.6,0.7,-0.7,0.8,-0.8,0.9,-0.9,1.0,-1.0"
    -p angular_duties:="0.1,-0.1,0.2,-0.2,0.3,-0.3,0.4,-0.4,0.5,-0.5,0.6,-0.6,0.7,-0.7,0.8,-0.8,0.9,-0.9,1.0,-1.0"
  )
fi
ros2 run nav_car_control drive_calibrator --ros-args "${CALIB_ARGS[@]}"
