#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$ROOT/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$ROOT/log/ros}"
export NAV_CAR_KINEMATIC=1
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ROOT/install/nav_car_gazebo/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
mkdir -p "$ROS_LOG_DIR" "$ROOT/log/lidar_mapping_test"
ros2 launch nav_car_bringup bringup.launch.py \
  mode:=mapping use_odometry:=false use_rviz:=false use_nav:=false \
  use_octomap:=false use_map_server:=false gazebo_gui:=false \
  map_path:="$ROOT/log/lidar_mapping_test/campus.pcd" \
  grid_path:="$ROOT/log/lidar_mapping_test/campus" \
  grid_yaml:="$ROOT/log/lidar_mapping_test/campus.yaml" &
LAUNCH_PID=$!
cleanup() {
  kill "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
}
trap cleanup EXIT
python3 "$ROOT/scripts/campus_mapping_test.py" "$ROOT/log/lidar_mapping_test.json" --pure-lidar
STATUS=$?
sleep 3
exit "$STATUS"
