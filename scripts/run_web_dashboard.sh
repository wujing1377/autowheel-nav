#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PORT="${1:-8080}"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
set +u
source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$ROOT/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$ROOT/log/ros}"

ros2 run rosbridge_server rosbridge_websocket --port 9090 &
ROSBRIDGE_PID=$!
python3 "$ROOT/scripts/web_server.py" --bind 0.0.0.0 --port "$PORT" &
HTTP_PID=$!
ros2 run nav_car_control web_navigation --ros-args -p use_sim_time:=true &
NAV_PID=$!
cleanup() {
  kill "$NAV_PID" "$HTTP_PID" "$ROSBRIDGE_PID" 2>/dev/null || true
  wait "$NAV_PID" "$HTTP_PID" "$ROSBRIDGE_PID" 2>/dev/null || true
}
trap cleanup EXIT
printf 'Nav Car dashboard: http://%s:%s (rosbridge ws://<host>:9090)\n' "$(hostname -I | cut -d' ' -f1)" "$PORT"
wait -n
