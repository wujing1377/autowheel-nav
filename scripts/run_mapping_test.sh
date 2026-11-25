#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
set +u
# shellcheck disable=SC1090
source "/opt/ros/$ROS_DISTRO/setup.bash"
# shellcheck disable=SC1091
source "$ROOT/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$ROOT/log/ros}"
export NAV_CAR_KINEMATIC=1
PLUGIN_PATH="$ROOT/install/nav_car_gazebo/lib"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PLUGIN_PATH${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
OUTPUT="${NAV_CAR_MAPPING_OUTPUT:-$ROOT/log/mapping_test}"
[[ "$OUTPUT" == /* ]] || OUTPUT="$ROOT/$OUTPUT"
GUI="${NAV_CAR_GAZEBO_GUI:-false}"
mkdir -p "$ROS_LOG_DIR" "$OUTPUT"
ros2 launch nav_car_bringup bringup.launch.py \
  mode:=mapping use_rviz:=false use_nav:=false use_octomap:=false use_map_server:=false \
  gazebo_gui:="$GUI" \
  map_path:="$OUTPUT/campus.pcd" grid_path:="$OUTPUT/campus" \
  grid_yaml:="$OUTPUT/campus.yaml" &
LAUNCH_PID=$!
cleanup() {
  kill "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
}
trap cleanup EXIT
ready=0
for _ in $(seq 1 40); do
  if ros2 topic echo /imu/data --once --timeout 2 --qos-profile sensor_data >/dev/null 2>&1; then
    ready=1
    break
  fi
done
[[ "$ready" == 1 ]] || { echo "IMU did not start" >&2; exit 1; }
if [[ "$GUI" == true ]]; then
  python3 - <<'PY'
import json
import subprocess
import time

for _ in range(20):
    subprocess.run(
        ['gz', 'service', '-s', '/gui/follow', '--reqtype', 'gz.msgs.StringMsg',
         '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', 'data: "nav_car"'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5, check=False)
    process = subprocess.Popen(
        ['gz', 'topic', '-e', '-t', '/gui/currently_tracked', '--json-output'],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    try:
        output, _ = process.communicate(timeout=2)
    except subprocess.TimeoutExpired:
        process.terminate()
        output, _ = process.communicate(timeout=5)
    for line in output.splitlines():
        try:
            state = json.loads(line)
        except json.JSONDecodeError:
            continue
        if state.get('trackMode') == 'FOLLOW' and state.get('followTarget', {}).get('name') == 'nav_car':
            print('Gazebo rendering target nav_car found; camera following')
            raise SystemExit(0)
    time.sleep(0.5)
raise SystemExit('Gazebo rendering target nav_car not found')
PY
fi
set +e
python3 "$ROOT/scripts/campus_mapping_test.py" "${OUTPUT}.json"
STATUS=$?
set -e
sleep 3
exit "$STATUS"
