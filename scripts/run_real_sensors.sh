#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec 9>/tmp/autowheel-real-sensors.lock
if ! flock -n 9; then
  printf 'Real sensor pipeline is already running.\n' >&2
  exit 1
fi
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"
set -u
source "$ROOT/scripts/real_sensors_env.sh"
export OMP_WAIT_POLICY=PASSIVE
exec ros2 launch "$ROOT/scripts/real_sensors.launch.py" "$@"
