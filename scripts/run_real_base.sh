#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$ROOT/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${AUTOWHEEL_REAL_DOMAIN_ID:-44}"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
source "$ROOT/scripts/real_sensors_env.sh"
export PYTHONDONTWRITEBYTECODE=1
export OMP_WAIT_POLICY=PASSIVE
export AUTOWHEEL_HARDWARE_PROFILE="${AUTOWHEEL_HARDWARE_PROFILE:-$ROOT/src/autowheel_bringup/config/cv15s_hardware.json}"
exec python3 "$ROOT/scripts/run_real_base.py"
