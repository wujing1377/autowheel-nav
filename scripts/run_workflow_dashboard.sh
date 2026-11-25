#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$ROOT/install/setup.bash"
source "$ROOT/.cache/official_lidars/c16/install/local_setup.bash"
source "$ROOT/.cache/official_sensors/h30/install/local_setup.bash"
set -u
export ROS_DOMAIN_ID="${NAV_CAR_REAL_DOMAIN_ID:-44}"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
source "$ROOT/scripts/real_sensors_env.sh"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$ROOT/.cache/wmm2025${PYTHONPATH:+:$PYTHONPATH}"
ulimit -c 0
exec python3 "$ROOT/scripts/workflow_dashboard.py" --port "${1:-8080}" --rosbridge-port "${2:-9090}"
