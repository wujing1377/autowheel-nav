#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$ROOT/install/setup.bash"
for extra in "$ROOT/.cache/official_lidars/c16/install/local_setup.bash" \
             "$ROOT/.cache/official_sensors/h30/install/local_setup.bash"; do
  [[ -f "$extra" ]] && source "$extra"
done
set -u

PORT=8080
BRIDGE_PORT=9090
MODE="${AUTOWHEEL_WORKBENCH_MODE:-}"
EXTRA_ARGS=()
for arg in "$@"; do
  case "$arg" in
    --hardware) MODE=hardware ;;
    --sim|--simulation) MODE=simulation ;;
    *) EXTRA_ARGS+=("$arg") ;;
  esac
done
if [[ -z "$MODE" ]]; then
  if [[ -n "${AUTOWHEEL_HARDWARE_PROFILE:-}" ]]; then
    MODE=hardware
  else
    MODE=simulation
  fi
fi

if (( ${#EXTRA_ARGS[@]} >= 1 )); then PORT="${EXTRA_ARGS[0]}"; fi
if (( ${#EXTRA_ARGS[@]} >= 2 )); then BRIDGE_PORT="${EXTRA_ARGS[1]}"; fi

if [[ "$MODE" == hardware ]]; then
  export ROS_DOMAIN_ID="${AUTOWHEEL_REAL_DOMAIN_ID:-44}"
  unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
  source "$ROOT/scripts/real_sensors_env.sh"
  DASH_FLAG="--hardware"
else
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-66}"
  export GZ_PARTITION="${GZ_PARTITION:-autowheel-workflow}"
  export GZ_IP="${GZ_IP:-127.0.0.1}"
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS FASTDDS_BUILTIN_TRANSPORTS FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
  export CYCLONEDDS_URI="file://$ROOT/src/autowheel_bringup/config/cyclonedds_local.xml"
  DASH_FLAG=""
fi

export PYTHONDONTWRITEBYTECODE=1
export OMP_WAIT_POLICY=PASSIVE
export PYTHONPATH="$ROOT/.cache/wmm2025${PYTHONPATH:+:$PYTHONPATH}"
ulimit -c 0
exec python3 "$ROOT/scripts/workflow_dashboard.py" --port "$PORT" --rosbridge-port "$BRIDGE_PORT" ${DASH_FLAG:+"$DASH_FLAG"}
