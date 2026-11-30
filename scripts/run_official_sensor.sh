#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
model="${1:?Specify h30 or g60}"
case "$model" in
  h30) tcp_port=17004; package=yesense_std_ros2; executable=yesense_node_publisher; serial_parameter=serial_port ;;
  g60) tcp_port=17005; package=nmea_navsat_driver; executable=nmea_serial_driver; serial_parameter=port ;;
  *) printf 'Unknown sensor: %s\n' "$model" >&2; exit 2 ;;
esac
STATE="$ROOT/.cache/official_sensors/$model"
[[ -f "$STATE/install/local_setup.bash" ]] || {
  printf 'Official %s driver not built. Run scripts/build_official_sensors.sh\n' "$model" >&2; exit 1;
}
exec 8>"$STATE/driver.lock"
flock -n 8 || { printf '%s driver is already running.\n' "$model" >&2; exit 1; }
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
export PYTHONNOUSERSITE=1
set +u
source /opt/ros/jazzy/setup.bash
source "$STATE/install/local_setup.bash"
set -u
source "$ROOT/scripts/real_sensors_env.sh"
remaps=()
if [[ "$model" == h30 ]]; then
  remaps=(-r pose_geo:=/h30/pose -r marker:=/h30/vendor_marker
    -r sensor_10axis:=/h30/sensor_10axis -r euler_only:=/h30/euler_only -r robot_lord:=/h30/robot_lord
    -r att_min_vru:=/h30/att_min_vru -r att_min_ahrs:=/h30/att_min_ahrs -r att_all:=/h30/att_all
    -r pos_only:=/h30/pos_only -r nav_min:=/h30/nav_min -r nav_min_utc:=/h30/nav_min_utc -r nav_all:=/h30/nav_all)
else
  remaps=(-r fix:=/gnss/fix/vendor -r vel:=/gnss/velocity -r heading:=/gnss/heading -r time_reference:=/gnss/time_reference)
fi
command=("$STATE/install/$package/lib/$package/$executable" --ros-args -r "__node:=${model}_driver"
  --params-file "$ROOT/src/autowheel_bringup/config/real_${model}.yaml" "${remaps[@]}")
if [[ -n "${2:-}" ]]; then exec "${command[@]}" -p "$serial_parameter:=$2"; fi
command -v socat >/dev/null || { printf 'socat is required for serial forwarding.\n' >&2; exit 1; }
PORT="$STATE/serial"
[[ ! -e "$PORT" && ! -L "$PORT" ]] || { printf 'PTY link already exists: %s\n' "$PORT" >&2; exit 1; }
bridge_pid=
driver_pid=
cleanup() {
  trap - EXIT INT TERM
  if [[ -n "$driver_pid" ]]; then
    kill -INT "$driver_pid" 2>/dev/null || true
    wait "$driver_pid" 2>/dev/null || true
  fi
  if [[ -n "$bridge_pid" ]]; then
    kill -TERM "$bridge_pid" 2>/dev/null || true
    wait "$bridge_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 0' INT
trap 'exit 143' TERM
socat "PTY,link=$PORT,raw,echo=0,wait-slave" "TCP:127.0.0.1:$tcp_port,connect-timeout=5,nodelay" &
bridge_pid=$!
ready=false
for ((i=0; i<100; i++)); do
  kill -0 "$bridge_pid" 2>/dev/null || { printf '%s PTY bridge exited during startup.\n' "$model" >&2; exit 1; }
  if [[ -e "$PORT" ]]; then ready=true; break; fi
  sleep 0.05
done
[[ "$ready" == true ]] || { printf '%s PTY bridge did not become ready.\n' "$model" >&2; exit 1; }
"${command[@]}" -p "$serial_parameter:=$PORT" &
driver_pid=$!
wait -n "$driver_pid" "$bridge_pid"
