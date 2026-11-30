#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
model="${1:?Specify c16 or n10}"
case "$model" in c16|n10) ;; *) printf 'Unknown lidar: %s\n' "$model" >&2; exit 2 ;; esac
device="${2:-}"
side="${3:-left}"
[[ "$side" == left || ( "$model" == n10 && "$side" == right && -n "$device" ) ]] || exit 2
STATE="$ROOT/.cache/official_lidars/$model"
[[ -f "$STATE/install/local_setup.bash" ]] || {
  printf 'Official %s driver not built. Run scripts/build_official_lidars.sh\n' "$model" >&2; exit 1;
}
lock="$STATE/driver.lock"
if [[ "$side" == right ]]; then lock="$STATE/driver_right.lock"; fi
exec 8>"$lock"
flock -n 8 || { printf '%s driver is already running.\n' "$model" >&2; exit 1; }
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
set +u
source /opt/ros/jazzy/setup.bash
source "$STATE/install/local_setup.bash"
set -u
source "$ROOT/scripts/real_sensors_env.sh"
name="${model}_driver"
if [[ "$side" == right ]]; then name=n10_right_driver; fi
command=("$STATE/install/lslidar_driver/lib/lslidar_driver/lslidar_driver_node"
  --ros-args -r "__node:=$name" --params-file "$ROOT/src/autowheel_bringup/config/real_${model}.yaml")
if [[ "$model" == c16 ]]; then exec "${command[@]}"; fi
if [[ -n "$device" ]]; then
  if [[ "$side" == right ]]; then command+=(-r lslidar_order:=/n10_right/lslidar_order); fi
  exec "${command[@]}" -p "serial_port_:=$device" -p "frame_id:=scan_${side}_link" -p "scan_topic:=/scan_${side}/vendor"
fi
command -v socat >/dev/null || { printf 'socat is required for N10 TCP to PTY forwarding.\n' >&2; exit 1; }
PORT="$STATE/serial"
[[ ! -e "$PORT" && ! -L "$PORT" ]] || { printf 'PTY link already exists: %s\n' "$PORT" >&2; exit 1; }
bridge_pid=
driver_pid=
cleanup() {
  trap - EXIT INT TERM
  if [[ -n "$driver_pid" ]]; then kill -INT "$driver_pid" 2>/dev/null || true; fi
  if [[ -n "$bridge_pid" ]]; then kill -TERM "$bridge_pid" 2>/dev/null || true; fi
  if [[ -n "$driver_pid" ]]; then wait "$driver_pid" 2>/dev/null || true; fi
  if [[ -n "$bridge_pid" ]]; then wait "$bridge_pid" 2>/dev/null || true; fi
}
trap cleanup EXIT
trap 'exit 0' INT
trap 'exit 143' TERM
socat "PTY,link=$PORT,raw,echo=0,wait-slave" 'TCP:127.0.0.1:17003,connect-timeout=5,nodelay' &
bridge_pid=$!
ready=false
for ((i=0; i<100; i++)); do
  kill -0 "$bridge_pid" 2>/dev/null || { printf 'N10 PTY bridge exited during startup.\n' >&2; exit 1; }
  if [[ -e "$PORT" ]]; then ready=true; break; fi
  sleep 0.05
done
[[ "$ready" == true ]] || { printf 'N10 PTY bridge did not become ready.\n' >&2; exit 1; }
"${command[@]}" -p "serial_port_:=$PORT" &
driver_pid=$!
wait -n "$driver_pid" "$bridge_pid"
