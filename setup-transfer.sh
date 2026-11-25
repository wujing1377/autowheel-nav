#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
MODE=cpu
while (($#)); do
  case "$1" in
    --cpu) MODE=cpu ;;
    --gpu) MODE=gpu ;;
    --online) ;;
    -h|--help)
      printf 'Usage: ./setup-transfer.sh [--cpu|--gpu]\nVerify bundle, build Docker image online, then build ROS workspace. Default: CPU rendering.\n'
      exit 0 ;;
    *) printf 'Unknown option: %s\n' "$1" >&2; exit 1 ;;
  esac
  shift
done
fail() { printf 'setup-transfer: %s\n' "$*" >&2; exit 1; }
for tool in docker sha256sum uname python3; do
  command -v "$tool" >/dev/null || fail "Missing command: $tool. See TRANSFER.md."
done
[[ "$(uname -s)" == Linux ]] || fail 'Use a Linux host or Linux VM. Other hosts are not verified.'
docker compose version >/dev/null || fail 'Install the Docker Compose plugin.'
docker info >/dev/null 2>&1 || fail 'Docker daemon is unavailable or this user lacks Docker access.'
sha256sum --check SHA256SUMS
if [[ "$MODE" == gpu ]]; then
  docker info --format '{{json .Runtimes}}' | python3 -c 'import json,sys; sys.exit(0 if "nvidia" in json.load(sys.stdin) else 1)' || fail 'NVIDIA runtime is missing. Use --cpu or install NVIDIA Container Toolkit.'
  export NAV_CAR_RUNTIME=nvidia LIBGL_ALWAYS_SOFTWARE=0
else
  export NAV_CAR_RUNTIME=runc LIBGL_ALWAYS_SOFTWARE=1
fi
export NAV_CAR_ENV=docker NAV_CAR_IMAGE="${NAV_CAR_IMAGE:-nav-car-sim:jazzy}"
"$ROOT/vehicle" --docker image
"$ROOT/vehicle" --docker build --executor sequential
printf '%s\n' "$MODE" > "$ROOT/transfer-runtime"
printf '\nSetup complete (%s rendering).\nRun: ./run-transfer.sh map\nSee TRANSFER.md and HANDOVER.md to continue development.\n' "$MODE"
