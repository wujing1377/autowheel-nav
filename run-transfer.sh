#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE=cpu
if [[ -f "$ROOT/transfer-runtime" ]]; then
  MODE="$(<"$ROOT/transfer-runtime")"
fi
case "$MODE" in
  cpu) export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}" ;;
  gpu)
    export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-0}"
    if [[ -d /mnt/wslg ]]; then
      export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"
      export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
    fi
    ;;
  *) printf 'Invalid transfer-runtime; expected cpu or gpu.\n' >&2; exit 1 ;;
esac
export NAV_CAR_ENV=native
exec "$ROOT/vehicle" --native "$@"
