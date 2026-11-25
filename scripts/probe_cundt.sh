#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENDOR="$ROOT/src/third_party/cuPCL/cuNDT"
CUDA_HOME="${CUDA_HOME:-/usr/local/cuda}"
OUT="${1:-$ROOT/log/gpu_probe/official-$(date +%Y%m%d-%H%M%S)}"
[[ -f "$VENDOR/lib/libcudandt.so" ]] || { printf 'Missing official cuNDT library\n' >&2; exit 1; }
[[ -f "$CUDA_HOME/include/cuda_runtime.h" ]] || { printf 'Missing CUDA toolkit\n' >&2; exit 1; }
pkg-config --exists pcl_io pcl_registration || { printf 'PCL development packages are not ready; finish setup-native.sh first.\n' >&2; exit 1; }
[[ ! -e "$OUT" ]] || { printf 'Output already exists: %s\n' "$OUT" >&2; exit 1; }
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
exec > >(tee "$OUT/result.log") 2>&1
printf 'Official cuPCL commit: '
git -C "$ROOT/src/third_party/cuPCL" rev-parse HEAD
"$CUDA_HOME/bin/nvcc" --version
pkg-config --modversion pcl_common
"$CUDA_HOME/bin/cuobjdump" --list-elf "$VENDOR/lib/libcudandt.so"
"$CUDA_HOME/bin/cuobjdump" --list-ptx "$VENDOR/lib/libcudandt.so"
for file in main.cpp Makefile lib test_P.pcd test_Q.pcd; do
  ln -s "$VENDOR/$file" "$OUT/$file"
done
cleanup() {
  rm -rf "$OUT/obj"
  rm -f "$OUT/demo" "$OUT/basic.pcd" "$OUT/cuda.pcd" "$OUT/ndt.pcd"
  for file in main.cpp Makefile lib test_P.pcd test_Q.pcd; do
    rm -f "$OUT/$file"
  done
}
trap cleanup EXIT
make -C "$OUT" CUDAVERSION="$(basename "$CUDA_HOME")" \
  INCLUDE="-I$CUDA_HOME/include $(pkg-config --cflags pcl_io pcl_registration)" \
  LIBRARIES="-L$CUDA_HOME/lib64 -Wl,-rpath,$CUDA_HOME/lib64 -lcudart -lpthread $(pkg-config --libs pcl_io pcl_registration)"
cd "$OUT"
export LD_LIBRARY_PATH="$VENDOR/lib:$CUDA_HOME/lib64:${LD_LIBRARY_PATH:-}"
timeout 120 stdbuf -oL -eL ./demo
printf '\nOfficial demo exited normally; inspect transformations and scores before accepting compatibility.\n'
