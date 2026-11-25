#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WORK="$1"
PORT="$2"
ESP_IDF="${NAV_CAR_ESP_IDF:-$HOME/esp/v5.5.1/esp-idf}"
if [[ ! -f "$ESP_IDF/export.sh" ]]; then
  echo 'ESP-IDF not found. Set NAV_CAR_ESP_IDF to the ESP-IDF directory.' >&2
  exit 1
fi
source "$ESP_IDF/export.sh"
if ! command -v qemu-system-xtensa >/dev/null; then
  echo 'Install the ESP-IDF qemu-xtensa tool before connecting the QEMU base.' >&2
  exit 1
fi
cd "$ROOT/firmware/base_controller"
# Rebuild the ordinary hardware image when the firmware sources have changed.
idf.py build
FLASH_SIZE="$(sed -n 's/^CONFIG_ESPTOOLPY_FLASHSIZE="\([^"]*\)"$/\1/p' sdkconfig)"
idf.py merge-bin --format raw --fill-flash-size "$FLASH_SIZE" -o "$WORK/esp32-flash.bin"
exec qemu-system-xtensa -machine esp32 -display none -monitor none \
  -serial "tcp:127.0.0.1:$PORT,server=on,wait=on,nodelay=on" \
  -drive "file=$WORK/esp32-flash.bin,if=mtd,format=raw"
