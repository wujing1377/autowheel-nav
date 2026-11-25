#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE=mapping
BASE=maps/campus
while (($#)); do
  case "$1" in
    --mode)
      (($# >= 2)) || { echo "--mode needs mapping or nav" >&2; exit 2; }
      MODE="$2"
      shift 2
      ;;
    --map|--grid)
      (($# >= 2)) || { echo "$1 needs a map base path" >&2; exit 2; }
      BASE="$2"
      shift 2
      ;;
    -h|--help)
      echo "usage: scripts/sim.sh [--mode mapping|nav] [--map BASE]"
      exit 0
      ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
done
case "$MODE" in
  mapping) exec "$ROOT/vehicle" map --map "$BASE" ;;
  nav) exec "$ROOT/vehicle" nav --map "$BASE" ;;
  *) echo "--mode must be mapping or nav" >&2; exit 2 ;;
esac
