#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
target="$ROOT/.cache/wmm2025"
[[ ! -f "$target/pygeomag/wmm/WMM_2025.COF" ]] || exit 0

wheel="$(mktemp)"
trap 'rm -f "$wheel"' EXIT
curl --fail --silent --show-error --location --max-time 40 --output "$wheel" \
  https://files.pythonhosted.org/packages/65/af/4416ce7b7f2b924d32ae8834d6b76bde02980fca7619fbb26d171140c5b8/pygeomag-1.1.0-py3-none-any.whl
printf 'b08fc5de7ca545721e511f62a342d415a4d76e695fec28ef9ef255e994e6727b  %s\n' "$wheel" | sha256sum -c -
mkdir -p "$target"
python3 -m zipfile -e "$wheel" "$target"
