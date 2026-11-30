#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
profile="$(realpath "${1:-$ROOT/src/autowheel_bringup/config/cv15s_hardware.json}")"
[[ -r "$ROOT/install/setup.bash" ]] || { printf 'Build the ROS workspace before installing the service.\n' >&2; exit 1; }
account="$(id -un)"
[[ "$account" != root ]]
unit="$(mktemp)"
trap 'rm -f "$unit"' EXIT
cat >"$unit" <<EOF
[Unit]
Description=Wheelchair real base and Xbox gamepad service
After=network.target
StartLimitIntervalSec=0

[Service]
Type=simple
User=$account
WorkingDirectory=$ROOT
Environment="AUTOWHEEL_HARDWARE_PROFILE=$profile"
Environment=AUTOWHEEL_DESKTOP_SERVICE=1
Environment=OMP_WAIT_POLICY=PASSIVE
Environment=OMP_NUM_THREADS=1
Environment=OPENBLAS_NUM_THREADS=1
Environment=MKL_NUM_THREADS=1
Nice=-10
IOSchedulingClass=best-effort
IOSchedulingPriority=0
ExecStart=/usr/bin/bash "$ROOT/scripts/run_real_base.sh"
Restart=always
RestartSec=2
KillMode=mixed
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
EOF
sudo install -m 0644 "$unit" /etc/systemd/system/autowheel-base.service
sudo systemctl daemon-reload
sudo systemctl enable --now autowheel-base.service
