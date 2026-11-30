#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
profile="$(realpath "$1")"
[[ -r "$ROOT/install/setup.bash" ]] || { printf 'Build the ROS workspace before installing the service.\n' >&2; exit 1; }
account="$(id -un)"
[[ "$account" != root ]]
bash "$ROOT/scripts/install_wmm.sh"
desktop="$(xdg-user-dir DESKTOP)"
mkdir -p "$desktop" "$HOME/.local/share/applications"
unit="$(mktemp)"
trap 'rm -f "$unit"' EXIT
cat >"$unit" <<EOF
[Unit]
Description=Wheelchair control workbench
After=network.target

[Service]
Type=simple
User=$account
SupplementaryGroups=render video
WorkingDirectory=$ROOT
Environment="AUTOWHEEL_HARDWARE_PROFILE=$profile"
Environment=AUTOWHEEL_WORKBENCH_MODE=hardware
Environment=AUTOWHEEL_DESKTOP_SERVICE=1
Environment=OMP_WAIT_POLICY=PASSIVE
Environment=OMP_NUM_THREADS=1
Environment=OPENBLAS_NUM_THREADS=1
Environment=MKL_NUM_THREADS=1
Environment=XDG_RUNTIME_DIR=/run/user/$(id -u)
Environment=DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/$(id -u)/bus
ExecStart=/usr/bin/bash "$ROOT/scripts/run_workflow_dashboard.sh" 8080 9090
Restart=on-failure
RestartSec=3
KillMode=mixed
TimeoutStopSec=120

[Install]
WantedBy=multi-user.target
EOF
sudo install -m 0644 "$unit" /etc/systemd/system/autowheel-workbench.service
sudo systemctl daemon-reload
sudo systemctl enable --now autowheel-workbench.service

entry="$HOME/.local/share/applications/autowheel-workbench.desktop"
browser="$(command -v firefox || command -v xdg-open)"
url=http://127.0.0.1:8080/setup.html
cat >"$entry" <<EOF
[Desktop Entry]
Type=Application
Name=轮椅控制台
Name[en]=Wheelchair Workbench
Comment=打开实车启动台
Exec=$browser $url
Icon=input-gaming
Terminal=false
Categories=Utility;
EOF
install -m 0755 "$entry" "$desktop/轮椅控制台.desktop"
if ! gio set "$desktop/轮椅控制台.desktop" metadata::trusted true; then
  printf 'In the desktop session, right-click the shortcut and select Allow Launching.\n' >&2
fi
