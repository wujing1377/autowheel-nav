#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
interface="${1:?Pass the dedicated C16 Ethernet interface}"
[[ "$EUID" == 0 && -n "${SUDO_USER:-}" && "$SUDO_USER" != root ]] || {
  printf 'Run from the deployment account with sudo.\n' >&2
  exit 1
}
[[ -d "/sys/class/net/$interface" && ! -d "/sys/class/net/$interface/wireless" && "$interface" != lo ]]
usermod -aG dialout "$SUDO_USER"
profile=autowheel-c16
if ! nmcli -g connection.uuid connection show "$profile" >/dev/null 2>&1; then
  nmcli connection add type ethernet ifname "$interface" con-name "$profile" \
    connection.autoconnect-priority 100 ipv4.method manual ipv4.addresses 192.168.1.102/32 \
    ipv4.routes 192.168.1.200/32 ipv4.never-default yes ipv6.method disabled
fi
nmcli --wait 10 connection up "$profile" ifname "$interface" || true
bash "$ROOT/setup-native.sh" --dependencies-only
printf 'Host preparation complete. New logins and the system service can now use the serial ports.\n'
