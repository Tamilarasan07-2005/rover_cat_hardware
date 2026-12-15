#!/bin/bash
# Installs the udev rules and the CAN auto-start service on the Jetson HOST.
# Backs up anything it replaces (*.bak.<date>).  Undo with ./scripts/uninstall_udev.sh
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TS=$(date +%Y%m%d%H%M%S)
command -v slcand >/dev/null || { echo "slcand not found on the host. Install can-utils first:  sudo apt install can-utils"; exit 1; }
for f in /etc/udev/rules.d/99-rover.rules /etc/systemd/system/rover-can.service; do
  [ -f "$f" ] && sudo cp "$f" "$f.bak.$TS" && echo "backup: $f.bak.$TS"
done
sudo install -m 644 "$ROOT/udev/99-rover.rules" /etc/udev/rules.d/99-rover.rules
sudo install -m 644 "$ROOT/systemd/rover-can.service" /etc/systemd/system/rover-can.service
# load the CAN modules at every boot too
echo -e "can\ncan_raw\nslcan" | sudo tee /etc/modules-load.d/rover-can.conf >/dev/null
sudo systemctl daemon-reload
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty --subsystem-match=input
sleep 2
echo "---- result"
ls -l /dev/rover_* 2>/dev/null || echo "No /dev/rover_* yet. Plug the devices in, or run: sudo ./scripts/detect_devices.sh --write"
ip -br link show can0 2>/dev/null || echo "can0 not up yet (is the CAN adapter plugged in?)"
