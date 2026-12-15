#!/bin/bash
set -euo pipefail
sudo systemctl stop rover-can.service 2>/dev/null || true
sudo rm -f /etc/udev/rules.d/99-rover.rules /etc/udev/rules.d/98-rover-local.rules \
           /etc/systemd/system/rover-can.service /etc/modules-load.d/rover-can.conf
sudo systemctl daemon-reload
sudo udevadm control --reload-rules && sudo udevadm trigger
echo "rover udev rules and rover-can.service removed (backups *.bak.* were kept)."
