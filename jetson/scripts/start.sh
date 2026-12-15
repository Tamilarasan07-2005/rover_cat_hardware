#!/bin/bash
# Start the rover stack in the background.  It also comes back by itself after a reboot
# (restart: unless-stopped) until you run ./scripts/stop.sh.
source "$(dirname "$0")/common.sh"
check_env; check_usb
ip link show can0 >/dev/null 2>&1 && ip -br link show can0 || echo "NOTE: can0 is not up yet (CAN adapter unplugged or rover-can service not installed). The drive node keeps retrying."
dc up -d camera rover
dc ps
echo "Logs: ./scripts/logs.sh      Shell: ./scripts/shell.sh      Stop: ./scripts/stop.sh"
