#!/bin/bash
# One-time setup on the Jetson.  Safe to run again.  Asks before every system-level change.
#   1. .env from .env.example (your laptop IP)
#   2. udev rules + CAN auto-start service       (scripts/install_udev.sh)
#   3. build the rover image on top of jetson_ros_humble:humble
#   4. build the ROS workspace inside the container
source "$(dirname "$0")/common.sh"
cd "$ROOT"
if [ ! -f .env ]; then
  cp .env.example .env
  read -rp "Laptop IP address [10.160.43.108]: " ip
  [ -n "${ip:-}" ] && sed -i "s/^LAPTOP_IP=.*/LAPTOP_IP=$ip/" .env
  echo "wrote $ROOT/.env"
fi
read -rp "Install udev rules + CAN auto-start (needs sudo)? [y/N] " a
[[ "${a:-n}" =~ ^[Yy]$ ]] && "$ROOT/scripts/install_udev.sh"
check_usb
"$ROOT/scripts/build.sh"
echo "Setup done.  Start everything with: ./scripts/start.sh"
