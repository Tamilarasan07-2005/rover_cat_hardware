#!/bin/bash
# Health check: devices, CAN, containers, key topics and their rates.
source "$(dirname "$0")/common.sh"
echo "== devices";   ls -l /dev/rover_* 2>/dev/null || echo "no /dev/rover_* symlinks (udev rules installed? devices plugged?)"
echo "== can0";      ip -details -br link show can0 2>/dev/null || echo "can0 missing"
echo "== containers"; dc ps
echo "== Wi-Fi";     ip -br addr | grep -E "^(wlan|wl)" || true
$SUDO docker exec rover_main /rover_entrypoint.sh bash -c '
  for t in /rover/mode /bucket/state /localization/status /mission/state; do
    echo "-- $t"; timeout 3 ros2 topic echo --once $t 2>/dev/null | head -3 || echo "  (nothing)"; done
  for t in /odom /imu/data_raw /joy /camera/camera/color/image_raw; do
    printf "%-35s " $t; timeout 4 ros2 topic hz $t 2>/dev/null | grep -m1 "average rate" || echo "no messages"; done' 2>/dev/null \
  || echo "rover_main is not running"
