#!/bin/bash
# Is the laptop talking to the rover?  Ping, topic discovery and the bandwidth the laptop receives.
source "$(dirname "$0")/env.sh"
ping -c 3 -W 1 "$ROBOT_IP" || echo "Jetson not reachable at $ROBOT_IP"
timeout 8 ros2 topic list | grep -E "^/(rover|odom|robot_pose|virtual_map|viz)" || echo "no rover topics seen"
echo "-- /rover/mode"; timeout 4 ros2 topic echo --once /rover/mode || true
echo "-- bandwidth of what RViz shows (rule: <= 4000 kbps average in total)"
for t in /virtual_map /viz/camera/image/compressed /tf /odom; do printf "%-32s " $t; timeout 6 ros2 topic bw $t 2>/dev/null | grep -m1 -E "B/s" || echo "-"; done
