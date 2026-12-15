#!/bin/bash
# source this in any laptop terminal:  source laptop/scripts/env.sh
_R="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set -a; source "$_R/.env"; set +a
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/cyclonedds_laptop.xml ROS_LOCALHOST_ONLY=0
source /opt/ros/humble/setup.bash
[ -f "$_R/../ros2_ws/install/setup.bash" ] && source "$_R/../ros2_ws/install/setup.bash"
