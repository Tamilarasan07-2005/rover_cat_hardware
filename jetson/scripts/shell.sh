#!/bin/bash
# A ROS shell inside the running rover container, e.g.  ros2 topic list   ros2 topic echo /rover/mode
source "$(dirname "$0")/common.sh"
$SUDO docker exec -it rover_main /rover_entrypoint.sh bash
