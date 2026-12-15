#!/bin/bash
# Same as the joystick buttons, from a terminal:
#   ./scripts/rover_cmd.sh estop | clear_estop | auto_dig | auto_dump | autonomy | abort
source "$(dirname "$0")/env.sh"
ros2 service call /rover/${1:?estop|clear_estop|auto_dig|auto_dump|autonomy|abort} std_srvs/srv/Trigger
