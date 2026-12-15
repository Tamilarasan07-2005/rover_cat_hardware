#!/bin/bash
# Joystick + RViz + virtual-map window (+ Gazebo twin):   ./scripts/start_laptop.sh [twin:=true] [joy:=false]
source "$(dirname "$0")/env.sh"
ls -l /dev/rover_joy 2>/dev/null || echo "NOTE: /dev/rover_joy not found - plug in the gamepad (or pass joy_dev:=/dev/input/js0)"
exec ros2 launch rover_cat_hardware laptop.launch.py "$@"
