#!/bin/bash
# One-time setup on the laptop (Ubuntu 22.04 + ROS 2 Humble, native - no Docker needed).
#   ./scripts/setup_laptop.sh
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WS="$(cd "$ROOT/.." && pwd)/ros2_ws"
[ -f "$ROOT/.env" ] || { cp "$ROOT/.env.example" "$ROOT/.env"; read -rp "Jetson IP [10.160.43.242]: " ip; [ -n "${ip:-}" ] && sed -i "s/^ROBOT_IP=.*/ROBOT_IP=$ip/" "$ROOT/.env"; }
echo "== packages (sudo apt)"
sudo apt-get update
sudo apt-get install -y ros-humble-joy-linux ros-humble-rmw-cyclonedds-cpp ros-humble-rviz2 \
  ros-humble-ros-gz ros-humble-image-transport-plugins ros-humble-robot-state-publisher \
  python3-opencv python3-yaml python3-numpy python3-serial
echo "== joystick udev rule"
sudo install -m 644 "$ROOT/udev/99-rover-joystick.rules" /etc/udev/rules.d/99-rover-joystick.rules
sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=input
echo "== DDS config"
"$ROOT/scripts/make_cyclonedds.sh"
echo "net.core.rmem_max=26214400" | sudo tee /etc/sysctl.d/60-rover-dds.conf >/dev/null && sudo sysctl -p /etc/sysctl.d/60-rover-dds.conf
echo "== build workspace ($WS)"
source /opt/ros/humble/setup.bash
(cd "$WS" && colcon build --symlink-install)
echo "Done.  Start with: $ROOT/scripts/start_laptop.sh   (add twin:=true for the Gazebo twin)"
