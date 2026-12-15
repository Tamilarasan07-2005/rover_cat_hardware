#!/bin/bash
# Whole rover stack on a PC, no hardware: fake RS01 motors (python-can udp_multicast), fake ESP32
# (pty), fake still IMU, real supervisor / drive / odom / bucket / mission nodes, scripted joystick.
#   ./run_bench.sh        (inside the rover container or any Humble install with the workspace built)
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
LOG=/tmp/rover_bench; mkdir -p $LOG
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
pids=()
python3 "$HERE/fake_motors.py" > $LOG/motors.log 2>&1 & pids+=($!)
python3 "$HERE/fake_esp32.py" /tmp/rover_esp32 > $LOG/esp32.log 2>&1 & pids+=($!)
python3 "$HERE/fake_camera_imu.py" > $LOG/imu.log 2>&1 & pids+=($!)
sleep 1
# same parameters as the robot, except the CAN bus and the ESP32 port point at the fakes
HW=$(ros2 pkg prefix rover_cat_hardware)/share/rover_cat_hardware/config/hardware.yaml
sed -e 's|interface: socketcan|interface: udp_multicast|' -e 's|channel: can0 .*|channel: 239.74.163.2|' \
    -e 's|port: /dev/rover_esp32 .*|port: /tmp/rover_esp32|' "$HW" > $LOG/hardware_bench.yaml
grep -E "interface:|channel:|port:" $LOG/hardware_bench.yaml
ros2 launch rover_cat_hardware jetson.launch.py camera:=false relay:=false hw_params:=$LOG/hardware_bench.yaml \
  > $LOG/launch.log 2>&1 & pids+=($!)
sleep 2
python3 "$HERE/bench_test.py"; rc=$?
kill "${pids[@]}" 2>/dev/null; sleep 1; pkill -f rover_cat 2>/dev/null; pkill -f fake_ 2>/dev/null
echo "logs in $LOG"; exit $rc
