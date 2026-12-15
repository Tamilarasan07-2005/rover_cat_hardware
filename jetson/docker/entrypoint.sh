#!/bin/bash
# rover_cat entrypoint: source ROS (+ the RSUSB realsense overlay if present), write the
# CycloneDDS config for the current network, build the workspace if needed, then run the command.
set -e
source /opt/ros/humble/setup.bash
[ -f /opt/rs_ws/install/setup.bash ] && source /opt/rs_ws/install/setup.bash
if [ -d /opt/rsusb/lib ]; then
  export LD_LIBRARY_PATH=/opt/rsusb/lib:/opt/rsusb/lib/aarch64-linux-gnu:${LD_LIBRARY_PATH}
fi

# ---- CycloneDDS: robot interface + loopback, unicast to the laptop -------------------------
# Loopback is always included so the rover's own nodes keep talking if the Wi-Fi drops mid-run.
IFACE=${ROBOT_IFACE:-wlan0}
PEERS="<Peer address=\"127.0.0.1\"/>"
for ip in ${LAPTOP_IP:-} ${EXTRA_PEERS:-}; do PEERS="$PEERS<Peer address=\"$ip\"/>"; done
IFACES="<NetworkInterface name=\"lo\" multicast=\"false\"/>"
if ip -4 addr show "$IFACE" 2>/dev/null | grep -q inet; then
  IFACES="$IFACES<NetworkInterface name=\"$IFACE\" multicast=\"false\"/>"
else
  echo "[entrypoint] WARNING: $IFACE has no IPv4 address - running local-only (laptop will not see topics)."
fi
cat > /tmp/cyclonedds.xml <<XML
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces>$IFACES</Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>100</MaxAutoParticipantIndex>
      <Peers>$PEERS</Peers>
    </Discovery>
    <Internal><SocketReceiveBufferSize min="10MB"/></Internal>
  </Domain>
</CycloneDDS>
XML
export CYCLONEDDS_URI=file:///tmp/cyclonedds.xml

# ---- workspace ----------------------------------------------------------------------------
if [ "${AUTO_BUILD:-1}" = "1" ] && [ -d /workspace/src ] && [ ! -f /workspace/install/setup.bash ]; then
  echo "[entrypoint] first start: building /workspace (colcon) ..."
  (cd /workspace && colcon build --symlink-install --parallel-workers 2) || echo "[entrypoint] colcon build FAILED"
fi
[ -f /workspace/install/setup.bash ] && source /workspace/install/setup.bash
exec "$@"
