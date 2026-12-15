#!/bin/bash
# Writes ~/cyclonedds_laptop.xml (same as the one in det.txt, plus loopback) from laptop/.env
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
set -a; source "$ROOT/.env"; set +a
OUT=${1:-$HOME/cyclonedds_laptop.xml}
[ -f "$OUT" ] && cp "$OUT" "$OUT.bak.$(date +%Y%m%d%H%M%S)"
cat > "$OUT" <<XML
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces><NetworkInterface name="lo" multicast="false"/><NetworkInterface name="$LAPTOP_IFACE" multicast="false"/></Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>100</MaxAutoParticipantIndex>
      <Peers><Peer address="127.0.0.1"/><Peer address="$ROBOT_IP"/></Peers>
    </Discovery>
    <Internal><SocketReceiveBufferSize min="10MB"/></Internal>
  </Domain>
</CycloneDDS>
XML
echo "wrote $OUT"
