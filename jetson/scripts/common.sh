#!/bin/bash
# shared helpers (same idea as your jetson_robotics/scripts/common.sh)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE=(docker compose --env-file "$ROOT/.env" -f "$ROOT/docker/docker-compose.yml")
SUDO=""
if ! docker info >/dev/null 2>&1; then SUDO="sudo"; fi
dc() { $SUDO "${COMPOSE[@]}" "$@"; }

check_usb() {
  if [ "${SKIP_USB_CHECK:-0}" = "1" ]; then return 0; fi
  mountpoint -q /mnt/usb || { echo "ERROR: /mnt/usb is not mounted (Docker data lives there)"; exit 1; }
  [ -f /mnt/usb/.usb_ok ] || { echo "ERROR: /mnt/usb/.usb_ok missing - wrong drive?"; exit 1; }
  local root; root=$($SUDO docker info -f '{{.DockerRootDir}}' 2>/dev/null || true)
  [ "$root" = "/mnt/usb/docker-data" ] || echo "WARNING: Docker root is '$root', expected /mnt/usb/docker-data"
  local free; free=$(df -BG --output=avail /mnt/usb | tail -1 | tr -dc 0-9)
  [ "${free:-0}" -ge 5 ] || echo "WARNING: only ${free} GB free on /mnt/usb"
}

check_env() {
  [ -f "$ROOT/.env" ] || { echo "No $ROOT/.env - run ./scripts/setup_jetson.sh first"; exit 1; }
}
