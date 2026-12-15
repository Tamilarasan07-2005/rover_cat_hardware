#!/bin/bash
# Build the image (on top of BASE_IMAGE) and then the ROS workspace.
#   ./scripts/build.sh          image + workspace
#   ./scripts/build.sh --base   ALSO build the fallback base image (RSUSB librealsense, ~1-1.5 h)
#   ./scripts/build.sh --ws     workspace only (after you edit code / config)
source "$(dirname "$0")/common.sh"
check_env; check_usb
if [ "${1:-}" = "--base" ]; then
  $SUDO docker build -t jetson_ros_humble:humble -f "$ROOT/docker/Dockerfile.base" "$ROOT/docker"
fi
if [ "${1:-}" != "--ws" ]; then
  dc build rover
fi
dc run --rm build
