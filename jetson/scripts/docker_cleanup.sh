#!/bin/bash
# Safe cleanup: dangling images + build cache only.  Never removes volumes, the workspace or
# tagged images (jetson_ros_humble:humble, rover_cat_hw:humble).  Asks first.
source "$(dirname "$0")/common.sh"
$SUDO docker system df
read -rp "Remove dangling images and build cache? [y/N] " a
[[ "${a:-n}" =~ ^[Yy]$ ]] || exit 0
$SUDO docker image prune -f
$SUDO docker builder prune -f
$SUDO docker system df
