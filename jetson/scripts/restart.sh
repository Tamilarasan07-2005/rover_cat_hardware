#!/bin/bash
# Restart after editing .env / config (config is used straight from the workspace: --symlink-install)
source "$(dirname "$0")/common.sh"
check_env
dc up -d --force-recreate camera rover
