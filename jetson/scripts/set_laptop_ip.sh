#!/bin/bash
# ./scripts/set_laptop_ip.sh 192.168.0.20     (competition network) then ./scripts/restart.sh
source "$(dirname "$0")/common.sh"
check_env
[ $# -eq 1 ] || { echo "usage: $0 <laptop-ip>"; exit 1; }
cp "$ROOT/.env" "$ROOT/.env.bak.$(date +%Y%m%d%H%M%S)"
sed -i "s/^LAPTOP_IP=.*/LAPTOP_IP=$1/" "$ROOT/.env"
grep LAPTOP_IP "$ROOT/.env"
