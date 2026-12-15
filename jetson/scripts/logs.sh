#!/bin/bash
# ./scripts/logs.sh            follow both containers
# ./scripts/logs.sh rover      follow one
source "$(dirname "$0")/common.sh"
dc logs -f --tail 100 "$@"
