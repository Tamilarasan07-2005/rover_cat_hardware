#!/bin/bash
# Closed-loop mission simulator from rover_cat_autonomy, run with the HARDWARE arena config
# (rule-book zones, real camera size, dig spots).  No ROS / Gazebo needed (numpy, opencv, shapely).
#   ./sim_mission_hw.sh --seed 3 --cycles 2 --tmax 560 --png /tmp/run.png
HERE="$(cd "$(dirname "$0")" && pwd)"
SIM="$HERE/../../rover_cat_autonomy"
TMP=$(mktemp "$SIM/test/_sim_mission_hw_XXXX.py")
trap 'rm -f "$TMP"' EXIT
sed -e "s|os.path.join(PKG, 'config', 'arena.yaml')|'$HERE/../config/arena_hw.yaml'|" "$SIM/test/sim_mission.py" > "$TMP"
cd "$SIM" && python3 "$TMP" "$@"
