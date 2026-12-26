#!/usr/bin/env bash
set -euo pipefail
WORKSPACE="${MOWER_WS:-$HOME/robot_projects/mower_415x_humble_ws}"
mkdir -p "$WORKSPACE/maps"
source /opt/ros/humble/setup.bash
if [[ -f "$WORKSPACE/install/setup.bash" ]]; then
  source "$WORKSPACE/install/setup.bash"
fi
if ! ros2 pkg prefix nav2_map_server >/dev/null 2>&1; then
  echo 'Missing nav2_map_server. Run: sudo apt install ros-humble-nav2-map-server' >&2
  exit 1
fi
PREFIX="$WORKSPACE/maps/garden_$(date +%Y%m%d_%H%M%S)"
echo "Saving /map to ${PREFIX}.pgm and ${PREFIX}.yaml"
ros2 run nav2_map_server map_saver_cli -f "$PREFIX" \
  --ros-args -p map_subscribe_transient_local:=true
ls -lh "${PREFIX}.yaml" "${PREFIX}.pgm"
