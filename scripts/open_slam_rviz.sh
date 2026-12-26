#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
CONF="$(ros2 pkg prefix mower_exploration)/share/mower_exploration/rviz/fast_mapping.rviz"
if [[ ! -f "$CONF" ]]; then
    echo "RViz config not installed: $CONF" >&2
    exit 1
fi
if ros2 node list 2>/dev/null | grep -qx /rviz2; then
    echo 'An /rviz2 node is already running. Switch to that RViz2 window first.'
    exit 0
fi
echo "Opening RViz2 with /map display: $CONF"
QT_X11_NO_MITSHM=1 LIBGL_ALWAYS_SOFTWARE=1 \
  ros2 run rviz2 rviz2 -d "$CONF" --ros-args -p use_sim_time:=true
