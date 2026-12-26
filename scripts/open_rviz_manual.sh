#!/usr/bin/env bash
set -eo pipefail
WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"
if [[ -f "$WORKSPACE/my_conf26.rviz" ]]; then
  CONFIG="$WORKSPACE/my_conf26.rviz"
elif [[ -f "$WORKSPACE/my_slam.rviz" ]]; then
  CONFIG="$WORKSPACE/my_slam.rviz"
else
  CONFIG="$(ros2 pkg prefix mower_exploration)/share/mower_exploration/rviz/fast_mapping.rviz"
fi
echo "Using RViz config: $CONFIG"
export LIBGL_ALWAYS_SOFTWARE=1
exec ros2 run rviz2 rviz2 -d "$CONFIG" --ros-args -p use_sim_time:=true
