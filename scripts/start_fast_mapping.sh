#!/usr/bin/env bash
set -euo pipefail
WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo 'ROS2 Humble not detected: /opt/ros/humble/setup.bash' >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
if [[ ! -f "$WORKSPACE/install/setup.bash" ]]; then
  echo "Please compile first: cd '$WORKSPACE' && colcon build --symlink-install" >&2
  exit 1
fi
source "$WORKSPACE/install/setup.bash"
if ! ros2 pkg prefix mower_exploration >/dev/null 2>&1; then
  echo 'mower_exploration not installed; run colcon build --symlink-install --packages-select mower_exploration' >&2
  exit 1
fi
mkdir -p "$WORKSPACE/maps"
echo 'Starting 415X garden Gazebo + SLAM + Nav2 + RViz + exploration progress...'
echo 'Use autostart:=false or dashboard:=false if needed.'
exec ros2 launch mower_exploration fast_mapping.launch.py "$@"
