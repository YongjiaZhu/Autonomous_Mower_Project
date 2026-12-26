#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ ! -f "$ROOT/install/setup.bash" ]]; then
  echo "Missing ROS2 overlay. Run colcon build in $ROOT" >&2
  exit 1
fi
source "$ROOT/install/setup.bash"
ros2 pkg prefix mower_tare2d >/dev/null || { echo 'mower_tare2d not compiled' >&2; exit 1; }
echo 'TARE-2D start: one Gazebo + one SLAM + one Nav2; old V6 explorer disarmed.'
echo 'Watch: ros2 topic echo /tare2d/progress --once'
exec ros2 launch mower_tare2d tare2d_mapping.launch.py "$@"
