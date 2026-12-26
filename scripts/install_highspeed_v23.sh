#!/usr/bin/env bash
# V2.3: patch Gazebo DiffDrive speed/acceleration after stopping simulation.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
source /opt/ros/humble/setup.bash
if ros2 node list 2>/dev/null | grep -Eq '^/(robot_state_publisher|mower_bridge|mower_manual_mapping_panel_v2|slam_toolbox|async_slam_toolbox_node)$'; then
  echo '请先关闭 Gazebo/SLAM/面板，不能在运行中升级底盘插件。' >&2; exit 2
fi
if command -v ign >/dev/null && timeout 3s ign service -l 2>/dev/null | grep -Eq '/world/(lawn|lawn_garden)/'; then
  echo '检测到 Gazebo 世界仍在运行，先退出仿真。' >&2; exit 2
fi
python3 "$WS/scripts/patch_diffdrive_highspeed_v23.py" --workspace "$WS"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mower_description mower_manual_mapping_v2 --base-paths src
source "$WS/install/setup.bash"
python3 "$WS/scripts/patch_diffdrive_highspeed_v23.py" --workspace "$WS" --check
printf '\n底盘与面板已重新编译。请开启新的 Gazebo 会话来生效。\n'
