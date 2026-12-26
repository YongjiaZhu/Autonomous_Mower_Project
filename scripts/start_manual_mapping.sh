#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
mkdir -p "$WS/maps/manual_mapping"
if ros2 node list 2>/dev/null | grep -Eq '^/(slam_toolbox|async_slam_toolbox_node|mower_frontier_explorer|controller_server|bt_navigator|robot_state_publisher|mower_manual_map_saver)$'; then
  echo '已经检测到旧的 SLAM / Frontier / Nav2 节点。'
  echo '先停止原来的 ROS2 启动终端，不要重开第二套 Gazebo 或 SLAM。'
  exit 2
fi
exec ros2 launch mower_manual_mapping manual_mapping.launch.py
