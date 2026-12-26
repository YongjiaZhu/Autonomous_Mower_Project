#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
if ros2 node list 2>/dev/null | grep -Eq '^/(slam_toolbox|async_slam_toolbox_node|bt_navigator|controller_server|robot_state_publisher|mower_bridge|gazebo_six_planner_follower|mower_manual_mapping_panel_v2|mower_manual_mapping_panel)$'; then
  echo '检测到其他 ROS2 仿真/控制节点。请关闭旧 Gazebo、SLAM、Nav2、手动控制面板后重试。'
  exit 2
fi
if pgrep -af 'gz sim server' >/dev/null; then
  echo '检测到旧 Gazebo 服务器。请先正常关闭，不要重复启动。'
  exit 2
fi
echo '启动三维场景 + Gazebo 底盘 + /cmd_vel bridge；不启动 SLAM/Nav2/RViz。'
exec ros2 launch "$WS/planning_3d_six/online/gazebo_planning_only.launch.py" "$@"
