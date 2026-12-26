#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
echo '==== Gazebo 世界模型生成位置 ===='
python3 "$WS/scripts/patch_spawn_origin_00.py" --workspace "$WS" --check || true
echo '==== 不应同时出现两套 Gazebo/SLAM 节点 ===='
ros2 node list | sort | grep -E 'slam|mower|bridge|robot_state|navigator|frontier' || true
echo '==== /odom 初始坐标（静止时应接近 0,0） ===='
timeout 5s ros2 topic echo /odom --once --field pose.pose.position || true
echo '==== TF: odom -> base_link ===='
timeout 5s ros2 run tf2_ros tf2_echo odom base_link 2>&1 | head -n 18 || true
echo '==== TF: map -> base_link ===='
timeout 5s ros2 run tf2_ros tf2_echo map base_link 2>&1 | head -n 18 || true
echo '==== 谁在广播 TF ===='
ros2 topic info /tf -v || true
echo '==== 进度与保存状态 ===='
ros2 service call /manual_mapping_v2/status std_srvs/srv/Trigger '{}' || true
