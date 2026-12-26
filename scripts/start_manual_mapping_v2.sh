#!/usr/bin/env bash
# One clean new Gazebo+SLAM session. Never inject a pose into a running SLAM.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
mkdir -p "$WS/backups" "$WS/.locks"
exec 9>"$WS/.locks/manual_mapping_origin00.lock"
if ! flock -n 9; then
    echo '另一套 V2.2 建图启动进程已运行；禁止重复启动。'
    exit 2
fi
# Must be patched before building, and the mapping chain must NOT start static map->odom.
python3 "$WS/scripts/patch_spawn_origin_00.py" --workspace "$WS" --check || exit 2
SLAM_LAUNCH="$WS/src/mower_slam/launch/garden_mapping.launch.py"
if ! grep -Eq "['\"]map_tf['\"][[:space:]]*:[[:space:]]*['\"]false['\"]" "$SLAM_LAUNCH"; then
    echo '无法确认 SLAM 关闭静态 map->odom，拒绝启动，防止 TF 竞争。'
    exit 2
fi
# Refuse overlapping robot sessions. Do not indiscriminately kill other programs.
if ros2 node list 2>/dev/null | grep -Eq '^/(slam_toolbox|async_slam_toolbox_node|mower_frontier_explorer|controller_server|bt_navigator|robot_state_publisher|mower_manual_map_saver|mower_manual_map_saver_v2|mower_manual_mapping_panel_v2|mower_manual_mapping_panel|mower_bridge)$'; then
    echo '发现上一轮机器人/SLAM/导航节点。请先关闭旧 Gazebo、SLAM、面板和 RViz，再重试。'
    ros2 node list | grep -E 'slam|mower|bridge|controller|navigator|robot_state' || true
    exit 2
fi
# Extra Gazebo Fortress guard: a lingering world can survive after ROS bridge closes.
if command -v ign >/dev/null 2>&1; then
    if timeout 5s ign service -l 2>/dev/null | grep -Eq '^/world/lawn_garden/create$'; then
        echo '旧 Gazebo lawn_garden 世界仍在运行！先退出旧 Gazebo，禁止再次生成机器人。'
        exit 2
    fi
fi
# Keep old maps as backups, but do NOT reuse old session data/ROI on next launch.
STATEDIR="$WS/maps/manual_mapping_v2"
if [ -d "$STATEDIR" ] && [ -n "$(ls -A "$STATEDIR" 2>/dev/null)" ]; then
    ARCHIVE="$WS/backups/manual_v2_before_origin00_$(date +%Y%m%d_%H%M%S)"
    if [ -e "$ARCHIVE" ]; then ARCHIVE="${ARCHIVE}_$$"; fi
    mv "$STATEDIR" "$ARCHIVE"
    echo "已归档旧地图与旧位姿范围缓存：$ARCHIVE"
fi
mkdir -p "$STATEDIR"
echo '新会话：单一 Gazebo 模型(0,0,0)，新 SLAM、新 ROI，5 秒自动保存。'
echo '提示：若 Gazebo 旧窗口未退出，先关闭；本程序不向运行中的模型瞬移。'
exec ros2 launch mower_manual_mapping_v2 manual_mapping_v2.launch.py
