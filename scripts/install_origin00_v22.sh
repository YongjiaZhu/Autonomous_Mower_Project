#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
source /opt/ros/humble/setup.bash
mkdir -p backups
touch backups/COLCON_IGNORE
# Patch only the spawn arguments of existing Gazebo launch and keep the full original in backups.
python3 scripts/patch_spawn_origin_00.py --workspace "$WS"
colcon build --symlink-install --packages-select mower_gazebo mower_manual_mapping_v2 --base-paths src
source "$WS/install/setup.bash"
python3 scripts/patch_spawn_origin_00.py --workspace "$WS" --check
printf '
安装完成。关闭所有旧 Gazebo/SLAM/控制窗口后重新开始一轮地图。
'
