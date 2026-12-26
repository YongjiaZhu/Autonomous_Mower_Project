#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CFG="$WS/my_conf26.rviz"
if [[ ! -f "$CFG" ]]; then
  echo "找不到你自己的 RViz 配置：$CFG；不会创建/重置配置。" >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
exec env LIBGL_ALWAYS_SOFTWARE=1 ros2 run rviz2 rviz2 -d "$CFG" --ros-args -p use_sim_time:=true
