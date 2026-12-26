#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
exec ros2 run mower_manual_mapping manual_map_panel --ros-args -p use_sim_time:=true "$@"
