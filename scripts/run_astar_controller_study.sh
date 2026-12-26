#!/usr/bin/env bash
# A* fixed path x PID / PurePursuit / LQR / MPC, Gazebo Fortress ROS2 Humble.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
[[ -f planning_3d_six/src/benchmark.py ]] || { echo '缺少离线六算法模块 planning_3d_six/src/benchmark.py' >&2; exit 2; }
[[ -f planning_3d_six/online/tracking.py ]] || { echo '缺少第二阶段模块 planning_3d_six/online/tracking.py' >&2; exit 2; }
if [[ " $* " != *' --dry-run '* && " $* " != *' --help '* && " $* " != *' -h '* ]]; then
  source /opt/ros/humble/setup.bash
  source "$WS/install/setup.bash"
fi
python3 planning_3d_six/control_study/batch.py "$@"
