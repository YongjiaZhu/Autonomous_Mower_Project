#!/usr/bin/env bash
# Execute original benchmark C01-C08 scenes with all six planners in Gazebo.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
[[ -f planning_3d_six/online/follow_gazebo.py ]] || { echo '缺少第二阶段 follow_gazebo.py，请安装第二阶段包' >&2; exit 2; }
[[ -f planning_3d_six/src/benchmark.py ]] || { echo '缺少离线 benchmark.py，请安装六算法离线包' >&2; exit 2; }
if [[ " $* " != *' --dry-run '* && " $* " != *' --help '* && " $* " != *' -h '* ]]; then
  source /opt/ros/humble/setup.bash
  source "$WS/install/setup.bash"
fi
python3 planning_3d_six/online/run_offline_cases_gazebo.py "$@"
