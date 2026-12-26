#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
CAP="${MOWER_MAX_COMMAND_MPS:-2.2}"
START="${MOWER_START_SPEED_MPS:-1.2}"
export CAP START
python3 - <<'PY2'
import os,math
cap=float(os.environ['CAP']); start=float(os.environ['START'])
if not(math.isfinite(cap) and 0.1<=cap<=5.0 and math.isfinite(start) and 0<=start<=5):
    raise SystemExit('速度设置超出允许范围 0~5 m/s')
PY2
exec ros2 run mower_manual_mapping_v2 manual_map_panel_v2 --ros-args \
  -p use_sim_time:=true -p max_command_mps:="$CAP" -p default_speed_mps:="$START"
