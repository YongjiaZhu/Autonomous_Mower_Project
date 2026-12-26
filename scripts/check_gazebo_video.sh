#!/usr/bin/env bash
# Does NOT drive the mower. Only records a short Gazebo GUI preview and checks it.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
python3 planning_3d_six/control_study/record_gazebo.py --test --seconds 4 \
  --out planning_3d_six/gazebo_video_check.mp4 "$@"
echo '已保存: planning_3d_six/gazebo_video_check.mp4'
echo '先播放检查有无庭院画面：ffplay -autoexit planning_3d_six/gazebo_video_check.mp4'
