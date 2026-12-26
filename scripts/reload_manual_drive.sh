#!/usr/bin/env bash
# Restart ONLY the stage manual driver, never Gazebo/SLAM/Nav2/map saver.
set -eo pipefail
WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"
echo "检查并停止先前卡住的手动驾驶程序（仅 manual_stage_drive）..."
mapfile -t PIDS < <(pgrep -f '[m]ower_exploration.*manual_stage_drive(_gui)?($|[[:space:]])' || true)
for pid in "${PIDS[@]}"; do
  [[ "$pid" = "$$" ]] && continue
  echo "正在停止旧驾驶进程: $pid"
  kill -INT "$pid" 2>/dev/null || true
done
sleep 1
for pid in "${PIDS[@]}"; do
  [[ "$pid" = "$$" ]] && continue
  if kill -0 "$pid" 2>/dev/null; then
    kill -TERM "$pid" 2>/dev/null || true
  fi
done
# Briefly publish zero velocity, but do not touch any Gazebo/SLAM processes.
timeout 4s ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.0}}' >/dev/null 2>&1 || true
echo "正在打开新的图形手动驾驶窗口..."
exec ros2 run mower_exploration manual_stage_drive_gui
