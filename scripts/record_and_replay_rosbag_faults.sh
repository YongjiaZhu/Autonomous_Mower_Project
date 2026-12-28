#!/usr/bin/env bash
set -euo pipefail
MODE="${1:-record}"
BAG_DIR="${2:-$HOME/robot_projects/mower_415x_humble_ws/rosbags/fault_regression_bag}"
set +u
source /opt/ros/humble/setup.bash
source "$HOME/robot_projects/mower_415x_humble_ws/install/setup.bash"
set -u

if [[ "$MODE" == "record" ]]; then
  rm -rf "$BAG_DIR"
  mkdir -p "$(dirname "$BAG_DIR")"
  echo "Recording rosbag2 fault regression bag to $BAG_DIR (Ctrl+C to stop)..."
  ros2 bag record -o "$BAG_DIR" \
    /clock /odom /imu /scan /cmd_vel /mower/blade_cmd_vel /mower/pnc_status /mower/inject_slow_callback_ms /pose /amcl_pose /tf /tf_static
elif [[ "$MODE" == "replay" ]]; then
  echo "Replaying rosbag2 fault regression bag from $BAG_DIR with --clock..."
  ros2 bag play "$BAG_DIR" --clock --rate 1.0
else
  echo "Usage: $0 [record|replay] [bag_dir]"
  exit 1
fi
