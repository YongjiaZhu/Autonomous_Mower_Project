#!/usr/bin/env bash
# Run AFTER launching the simulator in another terminal. Fails fast if a topic is absent.
set -euo pipefail
source /opt/ros/humble/setup.bash
if [ -f "$HOME/mower_415x_humble_ws/install/setup.bash" ]; then
  source "$HOME/mower_415x_humble_ws/install/setup.bash"
fi
for name in /clock /cmd_vel /odom /tf /tf_static /joint_states /scan /imu; do
  if ros2 topic list | grep -qx "$name"; then
    printf 'OK    %s\n' "$name"
  else
    printf 'ERROR %s is missing\n' "$name" >&2
    exit 1
  fi
done
printf '\nCheck these manually; ensure Gazebo is unpaused:\n'
printf ' ros2 topic hz /odom\n ros2 topic hz /scan\n ros2 topic hz /imu\n'
printf ' ros2 run tf2_ros tf2_echo odom base_link\n'
printf ' ros2 run tf2_ros tf2_echo base_link laser_link\n'
