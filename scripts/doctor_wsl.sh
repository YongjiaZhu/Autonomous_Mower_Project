#!/usr/bin/env bash
# Diagnose WSL + ROS2 Humble + Gazebo Fortress without modifying the system.
set -u
section() { printf '\n==== %s ====\n' "$1"; }
section 'OS / WSL'
(lsb_release -ds || true)
(uname -r || true)
if grep -qi microsoft /proc/version; then echo 'WSL kernel detected'; else echo 'WSL kernel not detected (native Linux is fine)'; fi
section 'ROS2'
if [[ -f /opt/ros/humble/setup.bash ]]; then
  echo '/opt/ros/humble/setup.bash exists'
  source /opt/ros/humble/setup.bash
  echo "ROS_DISTRO=${ROS_DISTRO:-not set}"
  ros2 pkg list 2>/dev/null | grep -E '^(ros_gz_sim|ros_gz_bridge|robot_state_publisher|xacro)$' || true
else
  echo 'ROS2 Humble not detected at /opt/ros/humble'
fi
section 'Gazebo / CLI'
for command_name in ign gz colcon rosdep xacro; do
  command -v "$command_name" || echo "MISSING: $command_name"
done
if command -v ign >/dev/null 2>&1; then ign gazebo --version 2>&1 | head -n 3 || true; fi
section 'WSLg / GUI'
echo "DISPLAY=${DISPLAY:-empty}"
echo "WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-empty}"
if command -v glxinfo >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
  timeout 12 glxinfo -B 2>&1 | grep -E 'OpenGL renderer string|OpenGL core profile version string|OpenGL version string|Error|unable to open' || true
else
  echo 'glxinfo missing or DISPLAY empty; use sudo apt install mesa-utils and inspect WSLg.'
fi
section 'Graphics note'
echo 'WSLg/OpenGL check is not proof that Gazebo GPU LiDAR will run; validate with live simulator.'
