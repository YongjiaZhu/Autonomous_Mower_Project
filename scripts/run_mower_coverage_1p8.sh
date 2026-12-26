#!/usr/bin/env bash
# Research III: isolated high-speed 1.8 m/s Gazebo BCD+A*+MPC verification.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
source /opt/ros/humble/setup.bash
if [ -f install/setup.bash ]; then source install/setup.bash; fi
exec python3 planning_3d_six/coverage_study/run_coverage_fast18.py "$@"
