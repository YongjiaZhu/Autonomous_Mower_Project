#!/usr/bin/env bash
# Stable southern-half mowing using BCD + clearance-aware A* + MPC.
# Start Gazebo separately with scripts/start_gazebo_planning_only.sh.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
source /opt/ros/humble/setup.bash
if [[ -f install/setup.bash ]]; then source install/setup.bash; fi
# Default: south_grass (half garden), 0.65 m/s, conservative slew,
# keep the lidar hard stop ABOVE the 0.15 m sensor minimum.
# --max-swaths 5 --min-coverage-pct 0 is ONLY a short smoke run.
exec python3 planning_3d_six/coverage_study/run_coverage_fast18.py \
  --mode half --half-zone south --start -7.0 -2.0 \
  --sweep-axis auto --radius 0.35 --margin 0.10 \
  --blade-width 0.22 --overlap 0.10 \
  --speed 0.65 --max-angular 1.05 \
  --max-accel 0.50 --max-decel 1.10 \
  --max-angular-accel 1.50 --max-lateral-accel 0.65 \
  --scan-stop-m 0.45 --reaction-time 0.25 \
  --goal-tolerance 0.12 --max-cross-track 0.55 \
  --slow-cross-track 0.20 --recovery-speed 0.18 \
  --min-coverage-pct 90 \
  "$@"
