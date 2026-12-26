#!/usr/bin/env bash
# BCD + A* + MPC: 0.10m additional SDF margin + safe straight-through transitions.
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
source /opt/ros/humble/setup.bash
[[ ! -f install/setup.bash ]] || source install/setup.bash
exec python3 planning_3d_six/coverage_study/run_coverage_fast18.py \
  --mode pilot --pilot-bounds -2.3 -1.3 2.1 7.9 --start -2.0 3.0 \
  --radius 0.35 --margin 0.10 --scan-stop-m 0.45 \
  --speed 1.8 --max-angular 1.5 --sweep-axis auto "$@"
