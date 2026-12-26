#!/usr/bin/env bash
set -eo pipefail
WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"
mkdir -p "$WORKSPACE/maps/two_stage"
exec ros2 launch mower_exploration two_stage_mapping.launch.py "$@"
