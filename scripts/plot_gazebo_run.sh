#!/usr/bin/env bash
set -eo pipefail
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
FOLDER="${1:?请输入单次结果文件夹路径，如 planning_3d_six/gazebo_results/2026...}"
python3 planning_3d_six/online/plot_run.py --folder "$FOLDER"
if command -v feh >/dev/null 2>&1; then feh "$FOLDER/trajectory_comparison.png"; else echo '未安装 feh，图片已生成，可 sudo apt install feh'; fi
