#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
RESULT_DIR="${1:-current_results}"
if [[ ! -d "$RESULT_DIR" || ! -f "$RESULT_DIR/runs.csv" ]];then
    echo "No runs.csv under $RESULT_DIR. Run benchmark first."
    exit 1
fi
python3 plot_metrics.py --input "$RESULT_DIR/runs.csv"
echo
printf 'Trajectories:\n'; ls -1 "$RESULT_DIR"/C*.png 2>/dev/null || true
printf '\nMetric charts:\n'; ls -1 "$RESULT_DIR"/metrics/*.png
if command -v feh >/dev/null 2>&1;then
    echo 'Opening charts in Ubuntu image viewer. Arrow keys flip pages; Q quits.'
    feh --scale-down --auto-zoom "$RESULT_DIR"/C*.png "$RESULT_DIR"/metrics/*.png
elif command -v xdg-open >/dev/null 2>&1;then
    echo 'feh missing; install with sudo apt install -y feh.'
    xdg-open "$RESULT_DIR/metrics/01_success_rate.png" || true
else
    echo 'Install viewer with: sudo apt install -y feh'
fi
