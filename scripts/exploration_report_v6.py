#!/usr/bin/env python3
"""Compare recent mapping attempts from the explorer's CSV (stdlib only)."""
import csv
import math
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
path = ROOT / 'maps' / 'explore_progress.csv'


def as_float(value):
    try:
        x = float(value)
        return x if math.isfinite(x) else 0.
    except (TypeError, ValueError):
        return 0.


def split_runs(records):
    runs = []
    group = []
    last_t = -1.
    for r in records:
        t = as_float(r.get('elapsed_s'))
        if group and t + 1e-3 < last_t:
            runs.append(group)
            group = []
        group.append(r)
        last_t = t
    if group:
        runs.append(group)
    return runs


def main():
    if not path.is_file():
        print('No mapping CSV found:', path)
        print('Run the exploration first and wait for at least one checkpoint.')
        return
    with path.open(newline='', encoding='utf-8') as f:
        records = list(csv.DictReader(f))
    runs = split_runs(records)
    print('Runs in CSV:', len(runs))
    print('ROI percent is reference observed fraction, not proof of usable map.')
    print('Measurements reflect wall-clock process elapsed, not simulated time.')
    for i, run in list(enumerate(runs, start=1))[-5:]:
        begin, end = run[0], run[-1]
        t = as_float(end.get('elapsed_s'))
        m2 = as_float(end.get('roi_known_m2'))
        start_m2 = as_float(begin.get('roi_known_m2'))
        growth = max(0., m2 - start_m2)
        rate = growth * 60. / t if t > 1. else 0.
        total_goals = int(as_float(end.get('goals')))
        success = int(as_float(end.get('success')))
        print(f'#{i}: {end.get("state", "?"):9s} | {t:6.1f}s | '
              f'ROI {as_float(end.get("roi_observed_percent")):5.1f}% | '
              f'new ~{growth:6.1f}m² | {rate:5.1f}m²/min | '
              f'goals {success}/{total_goals}')
        print('   event:', str(end.get('event',''))[:110])
    print('For fair comparisons, use identical world, spawn, ROI and WSL load.')


if __name__ == '__main__':
    main()
