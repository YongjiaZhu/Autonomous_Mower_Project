#!/usr/bin/env python3
"""Static preflight for the 415X fast mapping upgrade (no ROS runtime needed)."""
from pathlib import Path
import ast
import sys
import yaml
root = Path(__file__).resolve().parents[1]
pkg = root / 'src' / 'mower_exploration'
needed = [
  pkg / 'launch' / 'fast_mapping.launch.py',
  pkg / 'launch' / 'auto_explore.launch.py',
  pkg / 'mower_exploration' / 'explorer_node.py',
  pkg / 'mower_exploration' / 'frontiers.py',
  pkg / 'mower_exploration' / 'map_export.py',
  pkg / 'mower_exploration' / 'progress_dashboard.py',
  pkg / 'config' / 'explorer_params.yaml',
  pkg / 'rviz' / 'fast_mapping.rviz',
]
for path in needed:
    if not path.exists():
        print('MISSING:', path)
        sys.exit(1)
for path in pkg.rglob('*.py'):
    ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
for path in list(pkg.rglob('*.yaml')) + list(pkg.rglob('*.rviz')):
    yaml.safe_load(path.read_text(encoding='utf-8'))
rviz = (pkg / 'rviz' / 'fast_mapping.rviz').read_text(encoding='utf-8')
assert '/map' in rviz and '/scan' in rviz and '/exploration/progress_marker' in rviz
print('PASS: scripts, launch, algorithms, parameters, RViz and YAML are present and syntax-valid')
print('NOTE: ROS2/Gazebo end-to-end functionality must be tested on your WSL2.')
