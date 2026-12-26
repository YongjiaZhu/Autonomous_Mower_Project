#!/usr/bin/env python3
"""Static verification (does not claim robot runtime validation)."""
from pathlib import Path
import ast
import sys
import yaml

root = Path(__file__).resolve().parents[1]
files = [
    'src/mower_exploration/package.xml',
    'src/mower_exploration/setup.py',
    'src/mower_exploration/launch/auto_explore.launch.py',
    'src/mower_exploration/config/nav2_explore_overrides.yaml',
    'src/mower_exploration/config/explorer_params.yaml',
    'src/mower_exploration/mower_exploration/explorer_node.py',
    'src/mower_exploration/mower_exploration/frontiers.py',
    'src/mower_slam/launch/garden_mapping.launch.py',
    'src/mower_gazebo/worlds/lawn_garden.sdf',
]
for s in files:
    if not (root / s).exists():
        print('MISSING', s)
        sys.exit(2)
    print('OK', s)
for f in (root / 'src/mower_exploration').rglob('*.py'):
    ast.parse(f.read_text(encoding='utf-8'), filename=str(f))
for f in (root / 'src/mower_exploration/config').glob('*.yaml'):
    yaml.safe_load(f.read_text(encoding='utf-8'))
print('Static Python and YAML syntax OK (Gazebo/Nav2 runtime must still be tested on Ubuntu).')
