#!/usr/bin/env python3
"""File-level validation, does not replace Gazebo/SLAM runtime tests."""
from pathlib import Path
import ast
import sys
import xml.etree.ElementTree as ET
import yaml

ws = Path(__file__).resolve().parent.parent
slam = ws / 'src' / 'mower_slam'
for file in (slam / 'launch').glob('*.launch.py'):
    ast.parse(file.read_text(encoding='utf-8'))
ET.parse(slam / 'package.xml')
params = yaml.safe_load((slam/'config'/'mapper_params_online_async.yaml').read_text(encoding='utf-8'))
p = params['slam_toolbox']['ros__parameters']
assert p['base_frame'] == 'base_link'
assert p['odom_frame'] == 'odom'
assert p['map_frame'] == 'map'
assert p['scan_topic'] == '/scan'
launch = (slam/'launch'/'garden_mapping.launch.py').read_text(encoding='utf-8')
assert "'map_tf': 'false'" in launch
assert "'world': 'lawn_garden'" in launch
rviz = yaml.safe_load((slam/'rviz'/'mapping.rviz').read_text(encoding='utf-8'))
assert rviz['Visualization Manager']['Global Options']['Fixed Frame'] == 'map'
assert (ws / 'src' / 'mower_gazebo' / 'worlds' / 'lawn_garden.sdf').exists(), 'Garden world missing!'
print('PASS: mower_slam package, YAML, Launch, RViz and garden world structure.')
