#!/usr/bin/env python3
"""Check garden scenario and launch selectors without ROS or Gazebo runtime."""
from pathlib import Path
import xml.etree.ElementTree as ET
import ast

workspace = Path(__file__).resolve().parents[1]
worlds = workspace / 'src/mower_gazebo/worlds'
old = ET.parse(worlds / 'lawn.sdf').getroot()
new = ET.parse(worlds / 'lawn_garden.sdf').getroot()
assert old.find('world').attrib['name'] == 'lawn'
garden = new.find('world')
assert garden is not None and garden.attrib['name'] == 'lawn_garden'
models = {m.attrib['name'] for m in garden.findall('model')}
mandatory = {'grass_plane','north_fence','south_fence','east_fence','west_fence',
             'garden_partition_west','garden_partition_east','central_walkway',
             'charging_station','tree_nw_1','tree_se_1',
             'flowerbed_south','flowerbed_north_west'}
assert mandatory <= models, sorted(mandatory - models)
assert len(models) == len(garden.findall('model')), 'duplicate names'
assert len(models) >= 25, 'not enough obstacle and scenery objects'
for f in [workspace/'src/mower_gazebo/launch/sim.launch.py',
          workspace/'src/mower_bringup/launch/sim.launch.py']:
    text = f.read_text()
    ast.parse(text)
    assert 'world' in text and 'lawn_garden' in text
plugins = [(p.attrib.get('filename'),p.attrib.get('name')) for p in garden.findall('plugin')]
assert any('ignition-gazebo-physics-system' in (name or '') for name,_ in plugins)
print(f'PASS: lawn.sdf preserved, garden world parsed, {len(models)} models, Launch selectors found.')
