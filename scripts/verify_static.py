#!/usr/bin/env python3
"""Static project checks: do NOT claim Gazebo or ROS runtime validation."""
from pathlib import Path
from xml.etree import ElementTree as ET
import ast, sys, struct
try:
    import yaml
except ImportError:
    yaml = None

root = Path(__file__).resolve().parents[1]
xml_paths = list(root.glob('src/**/*.xml')) + list(root.glob('src/**/*.xacro')) + list(root.glob('src/**/*.sdf'))
for p in xml_paths:
    ET.parse(p)
for p in root.glob('src/**/*.launch.py'):
    ast.parse(p.read_text(encoding='utf-8'), filename=str(p))
if yaml is not None:
    for p in root.glob('src/**/*.yaml'):
        yaml.safe_load(p.read_text(encoding='utf-8'))

x = ET.parse(root/'src/mower_description/urdf/mower_415x.urdf.xacro').getroot()
assert x.tag == 'robot'
world = ET.parse(root/'src/mower_gazebo/worlds/lawn.sdf').getroot()
assert world.find('./world') is not None
bridge = yaml.safe_load((root/'src/mower_gazebo/config/bridge.yaml').read_text()) if yaml else []
assert len(bridge)==7 if yaml else True
assert any(item['ros_topic_name']=='/tf' for item in bridge) if yaml else True
stl=root/'src/mower_description/meshes/outer_shell_415x.stl'
with stl.open('rb') as f:
    f.seek(80); count=struct.unpack('<I',f.read(4))[0]
assert stl.stat().st_size == 84+50*count
print(f'PASS XML:{len(xml_paths)} YAML:{len(list(root.glob("src/**/*.yaml")))} STL facets:{count} Python launches:{len(list(root.glob("src/**/*.launch.py")))}')
print('NOTE: requires real Ubuntu 22.04 + Humble + Fortress runtime validation.')
