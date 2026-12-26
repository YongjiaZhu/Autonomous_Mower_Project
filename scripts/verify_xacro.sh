#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
if [[ -f install/setup.bash ]]; then source install/setup.bash; fi
cd "$(dirname "$0")/.."
MODEL="src/mower_description/urdf/mower_415x.urdf.xacro"
ros2 run xacro xacro "$MODEL" > /tmp/mower_415x_check.urdf
python3 - <<'PY'
import xml.etree.ElementTree as ET
root=ET.parse('/tmp/mower_415x_check.urdf').getroot()
links=root.findall('link'); joints=root.findall('joint')
print('robot:',root.get('name'))
print('links:',len(links),'joints:',len(joints))
print('total masses:',sum(float(m.get('value')) for m in root.findall('./link/inertial/mass')),'kg')
assert root.get('name')=='mower_415x'
assert len(links) >= 8
assert len(joints) >= 8
assert abs(sum(float(m.get('value')) for m in root.findall('./link/inertial/mass')) - 9.7)<1e-4
PY
if command -v ign >/dev/null 2>&1; then
  ign sdf -p /tmp/mower_415x_check.urdf > /tmp/mower_415x_check.sdf
  echo 'SDF conversion succeeded: /tmp/mower_415x_check.sdf'
fi
