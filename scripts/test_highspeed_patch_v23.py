#!/usr/bin/env python3
import sys,tempfile
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parent))
from patch_diffdrive_highspeed_v23 import patch_file

xml='<robot><gazebo><plugin name="ignition::gazebo::systems::DiffDrive">\n<max_linear_velocity>0.4</max_linear_velocity><min_linear_velocity>-0.2</min_linear_velocity>\n<max_angular_velocity>1.0</max_angular_velocity><min_angular_velocity>-1.0</min_angular_velocity>\n<max_linear_acceleration>0.35</max_linear_acceleration><min_linear_acceleration>-0.5</min_linear_acceleration>\n<max_angular_acceleration>1.3</max_angular_acceleration><min_angular_acceleration>-1.3</min_angular_acceleration>\n</plugin></gazebo></robot>'
with tempfile.TemporaryDirectory() as d:
  root=Path(d); f=root/'src/mower_description/urdf/mower_415x.urdf.xacro'
  f.parent.mkdir(parents=True); f.write_text(xml)
  patch_file(root); patch_file(root,check=True)
  text=f.read_text(); assert '<max_linear_velocity>2.60' in text
  patch_file(root)
  assert len(list((root/'backups').glob('*')))==1
print('Patch tests passed')
