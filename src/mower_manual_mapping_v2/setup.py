import os
from glob import glob
from setuptools import setup
name = 'mower_manual_mapping_v2'
setup(name=name, version='2.3.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                  ('share/' + name, ['package.xml']),
                  (os.path.join('share', name, 'launch'), glob('launch/*.launch.py'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Mower 415X Project', maintainer_email='robotics@example.com',
      description='Manual-only mapping dashboard V2.3 high-speed smooth manual mapping', license='Apache-2.0',
      entry_points={'console_scripts': [
          'manual_map_saver_v2 = mower_manual_mapping_v2.saver:main',
          'manual_map_panel_v2 = mower_manual_mapping_v2.panel:main']})
