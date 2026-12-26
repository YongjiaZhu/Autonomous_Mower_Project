import os
from glob import glob
from setuptools import setup

name = 'mower_manual_mapping'
setup(name=name, version='1.0.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                  ('share/' + name, ['package.xml']),
                  (os.path.join('share', name, 'launch'), glob('launch/*.launch.py'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Research Project', maintainer_email='research@example.com',
      description='Safe manual SLAM mapping, 5 second occupancy map saving, strict ROI progress',
      license='Apache-2.0',
      entry_points={'console_scripts': [
          'manual_map_saver = mower_manual_mapping.saver:main',
          'manual_map_panel = mower_manual_mapping.panel:main']})
