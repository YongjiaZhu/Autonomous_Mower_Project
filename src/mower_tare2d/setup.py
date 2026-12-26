from glob import glob
import os
from setuptools import setup

package_name='mower_tare2d'
setup(name=package_name,version='0.1.0',packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages',['resource/'+package_name]),
                  ('share/'+package_name,['package.xml']),
                  (os.path.join('share',package_name,'launch'),glob('launch/*.launch.py')),
                  (os.path.join('share',package_name,'config'),glob('config/*.yaml'))],
      install_requires=['setuptools','numpy'],zip_safe=True,
      maintainer='Mower Research',maintainer_email='research@example.com',
      description='TARE-inspired hierarchical incremental 2D exploration graph + Nav2',
      license='Apache-2.0',
      entry_points={'console_scripts':['tare2d_explorer = mower_tare2d.explorer:main']})
