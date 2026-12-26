import os
from glob import glob
from setuptools import setup

package_name = 'mower_exploration'
setup(
    name=package_name, version='0.2.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Mower Research', maintainer_email='research@example.com',
    description='Conservative frontier exploration using Nav2 Humble and SLAM Toolbox',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'frontier_explorer = mower_exploration.explorer_node:main',
        'exploration_dashboard = mower_exploration.progress_dashboard:main',
        'stage_map_saver = mower_exploration.stage_map_saver:main',
        'stage_operator_panel = mower_exploration.stage_operator_panel:main',
        'manual_stage_drive = mower_exploration.manual_drive:main',
        'manual_stage_drive_gui = mower_exploration.manual_drive_gui:main',
    ]},
)
