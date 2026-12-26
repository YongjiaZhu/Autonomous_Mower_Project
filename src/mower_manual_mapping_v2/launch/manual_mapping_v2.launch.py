"""Gazebo + SLAM + independent 5-second saver. No Nav2/Frontier, no RViz autostart."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    slam = get_package_share_directory('mower_slam')
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam, 'launch', 'garden_mapping.launch.py')),
        launch_arguments={'rviz': 'false'}.items())
    saver = Node(package='mower_manual_mapping_v2', executable='manual_map_saver_v2',
                 name='mower_manual_map_saver_v2', output='screen',
                 parameters=[{'use_sim_time': True, 'save_interval_s': 5.0, 'spawn_world_x': 0.0, 'spawn_world_y': 0.0,
                              'garden_min_x': -11.85, 'garden_max_x': 11.85,
                              'garden_min_y': -9.85, 'garden_max_y': 9.85,
                              'save_dir': str(Path.home() / 'robot_projects/mower_415x_humble_ws/maps/manual_mapping_v2')}])
    return LaunchDescription([
        LogInfo(msg='MANUAL V2.2 fresh world origin(0,0): Gazebo + SLAM + 5s saves; Frontier/Nav2/RViz not started'),
        mapping,
        TimerAction(period=12.0, actions=[saver]),
    ])
