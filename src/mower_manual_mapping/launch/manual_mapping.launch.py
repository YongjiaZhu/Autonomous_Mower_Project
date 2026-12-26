"""Only garden Gazebo + SLAM + 5-second saving. No Nav2, Frontier, RViz, or teleop GUI auto-start."""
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
    saver = Node(package='mower_manual_mapping', executable='manual_map_saver',
                 name='mower_manual_map_saver', output='screen',
                 parameters=[{'use_sim_time': True, 'save_interval_s': 5.0,
                              'save_dir': str(Path.home() / 'robot_projects/mower_415x_humble_ws/maps/manual_mapping')}])
    return LaunchDescription([
        LogInfo(msg='MANUAL ONLY: Gazebo + SLAM Toolbox + 5-second map saver. No Frontier, Nav2 or RViz autostart.'),
        mapping,
        TimerAction(period=12.0, actions=[saver]),
    ])
