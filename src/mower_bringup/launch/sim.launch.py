"""Main user entrypoint with world and headless selector."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_file = os.path.join(
        get_package_share_directory('mower_gazebo'), 'launch', 'sim.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='golden_yard',
                              description='golden_yard (10x8m fast), lawn_garden (24x20m), or lawn'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('map_tf', default_value='true'),
        DeclareLaunchArgument('spawn_x', default_value=''),
        DeclareLaunchArgument('spawn_y', default_value=''),
        DeclareLaunchArgument('spawn_yaw', default_value=''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'rviz': LaunchConfiguration('rviz'),
                'headless': LaunchConfiguration('headless'),
                'map_tf': LaunchConfiguration('map_tf'),
                'spawn_x': LaunchConfiguration('spawn_x'),
                'spawn_y': LaunchConfiguration('spawn_y'),
                'spawn_yaw': LaunchConfiguration('spawn_yaw'),
            }.items(),
        ),
    ])
