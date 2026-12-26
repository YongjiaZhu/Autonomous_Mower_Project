"""Launch ONE garden Gazebo, ONE SLAM Toolbox, Nav2 Humble, and armed-on-request explorer.

Start with rviz:=false for WSL2 to reduce GPU load.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction, LogInfo)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from mower_exploration.nav_params import generate_nav_params


def launch_nav2(context, *args, **kwargs):
    nav2_dir = get_package_share_directory('nav2_bringup')
    explore_dir = get_package_share_directory('mower_exploration')
    defaults = os.path.join(nav2_dir, 'params', 'nav2_params.yaml')
    overrides = os.path.join(explore_dir, 'config', 'nav2_explore_overrides.yaml')
    params = generate_nav_params(defaults, overrides)
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_composition': 'False',
            'params_file': params,
        }.items(),
    )
    return [LogInfo(msg='Nav2 params merged into ' + params), nav2]


def generate_launch_description():
    slam_dir = get_package_share_directory('mower_slam')
    explore_dir = get_package_share_directory('mower_exploration')
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_dir, 'launch', 'garden_mapping.launch.py')),
        launch_arguments={'rviz': LaunchConfiguration('rviz')}.items(),
    )
    explorer = Node(
        package='mower_exploration', executable='frontier_explorer',
        name='mower_frontier_explorer', output='screen',
        parameters=[os.path.join(explore_dir, 'config', 'explorer_params.yaml'),
                    {'auto_start': ParameterValue(LaunchConfiguration('autostart'), value_type=bool)}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='false'),
        mapping,
        # Existing mower_slam launches SLAM after 9 seconds.
        TimerAction(period=17.0, actions=[OpaqueFunction(function=launch_nav2)]),
        TimerAction(period=24.0, actions=[explorer]),
        LogInfo(msg='Exploration remains DISARMED until /exploration/start is called.'),
    ])
