"""One-command demo: Gazebo original lawn scene + SLAM + Nav2 + Frontier
+ RViz 2D mapping + small live progress dashboard.

Default auto exploration is for Gazebo ONLY; not real robot safety verified.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('mower_exploration')
    core = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'auto_explore.launch.py')),
        launch_arguments={'rviz': 'false',
                          'autostart': LaunchConfiguration('autostart')}.items())
    mapping_view = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(pkg, 'rviz', 'fast_mapping.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))
    dashboard = Node(
        package='mower_exploration', executable='exploration_dashboard',
        output='screen', condition=IfCondition(LaunchConfiguration('dashboard')))
    return LaunchDescription([
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Automatically start frontier exploration after readiness checks'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open pre-configured SLAM RViz view'),
        DeclareLaunchArgument('dashboard', default_value='true',
                              description='Open progress window (requires python3-tk)'),
        core,
        TimerAction(period=30.0, actions=[mapping_view]),
        TimerAction(period=34.0, actions=[dashboard]),
    ])
