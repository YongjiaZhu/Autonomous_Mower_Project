"""Start SLAM Toolbox and RViz against an ALREADY RUNNING garden Gazebo.

Gazebo MUST have been launched with map_tf:=false. Do not use this launch
if static map->odom TF is still active.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    slam_dir = get_package_share_directory('mower_slam')
    toolbox_dir = get_package_share_directory('slam_toolbox')
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(toolbox_dir, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': os.path.join(
                slam_dir, 'config', 'mapper_params_online_async.yaml'),
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_lifecycle_manager': 'false',
        }.items(),
    )
    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.join(slam_dir, 'rviz', 'mapping.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        slam,
        rviz,
    ])
