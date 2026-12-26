"""Start garden Gazebo simulation and async SLAM Toolbox mapping in one command.

Only one Gazebo instance should run. This includes mower_bringup with
map_tf=false so SLAM Toolbox is the ONLY map->odom publisher.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    slam_dir = get_package_share_directory('mower_slam')
    bringup_dir = get_package_share_directory('mower_bringup')
    toolbox_dir = get_package_share_directory('slam_toolbox')

    gazebo_and_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': 'lawn_garden',
            'rviz': 'false',
            'map_tf': 'false',  # CRITICAL: no static map->odom
        }.items(),
    )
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
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz2 mapping visualization'),
        gazebo_and_robot,
        # Gazebo launches its model via a 5 second timer in mower_gazebo.
        TimerAction(period=9.0, actions=[slam]),
        TimerAction(period=11.0, actions=[rviz]),
    ])
