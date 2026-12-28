"""Launch Gazebo Fortress golden_yard + Enterprise C++17 Lifecycle PNC node.
Supports loading a real slam_toolbox .yaml/.pgm map via map_yaml:=<path> (no SDF ground-truth required).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    world_name = LaunchConfiguration('world').perform(context)
    map_yaml = LaunchConfiguration('map_yaml').perform(context)
    bringup_dir = get_package_share_directory('mower_bringup')
    gazebo_dir = get_package_share_directory('mower_gazebo')
    pnc_dir = get_package_share_directory('mower_pnc_cpp')

    sdf_path = os.path.join(gazebo_dir, 'worlds', world_name + '.sdf')
    params_file = os.path.join(pnc_dir, 'config', 'pnc_params.yaml')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': world_name,
            'rviz': LaunchConfiguration('rviz'),
            'headless': LaunchConfiguration('headless'),
            'map_tf': 'true',
        }.items(),
    )

    pnc_node = Node(
        package='mower_pnc_cpp',
        executable='mower_pnc_lifecycle_node',
        name='mower_pnc_node',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': True,
                'map_yaml_path': map_yaml,
                'world_sdf_path': sdf_path,
                'odom_origin_x': -2.8 if world_name == 'golden_yard' else 0.0,
                'odom_origin_y': -2.2 if world_name == 'golden_yard' else 0.0,
                'odom_origin_yaw': 0.0,
                'result_json_path': LaunchConfiguration('result_json_path'),
            },
        ],
    )

    return [
        sim,
        TimerAction(period=6.0, actions=[pnc_node]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='golden_yard'),
        DeclareLaunchArgument('map_yaml', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('result_json_path', default_value=''),
        OpaqueFunction(function=_setup),
    ])
