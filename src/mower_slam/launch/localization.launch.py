"""Launch online laser localization (backend:=slam_toolbox or backend:=amcl) publishing map->odom."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    backend = LaunchConfiguration('backend').perform(context)
    map_yaml = LaunchConfiguration('map_yaml').perform(context)
    slam_dir = get_package_share_directory('mower_slam')

    if backend == 'amcl':
        return [
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[{'use_sim_time': True, 'yaml_filename': map_yaml}],
            ),
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[os.path.join(slam_dir, 'config', 'amcl_params.yaml')],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'autostart': True,
                    'node_names': ['map_server', 'amcl'],
                }],
            ),
        ]
    return [
        Node(
            package='slam_toolbox',
            executable='localization_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[os.path.join(slam_dir, 'config', 'mapper_params_localization.yaml')],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='amcl',
                              description='amcl or slam_toolbox'),
        DeclareLaunchArgument('map_yaml', default_value=''),
        OpaqueFunction(function=_setup),
    ])
