"""Mower simulation with switchable Gazebo Fortress worlds (ROS 2 Humble)."""
import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_SPAWNS = {
    'lawn': ('0.0', '0.0', '0.0'),
    'lawn_garden': ('0.0', '0.0', '0.0'),
    'golden_yard': ('-2.8', '-2.2', '0.0'),
}


def _runtime_setup(context, *args, **kwargs):
    world_name = LaunchConfiguration('world').perform(context)
    if world_name not in DEFAULT_SPAWNS:
        raise RuntimeError(
            f'Unsupported world: {world_name!r}. Use lawn, lawn_garden, or golden_yard.'
        )

    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    sx_arg = LaunchConfiguration('spawn_x').perform(context)
    sy_arg = LaunchConfiguration('spawn_y').perform(context)
    syaw_arg = LaunchConfiguration('spawn_yaw').perform(context)
    def_x, def_y, def_yaw = DEFAULT_SPAWNS[world_name]
    spawn_x = sx_arg if sx_arg != '' else def_x
    spawn_y = sy_arg if sy_arg != '' else def_y
    spawn_yaw = syaw_arg if syaw_arg != '' else def_yaw

    description_dir = get_package_share_directory('mower_description')
    gazebo_dir = get_package_share_directory('mower_gazebo')
    ros_gz_dir = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(gazebo_dir, 'worlds', world_name + '.sdf')
    if not os.path.isfile(world_file):
        raise FileNotFoundError(f'Gazebo world not installed: {world_file}')

    xacro_file = os.path.join(description_dir, 'urdf', 'mower_415x.urdf.xacro')
    robot_xml = xacro.process_file(xacro_file).toxml()
    urdf_path = os.path.join(tempfile.gettempdir(), f'mower_415x_{os.getpid()}.urdf')
    with open(urdf_path, 'w', encoding='utf-8') as handle:
        handle.write(robot_xml)

    bridge_file = os.path.join(gazebo_dir, 'config', 'bridge.yaml')
    resource_parent = os.path.dirname(description_dir)
    old_resources = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    resource_path = os.pathsep.join(filter(None, [resource_parent, old_resources]))

    gz_flags = '-r -s ' if headless else '-r '
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_flags + world_file}.items(),
    )
    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen', parameters=[{'robot_description': robot_xml, 'use_sim_time': True}],
    )
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='mower_bridge',
        output='screen', parameters=[{'config_file': bridge_file, 'use_sim_time': True}],
    )
    map_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', spawn_x, '--y', spawn_y, '--z', '0',
                   '--yaw', spawn_yaw, '--pitch', '0', '--roll', '0',
                   '--frame-id', 'map', '--child-frame-id', 'odom'],
        condition=IfCondition(LaunchConfiguration('map_tf')),
    )
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', world_name, '-file', urdf_path, '-name', 'mower_415x',
                   '-x', spawn_x, '-y', spawn_y, '-z', '0.012', '-Y', spawn_yaw],
    )
    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', os.path.join(description_dir, 'config', 'mower.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    return [
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_path),
        gazebo, rsp, bridge, map_tf,
        TimerAction(period=4.0, actions=[spawn]),
        rviz,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='golden_yard',
                              description='Gazebo world: golden_yard, lawn_garden, or lawn'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo server without GUI (-s)'),
        DeclareLaunchArgument('map_tf', default_value='true'),
        DeclareLaunchArgument('spawn_x', default_value=''),
        DeclareLaunchArgument('spawn_y', default_value=''),
        DeclareLaunchArgument('spawn_yaw', default_value=''),
        OpaqueFunction(function=_runtime_setup),
    ])
