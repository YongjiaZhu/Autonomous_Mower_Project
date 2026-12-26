"""Start proven V2 Frontier + independent 60 s map save, without RViz/UI."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('mower_exploration')
    original = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'fast_mapping.launch.py')),
        launch_arguments={'autostart': LaunchConfiguration('autostart'),
                          'rviz': 'false', 'dashboard': 'false'}.items())
    saver = Node(
        package='mower_exploration', executable='stage_map_saver',
        name='mower_stage_map_saver', output='screen',
        parameters=[{'use_sim_time': True,
                     'save_interval_s': 60.0,
                     'stage_target_percent': 85.0,
                     'stage1_roi': [-12.0, 12.0, -4.2, 5.8],
                     'stage2_roi': [-12.0, 12.0, 5.8, 15.8],
                     'save_dir': os.path.expanduser('~/robot_projects/mower_415x_humble_ws/maps/two_stage')}])
    operator_panel = Node(package='mower_exploration', executable='stage_operator_panel',
        name='mower_stage_operator_panel', output='screen',
        condition=IfCondition(LaunchConfiguration('operator_panel')))
    return LaunchDescription([
        DeclareLaunchArgument('operator_panel', default_value='true',
                              description='Show automatic stage notifications; RViz remains manual'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Automatically explore first half of the lawn'),
        LogInfo(msg='V2.2 faster Frontier + half-ROI progress + immediate stage alerts + 60s saving; RViz manual my_conf26.rviz'),
        original,
        TimerAction(period=5.0, actions=[saver]),
        TimerAction(period=35.0, actions=[operator_panel]),
    ])
