"""Preserve existing V6 stack; start OLD explorer disarmed, NEW explorer armed.

NOTE: Needs existing mower_exploration, mower_slam, mower_gazebo installed.
No second mapping or Nav2 instance is launched.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    original=get_package_share_directory('mower_exploration')
    tare=get_package_share_directory('mower_tare2d')
    base=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(original,'launch','fast_mapping.launch.py')),
        launch_arguments={'autostart':'false','dashboard':'false',
                          'show_rviz':LaunchConfiguration('show_rviz'),
                          'rviz_software':LaunchConfiguration('rviz_software')}.items())
    new=Node(package='mower_tare2d',executable='tare2d_explorer',
             name='mower_tare2d_explorer',output='screen',
             parameters=[os.path.join(tare,'config','tare2d_params.yaml'),
                         {'auto_start':ParameterValue(LaunchConfiguration('autostart'),value_type=bool)}])
    return LaunchDescription([
        DeclareLaunchArgument('autostart',default_value='true'),
        DeclareLaunchArgument('show_rviz',default_value='true'),
        DeclareLaunchArgument('rviz_software',default_value='true'),
        LogInfo(msg='TARE2D: previous V6 explorer remains DISARMED; new TARE2D controls Nav2'),
        base,
        TimerAction(period=34.0,actions=[new]),
    ])
