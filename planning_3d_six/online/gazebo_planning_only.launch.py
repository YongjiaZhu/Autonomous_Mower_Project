"""Gazebo Fortress garden + robot + bridge. NO SLAM, Nav2, static map->odom, RViz."""
import os
import tempfile
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc=get_package_share_directory('mower_description')
    gz_pkg=get_package_share_directory('mower_gazebo')
    ros_gz=get_package_share_directory('ros_gz_sim')
    xacro_file=os.path.join(desc,'urdf','mower_415x.urdf.xacro')
    xml=xacro.process_file(xacro_file).toxml()
    fd,expanded=tempfile.mkstemp(prefix='mower_415x_planning_',suffix='.urdf')
    with os.fdopen(fd,'w') as f:f.write(xml)
    world=os.path.join(gz_pkg,'worlds','lawn_garden.sdf')
    bridge_file=os.path.join(gz_pkg,'config','bridge.yaml')
    path=os.pathsep.join(filter(None,[os.path.dirname(desc),os.environ.get('IGN_GAZEBO_RESOURCE_PATH','')]))
    gazebo=IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(ros_gz,'launch','gz_sim.launch.py')),
               launch_arguments={'gz_args':'-r '+world+''}.items())
    rsp=Node(package='robot_state_publisher',executable='robot_state_publisher',
             parameters=[{'robot_description':xml,'use_sim_time':True}],output='screen')
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',name='mower_bridge',
                parameters=[{'config_file':bridge_file,'use_sim_time':True}],output='screen')
    spawn=Node(package='ros_gz_sim',executable='create',output='screen',
               arguments=['-world','lawn_garden','-file',expanded,'-name','mower_415x',
                          '-x',LaunchConfiguration('spawn_x'),'-y',LaunchConfiguration('spawn_y'),
                          '-z','0.012','-Y',LaunchConfiguration('spawn_yaw')])
    return LaunchDescription([
        DeclareLaunchArgument('spawn_x',default_value='0'),
        DeclareLaunchArgument('spawn_y',default_value='0'),
        DeclareLaunchArgument('spawn_yaw',default_value='0'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH',path),
        gazebo,rsp,bridge,TimerAction(period=5.0,actions=[spawn]),
    ])
