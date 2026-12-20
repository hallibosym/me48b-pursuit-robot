"""Build the static map once: sim + slam_toolbox + Nav2 (no AMCL) + scripted exploration tour.

  ros2 launch pursuit_bringup mapping.launch.py
  (the tour node saves the map to <repo>/src/pursuit_description/maps/office when done)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bring = get_package_share_directory('pursuit_bringup')
    nav2 = get_package_share_directory('nav2_bringup')
    params = os.path.join(bring, 'config', 'nav2_params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('map_out', default_value='/tmp/office_map'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bring, 'launch', 'sim.launch.py')),
                                 launch_arguments={'gui': LaunchConfiguration('gui')}.items()),
        # slam_toolbox is a lifecycle node in Jazzy: reuse its launch file (configure + activate)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'use_sim_time': 'true',
                              'slam_params_file': os.path.join(bring, 'config', 'slam_toolbox.yaml')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'navigation_launch.py')),
                                 launch_arguments={'use_sim_time': 'true', 'params_file': params,
                                                   'use_composition': 'False'}.items()),
        # keep the person out of the map: park it outside the building while mapping
        TimerAction(period=8.0, actions=[ExecuteProcess(cmd=[
            'gz', 'service', '-s', '/world/office/set_pose', '--reqtype', 'gz.msgs.Pose',
            '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
            '--req', 'name: "person", position: {x: 30.0, y: 30.0, z: 0.0}'], output='screen')]),
        Node(package='pursuit_eval', executable='mapping_tour', output='screen',
             parameters=[{'use_sim_time': True, 'map_out': LaunchConfiguration('map_out')}]),
    ])
