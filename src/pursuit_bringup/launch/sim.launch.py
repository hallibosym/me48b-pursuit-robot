"""Gazebo Harmonic office world + pursuit robot + ROS<->GZ bridge + TF + robot_localization."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    desc = get_package_share_directory('pursuit_description')
    bring = get_package_share_directory('pursuit_bringup')
    world = LaunchConfiguration('world').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    world_path = world if world.endswith('.sdf') else os.path.join(desc, 'worlds', world + '.sdf')
    with open(os.path.join(desc, 'config', 'building.yaml')) as f:
        b = yaml.safe_load(f)
    x, y, yaw = b['robot_start']
    with open(os.path.join(desc, 'urdf', 'pursuit_bot.urdf')) as f:
        urdf = f.read()
    sim_time = {'use_sim_time': True}

    gui_config = LaunchConfiguration('gui_config').perform(context)
    gz_cmd = ['gz', 'sim', '-r', world_path] + (['--gui-config', gui_config] if gui_config else []) if gui else ['gz', 'sim', '-r', '-s', '--headless-rendering', world_path]
    return [
        ExecuteProcess(cmd=gz_cmd, output='screen'),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'pursuit_bot', '-file', os.path.join(desc, 'models', 'pursuit_bot.sdf'),
                        '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(yaw)]),
        Node(package='pursuit_bringup', executable='clock_throttle', output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='screen',
             parameters=[{'config_file': os.path.join(bring, 'config', 'bridge.yaml'), **sim_time}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_service_bridge',
             arguments=['/world/office/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
             parameters=[sim_time]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': urdf, **sim_time}]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
             parameters=[os.path.join(bring, 'config', 'ekf.yaml'), sim_time]),
    ]


def generate_launch_description():
    desc = get_package_share_directory('pursuit_description')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='office', description='office | office_dark | path.sdf'),
        DeclareLaunchArgument('gui', default_value='false', description='Open the Gazebo GUI'),
        DeclareLaunchArgument('gui_config', default_value='', description='Gazebo GUI config file (optional)'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', '/opt/ros/jazzy/share'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(desc, 'models')),
        OpaqueFunction(function=setup),
    ])
