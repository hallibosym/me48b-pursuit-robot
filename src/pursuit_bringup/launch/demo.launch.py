"""Full system: simulation + Nav2/AMCL + perception + fusion + pursuit behaviour (+ logging).

  ros2 launch pursuit_bringup demo.launch.py                      # headless, all sensors
  ros2 launch pursuit_bringup demo.launch.py gui:=true rviz:=true # watch it
  ros2 launch pursuit_bringup demo.launch.py use_security:=false  # ablation: no building cameras
  ros2 launch pursuit_bringup demo.launch.py use_camera:=false use_thermal:=false  # LiDAR-only fusion
  ros2 launch pursuit_bringup demo.launch.py lowlight:=true       # dark building (thermal matters)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

ARGS = {
    'gui': ('false', 'Gazebo GUI'),
    'rviz': ('false', 'RViz'),
    'gui_config': ('', 'Gazebo GUI config file (optional, e.g. docs/media/demo_gui.config)'),
    'rviz_config': ('', 'RViz config file (default: pursuit_bringup/rviz/pursuit.rviz)'),
    'rviz_display': ('', 'X display for RViz only, e.g. :6 (screen recordings); default: inherit'),
    'lowlight': ('false', 'low-light world (office_dark)'),
    'world': ('', 'override: world name or .sdf path'),
    'use_camera': ('true', 'fuse the RGB-D camera detector'),
    'use_lidar': ('true', 'fuse the LiDAR cluster detector'),
    'use_thermal': ('true', 'fuse the thermal detector'),
    'use_security': ('true', 'use the building security cameras for re-acquisition'),
    'fire': ('true', 'allow firing the turret'),
    'manager': ('true', 'run the pursuit state machine (false = robot stays still, for sensor tests)'),
    'shadow_ekfs': ('true', 'run single-sensor EKFs alongside (offline ablation)'),
    'person_mode': ('random', 'random | scripted | static'),
    'person_start': ('', 'start node of the person (building.yaml person_graph); default: in front of the '
                         'robot, or hidden in room NE (ne_2) when fire:=true so the mission has something to find'),
    'seed': ('1', 'random seed for the person'),
    'person_speed': ('0.0', 'm/s, 0 = building.yaml default'),
    'mission_timeout': ('300.0', 's'),
    'log_dir': ('', 'if set: write KPI logs here'),
    'duration': ('300.0', 'logger duration after GO [s]'),
}


def b(context, name):
    return context.launch_configurations[name].lower() in ('true', '1', 'yes')


def setup(context):
    bring = get_package_share_directory('pursuit_bringup')
    desc = get_package_share_directory('pursuit_description')
    nav2 = get_package_share_directory('nav2_bringup')
    c = context.launch_configurations
    st = {'use_sim_time': True}
    world = c['world'] or ('office_dark' if b(context, 'lowlight') else 'office')
    acts = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bring, 'launch', 'sim.launch.py')),
                                 launch_arguments={'world': world, 'gui': c['gui'], 'gui_config': c['gui_config']}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
                                 launch_arguments={'use_sim_time': 'true', 'slam': 'False',
                                                   'map': os.path.join(desc, 'maps', 'office.yaml'),
                                                   'params_file': os.path.join(bring, 'config', 'nav2_params.yaml'),
                                                   'use_composition': 'True', 'autostart': 'true'}.items()),
        # ---- perception
        Node(package='pursuit_perception', executable='camera_detector', parameters=[st]),
        Node(package='pursuit_perception', executable='lidar_detector', parameters=[st]),
        Node(package='pursuit_perception', executable='thermal_detector', parameters=[st]),
        Node(package='pursuit_perception', executable='target_ekf', name='target_ekf', output='screen',
             parameters=[st, {'use_camera': b(context, 'use_camera'), 'use_lidar': b(context, 'use_lidar'),
                              'use_thermal': b(context, 'use_thermal')}]),
        # ---- behaviour
        Node(package='pursuit_behavior', executable='turret_controller', parameters=[st]),
        # ---- simulation-side helpers (person actor + shot referee)
        Node(package='pursuit_behavior', executable='person_mover', output='screen',
             parameters=[st, {'mode': c['person_mode'], 'seed': int(c['seed']), 'start_node': c['person_start'] or ('ne_2' if b(context, 'fire') else ''),
                              'speed': float(c['person_speed'])}]),
        Node(package='pursuit_behavior', executable='shot_referee', output='screen', parameters=[st]),
    ]
    if b(context, 'manager'):
        acts.append(Node(package='pursuit_behavior', executable='pursuit_manager', output='screen',
                         parameters=[st, {'use_security': b(context, 'use_security'), 'fire_enabled': b(context, 'fire'),
                                          'mission_timeout': float(c['mission_timeout'])}]))
    if b(context, 'use_security'):
        acts.append(Node(package='pursuit_perception', executable='security_monitor', parameters=[st]))
    if b(context, 'shadow_ekfs'):
        for name, cam, lid, th in (('camera', True, False, False), ('lidar', False, True, False),
                                   ('thermal', False, False, True)):
            acts.append(Node(package='pursuit_perception', executable='target_ekf', name=f'ekf_{name}_only',
                             parameters=[st, {'use_camera': cam, 'use_lidar': lid, 'use_thermal': th,
                                              'output_topic': f'/eval/{name}/estimate',
                                              'status_topic': f'/eval/{name}/status'}]))
    if c['log_dir']:
        acts.append(Node(package='pursuit_eval', executable='run_logger', output='screen',
                         parameters=[st, {'out_dir': c['log_dir'], 'duration': float(c['duration'])}]))
    if b(context, 'rviz'):
        acts.append(Node(package='rviz2', executable='rviz2',
                         arguments=['-d', c['rviz_config'] or os.path.join(bring, 'rviz', 'pursuit.rviz')],
                         additional_env={'DISPLAY': c['rviz_display']} if c['rviz_display'] else None,
                         parameters=[st]))
    return acts


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
                             + [OpaqueFunction(function=setup)])
