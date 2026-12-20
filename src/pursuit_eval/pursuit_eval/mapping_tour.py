"""Drive the robot through every room while slam_toolbox maps, then save the map.

slam_toolbox's map frame starts at the robot spawn pose; the saved YAML origin is shifted by
building.yaml robot_start so that map frame == Gazebo world frame afterwards.
"""
import math
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from pursuit_perception.building import load_building

TOUR_WORLD = [(-4.0, 0.0), (-4.0, 2.4), (-6.5, 2.6), (-6.5, 3.3), (-2.0, 3.3), (-1.0, 2.0),
              (1.5, 3.2), (4.0, 2.2), (6.0, 2.2), (5.5, 4.0), (4.0, 2.2), (4.0, 0.0), (7.0, 0.3),
              (2.0, 0.0), (2.0, -2.4), (5.5, -2.5), (5.5, -4.2), (2.5, -3.4), (2.0, -2.0), (2.0, 0.0),
              (-5.0, 0.0), (-5.0, -2.4), (-7.0, -2.5), (-3.0, -3.6), (-2.0, -2.0), (-5.0, -2.0),
              (-5.0, 0.0), (-7.0, 0.0)]


def main():
    rclpy.init()
    nav = BasicNavigator(node_name='mapping_tour')
    nav.declare_parameter('map_out', '/tmp/office_map')
    out = nav.get_parameter('map_out').value
    b = load_building()
    sx, sy, syaw = b['robot_start']
    assert abs(syaw) < 1e-6, 'tour assumes robot_start yaw == 0'
    nav.waitUntilNav2Active(localizer='robot_localization')  # SLAM provides map->odom, skip AMCL
    time.sleep(3.0)
    for i, (wx, wy) in enumerate(TOUR_WORLD):
        g = PoseStamped()
        g.header.frame_id = 'map'
        g.header.stamp = nav.get_clock().now().to_msg()
        g.pose.position.x, g.pose.position.y = wx - sx, wy - sy
        g.pose.orientation.w = 1.0
        nav.goToPose(g)
        t0 = time.time()
        while not nav.isTaskComplete():
            if time.time() - t0 > 90:
                nav.cancelTask()
            time.sleep(0.2)
        nav.get_logger().info(f'tour point {i + 1}/{len(TOUR_WORLD)} ({wx},{wy}): {nav.getResult()}')
    nav.get_logger().info(f'saving map to {out}')
    subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', out,
                    '--ros-args', '-p', 'use_sim_time:=true'], check=False)
    # shift origin so that map frame == world frame
    with open(out + '.yaml') as f:
        lines = f.readlines()
    with open(out + '.yaml', 'w') as f:
        for ln in lines:
            if ln.startswith('origin:'):
                vals = [float(v) for v in ln.split('[')[1].split(']')[0].split(',')]
                vals[0] += sx
                vals[1] += sy
                ln = f'origin: [{vals[0]:.4f}, {vals[1]:.4f}, {vals[2]:.4f}]\n'
            f.write(ln)
    nav.get_logger().info('MAPPING DONE')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
