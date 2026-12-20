#!/usr/bin/env python3
"""Dump the live ROS graph of OUR nodes (+ key external ones) to Graphviz DOT/PNG.

Run while demo.launch.py is up:  python3 src/pursuit_eval/scripts/node_graph.py docs/figures/node_graph
(rqt_graph equivalent, but scriptable and filtered to keep the report figure readable)
"""
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node

OURS = {'camera_detector', 'lidar_detector', 'thermal_detector', 'target_ekf', 'security_monitor',
        'pursuit_manager', 'turret_controller', 'person_mover', 'shot_referee', 'run_logger'}
EXTERNAL = {'gz_bridge': 'Gazebo (ros_gz_bridge)', 'ekf_filter_node': 'robot_localization EKF',
            'amcl': 'AMCL', 'bt_navigator': 'Nav2 (bt_navigator,\\nplanner, controller)', 'map_server': 'map_server'}
SKIP_TOPICS = {'/parameter_events', '/rosout', '/tf_static', '/clock', '/bond', '/diagnostics'}
INTERESTING_EXT_TOPICS = {'/scan', '/camera/image', '/camera/depth_image', '/thermal/image', '/odom', '/imu',
                          '/odometry/filtered', '/map', '/navigate_to_pose', '/turret/pan_cmd', '/turret/tilt_cmd',
                          '/ground_truth/robot', '/joint_states', '/cmd_vel'}


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'node_graph'
    rclpy.init()
    n = Node('graph_dumper')
    deadline = time.time() + 8.0
    while time.time() < deadline:
        rclpy.spin_once(n, timeout_sec=0.2)
    edges = set()
    names = [nm for nm, ns in n.get_node_names_and_namespaces()]
    keep = [x for x in names if x in OURS or x in EXTERNAL or x.startswith('ekf_') and x.endswith('_only')]
    for nm in keep:
        label = EXTERNAL.get(nm, nm)
        try:
            pubs = n.get_publisher_names_and_types_by_node(nm, '/')
            subs = n.get_subscriber_names_and_types_by_node(nm, '/')
        except Exception:  # noqa: BLE001
            continue
        for t, _ in pubs:
            if t in SKIP_TOPICS or t.startswith('/security/cam'):
                continue
            if nm in EXTERNAL and t not in INTERESTING_EXT_TOPICS:
                continue
            edges.add((label, t, 'pub'))
        for t, _ in subs:
            if t in SKIP_TOPICS or t.startswith('/security/cam'):
                continue
            if nm in EXTERNAL and t not in INTERESTING_EXT_TOPICS:
                continue
            edges.add((label, t, 'sub'))
    # Nav2 action is not a topic: add it explicitly
    edges.add(('pursuit_manager', '/navigate_to_pose (action)', 'pub'))
    edges.add((EXTERNAL['bt_navigator'], '/navigate_to_pose (action)', 'sub'))
    edges.add(('Gazebo (ros_gz_bridge)', '/security/<cam>/image x4', 'pub'))
    edges.add(('security_monitor', '/security/<cam>/image x4', 'sub'))
    topics = {t for _, t, _ in edges}
    # drop topics with a single endpoint
    count = {t: sum(1 for _, tt, _ in edges if tt == t) for t in topics}
    lines = ['digraph G {', 'rankdir=LR; splines=true; nodesep=0.25; ranksep=0.5;',
             'node [fontname="Helvetica", fontsize=10];']
    for label in {e[0] for e in edges}:
        color = '#c7e9c0' if label in OURS or label.startswith('ekf_') else '#deebf7'
        lines.append(f'"{label}" [shape=box, style="rounded,filled", fillcolor="{color}"];')
    for t in topics:
        if count[t] > 1:
            lines.append(f'"{t}" [shape=ellipse, fontsize=8, color="#888888"];')
    for label, t, kind in sorted(edges):
        if count[t] < 2:
            continue
        lines.append(f'"{label}" -> "{t}";' if kind == 'pub' else f'"{t}" -> "{label}";')
    lines.append('}')
    open(out + '.dot', 'w').write('\n'.join(lines))
    subprocess.run(['dot', '-Tpng', '-Gdpi=130', out + '.dot', '-o', out + '.png'], check=False)
    print('wrote', out + '.png')


if __name__ == '__main__':
    main()
