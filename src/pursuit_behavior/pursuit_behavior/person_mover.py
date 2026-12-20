"""Simulated person: walks the waypoint graph of building.yaml and teleports the Gazebo model.

Publishes the ground-truth pose on /person/ground_truth (evaluation ONLY; no pursuit node
subscribes to it except the shot referee and the logger).
"""
import math
import random

import rclpy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import Empty, String

from pursuit_perception.building import load_building, room_of


class PersonMover(Node):
    def __init__(self):
        super().__init__('person_mover')
        self.declare_parameter('world', 'office')
        self.declare_parameter('mode', 'random')          # random | scripted | static
        self.declare_parameter('seed', 1)
        self.declare_parameter('start_node', '')          # '' -> building person.start
        self.declare_parameter('speed', 0.0)              # 0 -> building person.speed
        self.declare_parameter('start_delay', 60.0)       # sim seconds fallback if no /pursuit/go
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('building', '')
        # evasive behaviour: occasional sprints faster than the robot (forces losses of contact)
        self.declare_parameter('sprints', True)
        self.declare_parameter('sprint_speed', 1.0)
        self.declare_parameter('sprint_interval', [25.0, 45.0])
        self.declare_parameter('sprint_duration', [6.0, 10.0])
        self.b = load_building(self.get_parameter('building').value)
        g = self.b['person_graph']
        self.nodes = {k: tuple(v) for k, v in g['nodes'].items()}
        self.adj = {k: [] for k in self.nodes}
        for a, c in g['edges']:
            self.adj[a].append(c)
            self.adj[c].append(a)
        self.pause_nodes = set(g['pause_nodes'])
        self.pause_range = g['pause_range']
        self.mode = self.get_parameter('mode').value
        self.rng = random.Random(int(self.get_parameter('seed').value))
        self.speed = self.get_parameter('speed').value or self.b['person']['speed']
        sn = self.get_parameter('start_node').value
        if sn:
            self.cur_node = sn
            self.x, self.y = self.nodes[sn]
        else:
            self.x, self.y = self.b['person']['start']
            self.cur_node = min(self.nodes, key=lambda k: math.dist(self.nodes[k], (self.x, self.y)))
        self.prev_node = None
        self.yaw = 0.0
        self.route_idx = 0
        if self.mode == 'scripted':
            route = g['scripted_route']
            # start the script at the scripted node closest to the start node
            self.route = route
            self.route_idx = min(range(len(route)), key=lambda i: math.dist(self.nodes[route[i]], (self.x, self.y)))
        self.target = None
        self.pause_until = None
        self.vx = self.vy = 0.0
        self.started = False
        self.t0 = None
        self.last_t = None
        self.sprint_until = -1.0
        self.next_sprint = None

        world = self.get_parameter('world').value
        self.cli = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.gt_pub = self.create_publisher(Odometry, '/person/ground_truth', 10)
        self.room_pub = self.create_publisher(String, '/person/ground_truth_room', 10)
        self.create_subscription(Empty, '/pursuit/go', self.on_go, 10)
        self.pending = None
        self.timer = self.create_timer(1.0 / self.get_parameter('rate').value, self.step)
        self.get_logger().info(f'person mode={self.mode} seed={self.get_parameter("seed").value} '
                               f'start={self.cur_node} speed={self.speed:.2f}')

    def on_go(self, _):
        if not self.started:
            self.get_logger().info('GO received: person starts walking')
        self.started = True

    def next_target(self):
        if self.mode == 'scripted':
            self.route_idx = (self.route_idx + 1) % len(self.route)
            return self.route[self.route_idx]
        options = [n for n in self.adj[self.cur_node] if n != self.prev_node] or self.adj[self.cur_node]
        # prefer entering rooms (more interesting), mild bias
        weights = [2.0 if not n.startswith('c_') else 1.0 for n in options]
        return self.rng.choices(options, weights)[0]

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return
        if self.t0 is None:
            self.t0 = now
        dt = 0.0 if self.last_t is None else max(0.0, min(now - self.last_t, 0.5))
        self.last_t = now
        if not self.started and self.mode != 'static' and now - self.t0 > self.get_parameter('start_delay').value:
            self.get_logger().info('start_delay elapsed: person starts walking')
            self.started = True

        self.vx = self.vy = 0.0
        speed = self.speed
        if self.started and self.get_parameter('sprints').value and self.mode != 'static':
            if self.next_sprint is None:
                self.next_sprint = now + self.rng.uniform(*self.get_parameter('sprint_interval').value)
            if now >= self.next_sprint:
                self.sprint_until = now + self.rng.uniform(*self.get_parameter('sprint_duration').value)
                self.next_sprint = self.sprint_until + self.rng.uniform(*self.get_parameter('sprint_interval').value)
                self.pause_until = None
                self.get_logger().info('person sprints')
            if now < self.sprint_until:
                speed = self.get_parameter('sprint_speed').value
        if self.started and self.mode != 'static':
            if self.pause_until is not None:
                if now >= self.pause_until or now < self.sprint_until:
                    self.pause_until = None
            else:
                if self.target is None:
                    self.target = self.next_target()
                tx, ty = self.nodes[self.target]
                d = math.hypot(tx - self.x, ty - self.y)
                stepd = speed * dt
                if d <= stepd:
                    self.x, self.y = tx, ty
                    self.prev_node, self.cur_node = self.cur_node, self.target
                    self.target = None
                    if self.cur_node in self.pause_nodes and now >= self.sprint_until:
                        self.pause_until = now + self.rng.uniform(*self.pause_range)
                else:
                    ux, uy = (tx - self.x) / d, (ty - self.y) / d
                    self.x += ux * stepd
                    self.y += uy * stepd
                    self.vx, self.vy = ux * speed, uy * speed
                    self.yaw = math.atan2(uy, ux)

        self.send_pose()
        od = Odometry()
        od.header.stamp = self.get_clock().now().to_msg()
        od.header.frame_id = 'map'
        od.child_frame_id = 'person'
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation.z = math.sin(self.yaw / 2)
        od.pose.pose.orientation.w = math.cos(self.yaw / 2)
        od.twist.twist.linear.x = self.vx
        od.twist.twist.linear.y = self.vy
        self.gt_pub.publish(od)
        self.room_pub.publish(String(data=room_of(self.b, self.x, self.y)))

    def send_pose(self):
        if not self.cli.service_is_ready():
            return
        if self.pending is not None and not self.pending.done():
            return
        req = SetEntityPose.Request()
        req.entity.name = 'person'
        req.entity.type = 2  # MODEL
        p = Pose()
        p.position.x, p.position.y, p.position.z = self.x, self.y, 0.0
        p.orientation.z, p.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        req.pose = p
        self.pending = self.cli.call_async(req)


def main():
    rclpy.init()
    n = PersonMover()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
