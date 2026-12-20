"""Simulated launcher + referee: on /turret/fire, ray-cast the shot and decide HIT / MISS.

The referee is part of the *simulation*, not of the robot: it uses the ground-truth robot pose,
the actual turret joint angles and the ground-truth person pose (advanced by the projectile
flight time). The shot ray is intersected with the person's body cylinder and with the static
walls of the map (occupancy-grid ray casting); it is a HIT if the person is reached first and
within the launcher's range.
"""
import math

from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

from pursuit_msgs.msg import ShotResult
from pursuit_perception.building import GridMap, load_building, yaw_from_quat
from pursuit_perception.common import spin


class ShotReferee(Node):
    def __init__(self):
        super().__init__('shot_referee')
        self.declare_parameter('max_range', 4.0)
        self.declare_parameter('projectile_speed', 8.0)
        self.declare_parameter('pivot', [-0.064, 0.0, 0.26])   # turret tilt axis in base frame
        b = load_building()
        self.r_person = b['person']['radius'] + 0.02
        self.h_person = b['person']['height']
        self.robot = None
        self.person = None
        self.joints = {}
        self.grid = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'grid', GridMap(m)), qos)
        self.create_subscription(Odometry, '/ground_truth/robot', lambda m: setattr(self, 'robot', m), 10)
        self.create_subscription(Odometry, '/person/ground_truth', lambda m: setattr(self, 'person', m), 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_subscription(Empty, '/turret/fire', self.on_fire, 10)
        self.pub = self.create_publisher(ShotResult, '/turret/shot_result', 10)
        self.mk = self.create_publisher(Marker, '/turret/shot_marker', 10)

    def on_js(self, m):
        for n, p in zip(m.name, m.position):
            self.joints[n] = p

    def on_fire(self, _):
        res = ShotResult()
        res.header.stamp = self.get_clock().now().to_msg()
        res.header.frame_id = 'map'
        if self.robot is None or self.person is None or self.grid is None:
            res.hit, res.reason = False, 'no ground truth yet'
            self.pub.publish(res)
            return
        rp = self.robot.pose.pose
        ryaw = yaw_from_quat(rp.orientation)
        px_b, py_b, pz = self.get_parameter('pivot').value
        ox = rp.position.x + px_b * math.cos(ryaw) - py_b * math.sin(ryaw)
        oy = rp.position.y + px_b * math.sin(ryaw) + py_b * math.cos(ryaw)
        az = ryaw + self.joints.get('turret_pan_joint', 0.0)
        el = -self.joints.get('turret_tilt_joint', 0.0)
        ux, uy = math.cos(az), math.sin(az)
        # person after flight time
        pp, pv = self.person.pose.pose.position, self.person.twist.twist.linear
        d0 = math.hypot(pp.x - ox, pp.y - oy)
        tof = d0 / self.get_parameter('projectile_speed').value
        cx, cy = pp.x + pv.x * tof, pp.y + pv.y * tof
        res.range = math.hypot(cx - ox, cy - oy)
        # closest approach of the 2D ray to the person axis
        wx, wy = cx - ox, cy - oy
        t_ca = wx * ux + wy * uy
        miss = abs(wx * uy - wy * ux) if t_ca > 0 else math.hypot(wx, wy)
        res.miss_distance = miss
        maxr = self.get_parameter('max_range').value
        wall = self.grid.free_space_dist(ox, oy, ox + ux * maxr, oy + uy * maxr)
        hit_t = None
        if t_ca > 0 and miss <= self.r_person:
            hit_t = t_ca - math.sqrt(self.r_person**2 - miss**2)
        if hit_t is None:
            res.hit, res.reason = False, f'ray misses body by {miss - self.r_person:.2f} m'
        else:
            z = pz + math.tan(el) * hit_t
            if hit_t < 0.1:
                res.hit, res.reason = False, 'muzzle inside/at the body (person too close)'
            elif hit_t > maxr:
                res.hit, res.reason = False, f'out of range ({hit_t:.2f} m)'
            elif hit_t > wall:
                res.hit, res.reason = False, f'blocked by wall at {wall:.2f} m'
            elif not 0.0 <= z <= self.h_person:
                res.hit, res.reason = False, f'height miss z={z:.2f} m'
            else:
                res.hit, res.reason = True, f'hit at {hit_t:.2f} m, z={z:.2f} m'
        self.pub.publish(res)
        self.get_logger().info(f'SHOT {"HIT" if res.hit else "MISS"}: {res.reason}')
        m = Marker()
        m.header = res.header
        m.ns, m.id, m.type = 'shot', 0, Marker.LINE_STRIP
        L = min(wall, maxr) if hit_t is None else hit_t
        m.points = [Point(x=ox, y=oy, z=pz), Point(x=ox + ux * L, y=oy + uy * L, z=pz + math.tan(el) * L)]
        m.scale.x = 0.04
        m.color.a = 1.0
        m.color.g = 1.0 if res.hit else 0.0
        m.color.r = 0.0 if res.hit else 1.0
        m.color.b = 1.0
        m.lifetime.sec = 3
        self.mk.publish(m)


def main():
    spin(ShotReferee)
