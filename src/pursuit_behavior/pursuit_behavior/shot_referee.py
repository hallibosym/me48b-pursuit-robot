"""Simulated launcher + referee: on /turret/fire, ray-cast the shot and decide HIT / MISS.

The referee is part of the *simulation*, not of the robot: it uses the ground-truth robot pose,
the actual turret joint angles and the ground-truth person pose (advanced by the projectile
flight time). The shot ray is intersected with the person's body cylinder and with the static
walls of the map (occupancy-grid ray casting); it is a HIT if the person is reached first and
within the launcher's range.
"""
import math
import threading
import time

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
        # draw the shot in the Gazebo GUI too (no effect without a GUI)
        self.declare_parameter('gazebo_markers', True)
        self.gz = self.gz_empty = None
        try:
            from gz.msgs10.empty_pb2 import Empty as GzEmpty
            from gz.transport13 import Node as GzNode
            self.gz, self.gz_empty = GzNode(), GzEmpty
        except ImportError:
            self.get_logger().info('gz-transport python bindings not found: no shot markers in Gazebo')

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
        L = min(wall, maxr) if hit_t is None else hit_t
        start = (ox, oy, pz)
        end = (ox + ux * L, oy + uy * L, pz + math.tan(el) * L)
        self.draw_rviz(res, start, end)
        if self.get_parameter('gazebo_markers').value and self.gz is not None:
            threading.Thread(target=self.draw_gazebo, args=(res.hit, start, end), daemon=True).start()

    # ------------------------------------------------------------------ visualisation only
    def draw_rviz(self, res, start, end):
        hit = res.hit
        col = (1.0, 0.1, 0.1) if hit else (0.6, 0.6, 0.6)
        life = 15
        ray = Marker()
        ray.header = res.header
        ray.ns, ray.id, ray.type = 'shot', 0, Marker.LINE_STRIP
        ray.points = [Point(x=start[0], y=start[1], z=start[2]), Point(x=end[0], y=end[1], z=end[2])]
        ray.scale.x = 0.08
        ray.color.r, ray.color.g, ray.color.b, ray.color.a = 1.0, 0.65, 0.0, 1.0
        ray.lifetime.sec = life
        ball = Marker()
        ball.header = res.header
        ball.ns, ball.id, ball.type = 'shot', 1, Marker.SPHERE
        ball.pose.position = Point(x=end[0], y=end[1], z=end[2])
        ball.pose.orientation.w = 1.0
        ball.scale.x = ball.scale.y = ball.scale.z = 0.45
        ball.color.r, ball.color.g, ball.color.b, ball.color.a = col[0], col[1], col[2], 0.9
        ball.lifetime.sec = life
        txt = Marker()
        txt.header = res.header
        txt.ns, txt.id, txt.type = 'shot', 2, Marker.TEXT_VIEW_FACING
        txt.pose.position = Point(x=end[0], y=end[1] + 0.5, z=end[2] + 0.8)
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.5
        txt.text = ('HIT ' if hit else 'MISS ') + f'{res.range:.1f} m'
        txt.color.r, txt.color.g, txt.color.b, txt.color.a = col[0], col[1], col[2], 1.0
        txt.lifetime.sec = life
        for m in (ray, ball, txt):
            self.mk.publish(m)

    def _gz_marker(self, ns, mid, mtype, pos, size, rgb, life_s):
        from gz.msgs10.marker_pb2 import Marker as GzMarker
        m = GzMarker()
        m.ns, m.id, m.action, m.type, m.visibility = ns, mid, GzMarker.ADD_MODIFY, mtype, GzMarker.GUI
        m.lifetime.sec = int(life_s)
        m.lifetime.nsec = int((life_s % 1) * 1e9)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
        m.scale.x = m.scale.y = m.scale.z = size
        for c in (m.material.ambient, m.material.diffuse, m.material.emissive):
            c.r, c.g, c.b, c.a = rgb[0], rgb[1], rgb[2], 1.0
        # one-way service: the GUI draws it but never answers, so do not wait for a reply
        self.gz.request('/marker', m, GzMarker, self.gz_empty, 1)

    def draw_gazebo(self, hit, start, end):
        """Fly an orange ball from the muzzle to the impact point, then flash the impact (GUI only)."""
        try:
            from gz.msgs10.marker_pb2 import Marker as GzMarker
            n = 12
            dur = 0.8              # s on screen (slower than the real 8 m/s flight so it can be seen)
            for i in range(n + 1):
                f = i / n
                p = tuple(a + f * (b - a) for a, b in zip(start, end))
                self._gz_marker('shot_ball', 0, GzMarker.SPHERE, p, 0.12, (1.0, 0.55, 0.0), 0.3)
                if i % 2 == 0:     # dotted trail
                    self._gz_marker('shot_trail', i, GzMarker.SPHERE, p, 0.05, (1.0, 0.8, 0.2), 10.0)
                time.sleep(dur / n)
            # yellow flash on a hit (contrasts with the magenta suit), grey puff on a miss
            self._gz_marker('shot_impact', 0, GzMarker.SPHERE, end, 0.65 if hit else 0.3,
                            (1.0, 0.9, 0.0) if hit else (0.5, 0.5, 0.5), 5.0)
        except Exception as e:  # noqa: BLE001  (visualisation must never break the referee)
            self.get_logger().warn(f'gazebo marker failed: {e}')


def main():
    spin(ShotReferee)
