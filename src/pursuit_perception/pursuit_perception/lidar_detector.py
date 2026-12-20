"""2D LiDAR person candidates: range-jump segmentation -> clusters of person-like width that do NOT
coincide with the static map (walls / furniture) -> range/bearing in the map frame."""
import math

import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from pursuit_msgs.msg import Detection
from pursuit_perception.building import GridMap
from pursuit_perception.common import PoseHistory, spin


class LidarDetector(Node):
    def __init__(self):
        super().__init__('lidar_detector')
        self.declare_parameter('min_width', 0.15)
        self.declare_parameter('max_width', 0.75)
        self.declare_parameter('min_points', 3)
        self.declare_parameter('max_range', 8.0)
        self.declare_parameter('jump', 0.15)
        self.declare_parameter('static_radius', 0.12)
        self.declare_parameter('static_fraction', 0.3)
        self.declare_parameter('person_radius', 0.2)
        self.declare_parameter('time_offset', 0.0)  # s, measured sensor->pose latency
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self, spin_thread=True)
        self.poses = PoseHistory(self, self.tf)
        self.grid = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 1)
        self.pub = self.create_publisher(Detection, '/person/detections/lidar', 10)
        self.mk = self.create_publisher(MarkerArray, '/person/lidar_candidates', 2)

    def on_map(self, msg):
        self.grid = GridMap(msg)
        self.get_logger().info(f'map received {self.grid.w}x{self.grid.h} @ {self.grid.res} m')

    def on_scan(self, scan):
        if self.grid is None:
            return
        t_meas = Time.from_msg(scan.header.stamp).nanoseconds * 1e-9 + self.get_parameter('time_offset').value
        pose = self.poses.pose_at(t_meas, (-0.064, 0.0, 0.0))
        if pose is None:
            return
        sx, sy, syaw = pose
        r = np.asarray(scan.ranges, dtype=np.float64)
        a = scan.angle_min + np.arange(r.size) * scan.angle_increment
        valid = np.isfinite(r) & (r > scan.range_min) & (r < self.get_parameter('max_range').value)
        jump = self.get_parameter('jump').value
        clusters, cur = [], []
        for i in range(r.size):
            if not valid[i]:
                if cur:
                    clusters.append(cur)
                cur = []
                continue
            if cur and abs(r[i] - r[cur[-1]]) > jump + 0.03 * r[i]:
                clusters.append(cur)
                cur = []
            cur.append(i)
        if cur:
            clusters.append(cur)
        # wrap-around merge (scan covers 360 deg)
        if len(clusters) > 1 and clusters[0][0] == 0 and clusters[-1][-1] == r.size - 1 \
                and abs(r[0] - r[-1]) < jump:
            clusters[0] = clusters.pop() + clusters[0]

        det = Detection()
        det.header.stamp = scan.header.stamp
        det.header.frame_id = 'map'
        det.sensor = 'lidar'
        det.origin.x, det.origin.y = sx, sy
        markers = MarkerArray()
        markers.markers.append(Marker(action=Marker.DELETEALL))
        rad = self.get_parameter('person_radius').value
        for c in clusters:
            if len(c) < self.get_parameter('min_points').value:
                continue
            ang = syaw + a[c]
            px, py = sx + r[c] * np.cos(ang), sy + r[c] * np.sin(ang)
            width = math.hypot(px[-1] - px[0], py[-1] - py[0])
            if not (self.get_parameter('min_width').value <= width <= self.get_parameter('max_width').value):
                continue
            sr = self.get_parameter('static_radius').value
            static = sum(self.grid.occupied(x, y, sr) for x, y in zip(px, py)) / len(c)
            if static > self.get_parameter('static_fraction').value:
                continue
            mx, my = float(px.mean()), float(py.mean())
            rng = math.hypot(mx - sx, my - sy)
            brg = math.atan2(my - sy, mx - sx)
            rng += 0.7 * rad                     # visible arc centroid -> body centre
            det.ranges.append(rng)
            det.bearings.append(brg)
            det.scores.append(max(0.1, 1.0 - abs(width - 2 * rad) / (2 * rad)))
            m = Marker()
            m.header = det.header
            m.ns, m.id, m.type = 'lidar', len(markers.markers), Marker.CYLINDER
            m.pose.position.x = sx + rng * math.cos(brg)
            m.pose.position.y = sy + rng * math.sin(brg)
            m.pose.position.z = 0.25
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2 * rad
            m.scale.z = 0.5
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.6, 1.0, 0.7
            markers.markers.append(m)
        self.pub.publish(det)
        self.mk.publish(markers)


def main():
    spin(LidarDetector)
