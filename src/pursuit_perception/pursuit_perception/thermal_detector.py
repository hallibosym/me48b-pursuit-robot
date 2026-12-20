"""Thermal person detector: heat-signature segmentation (T > threshold) -> bearing (+ coarse range).

Gazebo's thermal camera (L16) encodes temperature as T[K] / resolution (resolution = 0.01 K).
Range is estimated from the silhouette's vertical extent with a pinhole model and the known
person height / camera height; it is coarse and is given a large variance in the EKF.
"""
import math

import numpy as np
import cv2
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener

from pursuit_msgs.msg import Detection
from pursuit_perception.common import PoseHistory, blobs, focal_from_hfov, spin


class ThermalDetector(Node):
    def __init__(self):
        super().__init__('thermal_detector')
        self.declare_parameter('hfov', 1.2)
        self.declare_parameter('resolution', 0.01)
        self.declare_parameter('threshold_k', 303.0)
        self.declare_parameter('min_area', 12)
        self.declare_parameter('person_height', 1.75)
        self.declare_parameter('camera_height', 0.155)   # sensor 0.145 m above base_footprint + 0.01 m ride height
        self.declare_parameter('person_radius', 0.2)
        self.declare_parameter('camera_frame', 'camera_link')
        self.br = CvBridge()
        self.declare_parameter('time_offset', 0.0)  # s, measured sensor->pose latency
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self, spin_thread=True)
        self.poses = PoseHistory(self, self.tf)
        self.pub = self.create_publisher(Detection, '/person/detections/thermal', 10)
        self.dbg = self.create_publisher(Image, '/thermal/person_debug', 2)
        self.create_subscription(Image, '/thermal/image', self.on_image, 1)

    def on_image(self, msg):
        t_meas = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 + self.get_parameter('time_offset').value
        pose = self.poses.pose_at(t_meas, (0.073, 0.03, 0.0))
        if pose is None:
            return
        sx, sy, syaw = pose
        raw = self.br.imgmsg_to_cv2(msg, 'passthrough').astype(np.float32)
        temp = raw * self.get_parameter('resolution').value
        h, w = temp.shape[:2]
        f = focal_from_hfov(w, self.get_parameter('hfov').value)
        cx, cy = 0.5 * w, 0.5 * h
        mask = (temp > self.get_parameter('threshold_k').value).astype(np.uint8) * 255
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
        det = Detection()
        det.header.stamp = msg.header.stamp
        det.header.frame_id = 'map'
        det.sensor = 'thermal'
        det.origin.x, det.origin.y = sx, sy
        H, hc = self.get_parameter('person_height').value, self.get_parameter('camera_height').value
        for (area, bx, by, bw, bh, ucx, vcy) in blobs(mask, self.get_parameter('min_area').value)[:3]:
            b_local = -math.atan((ucx - cx) / f)
            v_top, v_bot = by, by + bh - 1
            rng = float('nan')
            if v_top > 0 and v_bot < h - 1:
                rng = f * H / max(v_bot - v_top + 1, 1)          # full silhouette visible
            elif v_bot < h - 1 and v_bot - cy > 2:
                # feet visible, head clipped: the lowest hot pixel is the FRONT edge of the body at the
                # floor, so add the body radius to get the distance to the body axis
                rng = f * hc / (v_bot - cy) + self.get_parameter('person_radius').value
            if math.isfinite(rng):
                rng = rng / math.cos(b_local)
            det.ranges.append(rng)
            det.bearings.append(syaw + b_local)
            det.scores.append(min(1.0, area / 150.0))
        self.pub.publish(det)
        if self.dbg.get_subscription_count() > 0:
            vis = cv2.cvtColor(cv2.normalize(temp, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8), cv2.COLOR_GRAY2BGR)
            vis = cv2.applyColorMap(vis, cv2.COLORMAP_INFERNO)
            self.dbg.publish(self.br.cv2_to_imgmsg(vis, 'bgr8'))


def main():
    spin(ThermalDetector)
