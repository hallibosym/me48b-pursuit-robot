"""RGB-D person detector: HSV colour segmentation + depth -> range/bearing in the map frame."""
import math

import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener

from pursuit_msgs.msg import Detection
from pursuit_perception.common import PoseHistory, blobs, focal_from_hfov, magenta_mask, spin


class CameraDetector(Node):
    def __init__(self):
        super().__init__('camera_detector')
        self.declare_parameter('hfov', 1.2)
        self.declare_parameter('min_area', 25)
        self.declare_parameter('person_radius', 0.2)
        self.declare_parameter('max_range', 9.0)
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('publish_debug', True)
        self.br = CvBridge()
        self.declare_parameter('time_offset', 0.0)  # s, measured sensor->pose latency
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self, spin_thread=True)
        self.poses = PoseHistory(self, self.tf)
        from collections import deque
        self.pending = None  # RGB frame waiting for its depth frame
        self.depths = deque(maxlen=10)  # (stamp, depth image): pair RGB with the depth of the SAME instant
        self.pub = self.create_publisher(Detection, '/person/detections/camera', 10)
        self.dbg = self.create_publisher(Image, '/camera/person_debug', 2)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, 5)
        self.create_subscription(Image, '/camera/image', self.on_image, 1)

    def on_depth(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.depths.append((t, self.br.imgmsg_to_cv2(msg, '32FC1')))
        if self.pending is not None and abs(Time.from_msg(self.pending.header.stamp).nanoseconds * 1e-9 - t) <= 0.04:
            img, self.pending = self.pending, None
            self.on_image(img)

    def depth_at(self, t, tol=0.04):
        best = min(self.depths, key=lambda d: abs(d[0] - t), default=None)
        return best[1] if best is not None and abs(best[0] - t) <= tol else None

    def on_image(self, msg):
        if self.depth_at(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9) is None:
            self.pending = msg          # depth of this instant not here yet
            return
        t_meas = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 + self.get_parameter('time_offset').value
        pose = self.poses.pose_at(t_meas, (0.073, 0.0, 0.0))
        if pose is None:
            return
        sx, sy, syaw = pose
        img = self.br.imgmsg_to_cv2(msg, 'bgr8')
        h, w = img.shape[:2]
        f = focal_from_hfov(w, self.get_parameter('hfov').value)
        cx = 0.5 * w
        mask = magenta_mask(img)
        det = Detection()
        det.header.stamp = msg.header.stamp
        det.header.frame_id = 'map'
        det.sensor = 'camera'
        det.origin.x, det.origin.y = sx, sy
        found = blobs(mask, self.get_parameter('min_area').value)
        depth = self.depth_at(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9)
        for (area, bx, by, bw, bh, ucx, vcy) in found[:3]:
            b_local = -math.atan((ucx - cx) / f)
            rng = float('nan')
            if depth is not None and depth.shape[:2] == mask.shape:
                d = depth[by:by + bh, bx:bx + bw][mask[by:by + bh, bx:bx + bw] > 0]
                d = d[np.isfinite(d) & (d > 0.05)]
                if d.size > 5:
                    dz = float(np.median(d))                      # planar depth to the surface
                    rng = dz / math.cos(b_local) + self.get_parameter('person_radius').value
            if not math.isfinite(rng) or rng > self.get_parameter('max_range').value:
                continue
            det.ranges.append(rng)
            det.bearings.append(syaw + b_local)
            det.scores.append(min(1.0, area / 400.0))
            if self.get_parameter('publish_debug').value:
                cv2.rectangle(img, (bx, by), (bx + bw, by + bh), (0, 255, 0), 2)
                cv2.putText(img, f'{rng:.2f}m', (bx, max(by - 3, 10)), 0, 0.4, (0, 255, 0), 1)
        self.pub.publish(det)
        if self.get_parameter('publish_debug').value and self.dbg.get_subscription_count() > 0:
            self.dbg.publish(self.br.cv2_to_imgmsg(img, 'bgr8'))


def main():
    spin(CameraDetector)
