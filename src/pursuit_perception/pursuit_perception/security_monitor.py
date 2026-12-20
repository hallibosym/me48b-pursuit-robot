"""Building security-camera monitor.

For each fixed camera (pose + FOV from building.yaml) run the same colour detector, back-project the
lowest blob pixel (the feet) through the pinhole model onto the floor plane z = 0 and report the
room containing that point (plus the point itself) on /security/reports.
"""
import math

import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from pursuit_msgs.msg import SecurityReport
from pursuit_perception.building import load_building, room_of
from pursuit_perception.common import blobs, focal_from_hfov, magenta_mask, spin


def rot_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


class SecurityMonitor(Node):
    def __init__(self):
        super().__init__('security_monitor')
        self.declare_parameter('building', '')
        self.declare_parameter('min_area', 12)
        self.declare_parameter('enabled', True)
        self.b = load_building(self.get_parameter('building').value)
        self.br = CvBridge()
        self.pub = self.create_publisher(SecurityReport, '/security/reports', 10)
        self.cams = {}
        for c in self.b['security_cameras']:
            x, y, z, R, P, Y = c['pose']
            self.cams[c['name']] = dict(pos=np.array([x, y, z]), R=rot_rpy(R, P, Y), hfov=c['hfov'])
            self.create_subscription(Image, f'/security/{c["name"]}/image',
                                     lambda m, n=c['name']: self.on_image(n, m), 2)
        self.get_logger().info(f'monitoring {len(self.cams)} security cameras')

    def on_image(self, name, msg):
        if not self.get_parameter('enabled').value:
            return
        cam = self.cams[name]
        img = self.br.imgmsg_to_cv2(msg, 'bgr8')
        h, w = img.shape[:2]
        f = focal_from_hfov(w, cam['hfov'])
        found = blobs(magenta_mask(img), self.get_parameter('min_area').value)
        if not found:
            return
        area, bx, by, bw, bh, ucx, vcy = found[0]
        clipped = by + bh >= h - 1
        # feet pixel -> floor plane z=0; if the feet are clipped use the blob centre at body mid-height
        u, v, zp = (ucx, by + bh - 1, 0.0) if not clipped else (ucx, vcy, 0.8)
        d_cam = np.array([1.0, -(u - 0.5 * w) / f, -(v - 0.5 * h) / f])
        d = cam['R'] @ d_cam
        if d[2] >= -1e-3:
            return
        t = (zp - cam['pos'][2]) / d[2]
        if t <= 0 or t > 25:
            return
        p = cam['pos'] + t * d
        room = room_of(self.b, p[0], p[1])
        if not room:
            return
        rep = SecurityReport()
        rep.header.stamp = msg.header.stamp
        rep.header.frame_id = 'map'
        rep.camera = name
        rep.room = room
        rep.position.x, rep.position.y = float(p[0]), float(p[1])
        rep.score = min(1.0, area / 300.0)
        self.pub.publish(rep)


def main():
    spin(SecurityMonitor)
