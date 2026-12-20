"""Small shared utilities for the detector nodes."""
import math

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.time import Time

from pursuit_perception.building import yaw_from_quat


def magenta_mask(bgr, s_min=110, v_min=60):
    """Binary mask of the person's bright magenta suit (OpenCV hue ~150)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (135, s_min, v_min), (170, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return mask


def blobs(mask, min_area):
    """Connected components larger than min_area -> list of (area, x, y, w, h, cx, cy)."""
    n, _, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    out = []
    for i in range(1, n):
        x, y, w, h, a = stats[i]
        if a >= min_area:
            out.append((int(a), int(x), int(y), int(w), int(h), float(cents[i][0]), float(cents[i][1])))
    out.sort(reverse=True)
    return out


def lookup_pose2d(tf_buffer, target, source, stamp, logger=None, timeout=0.15, offset=0.0):
    """(x, y, yaw) of `source` frame in `target` frame at `stamp - offset`; falls back to latest.

    `offset` compensates the measured latency between a sensor's timestamp and the robot pose its
    data was actually captured at (identified per sensor with the in-place rotation test)."""
    t_query = Time(nanoseconds=Time.from_msg(stamp).nanoseconds - int(offset * 1e9))
    for t in (t_query, Time()):
        try:
            tr = tf_buffer.lookup_transform(target, source, t, timeout=Duration(seconds=timeout))
            q = tr.transform.rotation
            return tr.transform.translation.x, tr.transform.translation.y, yaw_from_quat(q)
        except Exception as e:  # noqa: BLE001
            err = e
    if logger is not None:
        logger.warn(f'TF {target}<-{source} unavailable: {err}', throttle_duration_sec=5.0)
    return None


def focal_from_hfov(width, hfov):
    return 0.5 * width / math.tan(0.5 * hfov)


def spin(node_cls):
    rclpy.init()
    n = node_cls()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


class PoseHistory:
    """Robot pose in the map frame at arbitrary (recent) timestamps.

    Python TF lookups at exact sensor stamps proved unreliable here (extrapolation errors, then a stale
    'latest' transform -> >10 deg heading errors while turning). Instead we keep a short history of
    /odometry/filtered (odom frame, 30 Hz, time-stamped), interpolate it at the sensor stamp, and
    compose with the slowly varying map->odom correction from AMCL (latest TF, refreshed at 10 Hz).
    """

    def __init__(self, node, tf_buffer, horizon=5.0):
        from collections import deque
        from nav_msgs.msg import Odometry
        self.node = node
        self.tf = tf_buffer
        self.hist = deque()
        self.horizon = horizon
        self.max_extrapolation = 0.12  # s
        self.map_odom = None  # (x, y, yaw)
        node.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 50)
        node.create_timer(0.1, self._refresh_map_odom)

    def _on_odom(self, m):
        t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        p = m.pose.pose
        self.hist.append((t, p.position.x, p.position.y, yaw_from_quat(p.orientation),
                          m.twist.twist.linear.x, m.twist.twist.angular.z))
        while self.hist and t - self.hist[0][0] > self.horizon:
            self.hist.popleft()

    def _refresh_map_odom(self):
        try:
            tr = self.tf.lookup_transform('map', 'odom', Time())
            self.map_odom = (tr.transform.translation.x, tr.transform.translation.y,
                             yaw_from_quat(tr.transform.rotation))
        except Exception:  # noqa: BLE001
            pass

    def odom_pose(self, t):
        h = self.hist
        if not h:
            return None
        if t >= h[-1][0]:
            # Odometry lags the sensor: extrapolate briefly with the last twist, but refuse to guess
            # further (under heavy CPU load a stale pose gave tens of degrees of bearing error).
            t0, x, y, th, v, w = h[-1]
            dt = t - t0
            if dt > self.max_extrapolation:
                return None
            return x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, th + w * dt
        if t < h[0][0]:
            return None
        lo, hi = 0, len(h) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if h[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        a, b = h[lo], h[hi]
        s = (t - a[0]) / max(b[0] - a[0], 1e-9)
        dth = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        return a[1] + s * (b[1] - a[1]), a[2] + s * (b[2] - a[2]), a[3] + s * dth

    def pose_at(self, stamp, offset=(0.0, 0.0, 0.0)):
        """Map-frame (x, y, yaw) of a frame rigidly mounted at `offset` (x, y, yaw) in base_footprint."""
        if self.map_odom is None:
            return None
        t = stamp if isinstance(stamp, float) else Time.from_msg(stamp).nanoseconds * 1e-9
        op = self.odom_pose(t)
        if op is None:
            return None
        ox, oy, oth = op
        dx, dy, dth = offset
        bx = ox + dx * math.cos(oth) - dy * math.sin(oth)
        by = oy + dx * math.sin(oth) + dy * math.cos(oth)
        mx, my, mth = self.map_odom
        return (mx + bx * math.cos(mth) - by * math.sin(mth),
                my + bx * math.sin(mth) + by * math.cos(mth),
                math.atan2(math.sin(mth + oth + dth), math.cos(mth + oth + dth)))

    def now_pose(self, offset=(0.0, 0.0, 0.0)):
        t = self.node.get_clock().now().nanoseconds * 1e-9
        return self.pose_at(t, offset)
