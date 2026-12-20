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


def lookup_pose2d(tf_buffer, target, source, stamp, logger=None, timeout=0.15):
    """(x, y, yaw) of `source` frame in `target` frame at `stamp`; falls back to latest."""
    for t in (Time.from_msg(stamp), Time()):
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
