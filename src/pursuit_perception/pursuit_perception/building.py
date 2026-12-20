"""Shared helpers: building description (rooms, cameras) and occupancy-grid ray casting."""
import math
import os

import numpy as np
import yaml


def load_building(path=''):
    if not path:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('pursuit_description'), 'config', 'building.yaml')
    with open(path) as f:
        return yaml.safe_load(f)


def room_of(building, x, y):
    """Return the room name containing (x, y). Rooms are checked smallest-first."""
    best, best_area = '', float('inf')
    for name, (x0, y0, x1, y1) in building['rooms'].items():
        if x0 <= x <= x1 and y0 <= y <= y1:
            area = (x1 - x0) * (y1 - y0)
            if area < best_area:
                best, best_area = name, area
    return best


def room_center(building, name):
    x0, y0, x1, y1 = building['rooms'][name]
    return 0.5 * (x0 + x1), 0.5 * (y0 + y1)


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GridMap:
    """Thin wrapper over nav_msgs/OccupancyGrid for occupancy lookups and ray casting."""

    def __init__(self, msg, occ_thresh=50):
        self.res = msg.info.resolution
        self.ox = msg.info.origin.position.x
        self.oy = msg.info.origin.position.y
        self.w = msg.info.width
        self.h = msg.info.height
        data = np.asarray(msg.data, dtype=np.int16).reshape(self.h, self.w)
        self.occ = data >= occ_thresh
        self.unknown = data < 0

    def to_cell(self, x, y):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def inside(self, i, j):
        return 0 <= i < self.w and 0 <= j < self.h

    def occupied(self, x, y, radius=0.0):
        i, j = self.to_cell(x, y)
        r = int(math.ceil(radius / self.res))
        i0, i1 = max(i - r, 0), min(i + r + 1, self.w)
        j0, j1 = max(j - r, 0), min(j + r + 1, self.h)
        if i0 >= i1 or j0 >= j1:
            return True
        return bool(self.occ[j0:j1, i0:i1].any())

    def static(self, x, y, radius=0.0):
        """Occupied OR unknown (e.g. the unseen interior of furniture) near (x, y)."""
        i, j = self.to_cell(x, y)
        r = int(math.ceil(radius / self.res))
        i0, i1, j0, j1 = max(i - r, 0), min(i + r + 1, self.w), max(j - r, 0), min(j + r + 1, self.h)
        if i0 >= i1 or j0 >= j1:
            return True
        return bool(self.occ[j0:j1, i0:i1].any() or self.unknown[j0:j1, i0:i1].any())

    def free_space_dist(self, x0, y0, x1, y1, step=None):
        """Distance along the segment until the first occupied cell (inf if clear)."""
        step = step or self.res * 0.5
        L = math.hypot(x1 - x0, y1 - y0)
        n = max(int(L / step), 1)
        for k in range(1, n + 1):
            t = k / n
            x, y = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
            i, j = self.to_cell(x, y)
            if not self.inside(i, j) or self.occ[j, i]:
                return t * L
        return float('inf')

    def line_of_sight(self, x0, y0, x1, y1, margin=0.0):
        L = math.hypot(x1 - x0, y1 - y0)
        return self.free_space_dist(x0, y0, x1, y1) >= L - margin

    def nearest_free(self, x, y, clearance=0.35, max_r=2.0):
        """Closest point to (x, y) that is at least `clearance` away from obstacles."""
        if not self.occupied(x, y, clearance):
            return x, y
        r = self.res
        while r <= max_r:
            for k in range(16):
                a = 2 * math.pi * k / 16
                px, py = x + r * math.cos(a), y + r * math.sin(a)
                if not self.occupied(px, py, clearance):
                    return px, py
            r += self.res * 2
        return x, y
