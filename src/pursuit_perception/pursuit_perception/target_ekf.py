"""Multi-sensor target EKF (constant-velocity model) in the map frame.

State x = [px, py, vx, vy]. Measurements (from the detector nodes) are range/bearing from the
sensor origin (camera, LiDAR, thermal-with-range) or bearing-only (thermal without range):
    h(x) = [ sqrt(dx^2 + dy^2), atan2(dy, dx) ],  dx = px - sx, dy = py - sy
which is non-linear, hence the EKF Jacobian update. Data association: nearest candidate by
Mahalanobis distance inside a chi-square gate. Track management: initialise from a camera or
thermal detection with range (or, in the LiDAR-only filter, from M consistent scans). Because a
LiDAR cluster carries no identity, it may only update a track that an appearance sensor
(camera/thermal) confirmed within `identity_timeout`; after a loss the track is re-acquired only
from a ranged appearance detection, at which the filter is restarted.

Sensors can be switched off with parameters (ablation); several instances run side by side
with different outputs so camera-only / LiDAR-only / thermal-only / fused can be compared on
exactly the same run.
"""
import math

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String

from pursuit_msgs.msg import Detection
from pursuit_perception.common import spin

CHI2_2D = 9.21   # 99 %, 2 dof
CHI2_1D = 6.63   # 99 %, 1 dof


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class TargetEKF(Node):
    def __init__(self):
        super().__init__('target_ekf')
        p = self.declare_parameter
        p('use_camera', True)
        p('use_lidar', True)
        p('use_thermal', True)
        p('output_topic', '/person/estimate')
        p('status_topic', '/person/track_status')
        p('q_acc', 0.6)                # process noise, white acceleration [m/s^2]
        p('visible_timeout', 1.0)      # s since last update -> still "tracking"
        p('drop_timeout', 45.0)        # s without update -> drop the track entirely
        p('vel_decay_tau', 2.0)        # s, velocity decays while coasting (no updates)
        p('identity_timeout', 4.0)     # s, LiDAR-only updates allowed this long after camera/thermal
        p('lidar_confirm', 3)          # scans needed to start a LiDAR-only track
        p('lidar_init', True)          # allow LiDAR tentative-track initialisation
        p('publish_rate', 10.0)
        p('max_speed', 2.0)            # physical limit of a walking/running person [m/s]
        p('max_pos_std', 4.0)          # drop the track when the position std exceeds this [m]
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.use = {'camera': g('use_camera'), 'lidar': g('use_lidar'), 'thermal': g('use_thermal')}
        self.x = None
        self.P = None
        self.t = None                  # filter time [s]
        self.last_update = None
        self.last_sensor = ''
        self.tentative = []            # [(x, y, count, t)]
        self.n_updates = {'camera': 0, 'lidar': 0, 'thermal': 0}
        self.pub = self.create_publisher(Odometry, g('output_topic'), 10)
        self.status_pub = self.create_publisher(String, g('status_topic'), 10)
        for s in ('camera', 'lidar', 'thermal'):
            if self.use[s]:
                self.create_subscription(Detection, f'/person/detections/{s}', self.on_detection, 20)
        self.create_timer(1.0 / g('publish_rate'), self.on_timer)
        self.get_logger().info(f'EKF sensors: {[k for k, v in self.use.items() if v]} -> {g("output_topic")}')

    # ------------------------------------------------------------------ model
    def predict(self, t):
        if self.x is None or self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0.0:
            return
        if dt > 1.0:  # long gaps are integrated in steps for numerical sanity
            n = int(math.ceil(dt / 0.5))
            for _ in range(n):
                self._predict_step(dt / n)
        else:
            self._predict_step(dt)
        self.t = t

    def _clamp_speed(self):
        v = math.hypot(self.x[2], self.x[3])
        vmax = self.get_parameter('max_speed').value
        if v > vmax:
            self.x[2:] *= vmax / v

    def _predict_step(self, dt):
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.get_parameter('q_acc').value ** 2
        G = np.array([[0.5 * dt * dt, 0], [0, 0.5 * dt * dt], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ (q * np.eye(2)) @ G.T
        # coasting: decay velocity so the prediction does not run through walls forever
        if self.last_update is not None and self.t - self.last_update > self.get_parameter('visible_timeout').value:
            k = math.exp(-dt / self.get_parameter('vel_decay_tau').value)
            self.x[2:] *= k

    @staticmethod
    def h(x, s):
        dx, dy = x[0] - s[0], x[1] - s[1]
        r = math.hypot(dx, dy)
        return np.array([r, math.atan2(dy, dx)]), dx, dy, r

    def innovation(self, z_r, z_b, s, sig_r, sig_b):
        """Return (nu, S, H, d2, bearing_only) for one candidate."""
        zh, dx, dy, r = self.h(self.x, s)
        r = max(r, 1e-3)
        Hb = np.array([[-dy / r**2, dx / r**2, 0, 0]])
        if math.isfinite(z_r):
            H = np.vstack([np.array([[dx / r, dy / r, 0, 0]]), Hb])
            nu = np.array([z_r - zh[0], wrap(z_b - zh[1])])
            R = np.diag([sig_r**2, sig_b**2])
        else:
            H = Hb
            nu = np.array([wrap(z_b - zh[1])])
            R = np.array([[sig_b**2]])
        S = H @ self.P @ H.T + R
        d2 = float(nu @ np.linalg.solve(S, nu))
        return nu, S, H, d2, not math.isfinite(z_r)

    def noise(self, sensor, rng):
        if sensor == 'camera':
            return 0.08 + 0.06 * rng, math.radians(1.5)     # heavy tails: partial occlusion -> depth of background
        if sensor == 'lidar':
            return 0.06, math.radians(1.5)
        return 0.25 * rng if math.isfinite(rng) else float('nan'), math.radians(2.0)  # thermal: coarse size-based range

    def init_track(self, x, y, t, sensor):
        self.x = np.array([x, y, 0.0, 0.0])
        self.P = np.diag([0.3**2, 0.3**2, 0.8**2, 0.8**2])
        self.t = t
        self.last_update = t
        self.last_identity = t if sensor != 'lidar' else -1e9
        self.last_sensor = sensor
        self.tentative = []
        self.get_logger().info(f'track initialised from {sensor} at ({x:.2f}, {y:.2f})')

    # ------------------------------------------------------------------ callbacks
    def on_detection(self, d: Detection):
        if not self.use.get(d.sensor, False):
            return
        t = Time.from_msg(d.header.stamp).nanoseconds * 1e-9
        s = (d.origin.x, d.origin.y)
        if self.x is not None and self.last_update is not None and \
                t - self.last_update > self.get_parameter('drop_timeout').value:
            self.get_logger().info('track dropped (no updates)')
            self.x = None
        if self.x is not None and math.sqrt(max(self.P[0, 0], self.P[1, 1])) > self.get_parameter('max_pos_std').value:
            self.get_logger().info('track dropped (uncertainty too large)')
            self.x = None
        if self.x is None:
            self.try_init(d, t, s)
            return
        if t < self.t - 0.3:       # too old relative to filter time: ignore
            return
        self.predict(max(t, self.t))
        appearance = self.use['camera'] or self.use['thermal']
        if d.sensor == 'lidar' and appearance and \
                t - self.last_identity > self.get_parameter('identity_timeout').value:
            # LiDAR alone cannot tell the person from a chair edge: without a recent camera/thermal
            # confirmation it may not keep the track alive (otherwise it locks onto map ghosts).
            return
        if t - self.last_update > self.get_parameter('visible_timeout').value:
            # Re-acquisition after a loss: the coasted state (esp. its velocity) is stale. A bearing-only
            # update would only fix the angle and then claim "tracking" with a wrong range, so we
            # re-acquire only from a ranged appearance detection and restart the filter at it.
            if d.sensor in ('camera', 'thermal'):
                self.try_init(d, t, s)
            elif not appearance:        # LiDAR-only ablation filter: gated update as before
                pass
            else:
                return
            if d.sensor != 'lidar':
                return
        best = None
        for zr, zb in zip(d.ranges, d.bearings):
            sig_r, sig_b = self.noise(d.sensor, zr)
            nu, S, H, d2, bonly = self.innovation(zr, zb, s, sig_r, sig_b)
            gate = CHI2_1D if bonly else CHI2_2D
            if d2 < gate and (best is None or d2 < best[3]):
                best = (nu, S, H, d2)
        if best is None:
            # the person is seen somewhere else than a track that only LiDAR has confirmed lately: re-initialise
            if d.sensor in ('camera', 'thermal') and t - self.last_identity > 1.5:
                self.try_init(d, t, s)
            return
        nu, S, H, _ = best
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ nu
        R = S - H @ self.P @ H.T
        IKH = np.eye(4) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T          # Joseph form (numerically stable)
        self.P = 0.5 * (self.P + self.P.T)
        self._clamp_speed()
        self.last_update = t
        if d.sensor != 'lidar':
            self.last_identity = t
        self.last_sensor = d.sensor
        self.n_updates[d.sensor] += 1

    def try_init(self, d, t, s):
        cands = [(zr, zb) for zr, zb in zip(d.ranges, d.bearings) if math.isfinite(zr)]
        if not cands:
            return
        zr, zb = cands[0]   # detectors sort by score / size
        x, y = s[0] + zr * math.cos(zb), s[1] + zr * math.sin(zb)
        if d.sensor in ('camera', 'thermal'):
            self.init_track(x, y, t, d.sensor)
            return
        # A LiDAR cluster has no identity: start tracks from it only if no appearance sensor is available
        # (the LiDAR-only ablation filter); otherwise the camera/thermal must confirm who it is.
        if not self.get_parameter('lidar_init').value or self.use['camera'] or self.use['thermal']:
            return
        # LiDAR: M-of-N confirmation of a candidate that stays roughly in place / moves slowly
        new = []
        confirmed = None
        for zr, zb in cands:
            cx, cy = s[0] + zr * math.cos(zb), s[1] + zr * math.sin(zb)
            match = None
            for (tx, ty, n, tt) in self.tentative:
                if math.hypot(cx - tx, cy - ty) < 0.5 and t - tt < 1.0:
                    match = n
            cnt = (match or 0) + 1
            new.append((cx, cy, cnt, t))
            if cnt >= self.get_parameter('lidar_confirm').value:
                confirmed = (cx, cy)
        self.tentative = new
        if confirmed:
            self.init_track(*confirmed, t, 'lidar')

    def status(self, now):
        if self.x is None:
            return 'none'
        if now - self.last_update <= self.get_parameter('visible_timeout').value:
            return 'tracking'
        return 'lost'

    def on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        st = self.status(now)
        self.status_pub.publish(String(data=st))
        if self.x is None:
            return
        # publish a propagated COPY so late measurements can still be fused at their own stamp
        saved = (self.x.copy(), self.P.copy(), self.t)
        self.predict(max(now, self.t))
        xp, Pp = self.x, self.P
        self.x, self.P, self.t = saved
        self._publish(xp, Pp, st)

    def _publish(self, x, P, st):
        od = Odometry()
        od.header.stamp = self.get_clock().now().to_msg()
        od.header.frame_id = 'map'
        od.child_frame_id = f'person/{st}/{self.last_sensor}'
        od.pose.pose.position.x = float(x[0])
        od.pose.pose.position.y = float(x[1])
        yaw = math.atan2(x[3], x[2])
        od.pose.pose.orientation.z = math.sin(yaw / 2)
        od.pose.pose.orientation.w = math.cos(yaw / 2)
        cov = np.zeros((6, 6))
        cov[:2, :2] = P[:2, :2]
        od.pose.covariance = cov.flatten().tolist()
        od.twist.twist.linear.x = float(x[2])
        od.twist.twist.linear.y = float(x[3])
        tcov = np.zeros((6, 6))
        tcov[:2, :2] = P[2:, 2:]
        od.twist.covariance = tcov.flatten().tolist()
        self.pub.publish(od)


def main():
    spin(TargetEKF)
