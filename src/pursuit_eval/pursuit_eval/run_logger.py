"""Per-run logger for KPI evaluation (writes CSV/JSONL into out_dir).

tracking.csv  10 Hz: ground truth, robot pose, pursuit state, every estimator's estimate + status
events.jsonl  pursuit state transitions, shots, mission end (from /pursuit/events)
security.csv  every security-camera report with the ground truth at that time
detections.csv every robot-sensor detection (map frame) with the ground truth of robot and person
A file DONE is written when the mission ends or `duration` (s after GO) elapses.
"""
import csv
import json
import math
import os

from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String

from rclpy.time import Time

from pursuit_msgs.msg import Detection, SecurityReport
from pursuit_perception.building import yaw_from_quat
from pursuit_perception.common import spin

ESTIMATORS = {
    'fused': ('/person/estimate', '/person/track_status'),
    'camera': ('/eval/camera/estimate', '/eval/camera/status'),
    'lidar': ('/eval/lidar/estimate', '/eval/lidar/status'),
    'thermal': ('/eval/thermal/estimate', '/eval/thermal/status'),
}


class RunLogger(Node):
    def __init__(self):
        super().__init__('run_logger')
        self.declare_parameter('out_dir', '/tmp/pursuit_run')
        self.declare_parameter('duration', 300.0)
        self.declare_parameter('linger', 3.0)
        self.out = self.get_parameter('out_dir').value
        os.makedirs(self.out, exist_ok=True)
        self.gt = self.robot = None
        self.gt_room = ''
        self.state = ''
        self.est = {k: None for k in ESTIMATORS}
        self.st = {k: 'none' for k in ESTIMATORS}
        self.go_t = None
        self.end_t = None
        self.finished = False
        self.f_track = open(os.path.join(self.out, 'tracking.csv'), 'w', newline='')
        self.w_track = csv.writer(self.f_track)
        hdr = ['t', 'gt_x', 'gt_y', 'gt_vx', 'gt_vy', 'gt_room', 'robot_x', 'robot_y', 'robot_yaw', 'state']
        for k in ESTIMATORS:
            hdr += [f'{k}_x', f'{k}_y', f'{k}_status']
        self.w_track.writerow(hdr)
        self.f_ev = open(os.path.join(self.out, 'events.jsonl'), 'w')
        self.f_sec = open(os.path.join(self.out, 'security.csv'), 'w', newline='')
        self.w_sec = csv.writer(self.f_sec)
        self.w_sec.writerow(['t', 'camera', 'room', 'x', 'y', 'gt_x', 'gt_y', 'gt_room'])
        self.f_det = open(os.path.join(self.out, 'detections.csv'), 'w', newline='')
        self.w_det = csv.writer(self.f_det)
        self.w_det.writerow(['t', 'stamp_age', 'sensor', 'origin_x', 'origin_y', 'range', 'bearing', 'det_x', 'det_y',
                             'gt_x', 'gt_y', 'robot_x', 'robot_y', 'robot_yaw'])
        for sname in ('camera', 'lidar', 'thermal'):
            self.create_subscription(Detection, f'/person/detections/{sname}', self.on_det, 20)
        self.create_subscription(Odometry, '/person/ground_truth', lambda m: setattr(self, 'gt', m), 10)
        self.create_subscription(String, '/person/ground_truth_room', lambda m: setattr(self, 'gt_room', m.data), 10)
        self.create_subscription(Odometry, '/ground_truth/robot', lambda m: setattr(self, 'robot', m), 10)
        self.create_subscription(String, '/pursuit/state', lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(
            String, '/pursuit/events', self.on_event,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(SecurityReport, '/security/reports', self.on_sec, 50)
        self.create_subscription(Empty, '/pursuit/go', self.on_go, 10)
        for k, (et, stt) in ESTIMATORS.items():
            self.create_subscription(Odometry, et, lambda m, k=k: self.est.__setitem__(k, m), 10)
            self.create_subscription(String, stt, lambda m, k=k: self.st.__setitem__(k, m.data), 10)
        self.create_timer(0.1, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_go(self, _):
        if self.go_t is None:
            self.go_t = self.now()
            # record GO ourselves too: the manager's own 'go' event can be published before we subscribed
            self.f_ev.write(json.dumps({'event': 'go_logger', 't': self.go_t}) + '\n')

    def on_event(self, m):
        self.f_ev.write(m.data + '\n')
        self.f_ev.flush()
        if json.loads(m.data).get('event') == 'mission_end' and self.end_t is None:
            self.end_t = self.now()

    def on_sec(self, r):
        g = self.gt.pose.pose.position if self.gt else None
        self.w_sec.writerow([f'{self.now():.3f}', r.camera, r.room, f'{r.position.x:.3f}', f'{r.position.y:.3f}',
                             f'{g.x:.3f}' if g else '', f'{g.y:.3f}' if g else '', self.gt_room])

    def on_det(self, d):
        if self.go_t is None or self.gt is None or self.robot is None or self.finished:
            return
        now = self.now()
        g = self.gt.pose.pose.position
        rp = self.robot.pose.pose
        age = now - Time.from_msg(d.header.stamp).nanoseconds * 1e-9
        for r, b in zip(d.ranges, d.bearings):
            dx = d.origin.x + r * math.cos(b) if math.isfinite(r) else float('nan')
            dy = d.origin.y + r * math.sin(b) if math.isfinite(r) else float('nan')
            self.w_det.writerow([f'{now - self.go_t:.2f}', f'{age:.3f}', d.sensor, f'{d.origin.x:.3f}',
                                 f'{d.origin.y:.3f}', f'{r:.3f}', f'{b:.4f}', f'{dx:.3f}', f'{dy:.3f}',
                                 f'{g.x:.3f}', f'{g.y:.3f}', f'{rp.position.x:.3f}', f'{rp.position.y:.3f}',
                                 f'{yaw_from_quat(rp.orientation):.4f}'])

    def tick(self):
        if self.finished or self.go_t is None or self.gt is None:
            return
        now = self.now()
        g = self.gt.pose.pose.position
        gv = self.gt.twist.twist.linear
        row = [f'{now - self.go_t:.2f}', f'{g.x:.3f}', f'{g.y:.3f}', f'{gv.x:.3f}', f'{gv.y:.3f}', self.gt_room]
        if self.robot:
            rp = self.robot.pose.pose
            row += [f'{rp.position.x:.3f}', f'{rp.position.y:.3f}', f'{yaw_from_quat(rp.orientation):.3f}']
        else:
            row += ['', '', '']
        row.append(self.state)
        for k in ESTIMATORS:
            e = self.est[k]
            if e is None or self.st[k] == 'none':
                row += ['', '', self.st[k]]
            else:
                p = e.pose.pose.position
                row += [f'{p.x:.3f}', f'{p.y:.3f}', self.st[k]]
        self.w_track.writerow(row)
        if (self.end_t is not None and now - self.end_t > self.get_parameter('linger').value) or \
                now - self.go_t > self.get_parameter('duration').value:
            self.finish()

    def finish(self):
        if self.finished:
            return
        self.finished = True
        for f in (self.f_track, self.f_ev, self.f_sec, self.f_det):
            f.flush()
        with open(os.path.join(self.out, 'DONE'), 'w') as f:
            f.write('done\n')
        self.get_logger().info(f'run finished, logs in {self.out}')


def main():
    spin(RunLogger)
