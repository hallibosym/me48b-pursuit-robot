"""Pan-tilt turret controller: aims the launcher at the EKF estimate (with flight-time lead)."""
import math

from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from tf2_ros import Buffer, TransformListener

from pursuit_perception.building import wrap
from pursuit_perception.common import PoseHistory, spin


class TurretController(Node):
    def __init__(self):
        super().__init__('turret_controller')
        self.declare_parameter('aim_height', 1.1)       # torso height [m]
        self.declare_parameter('pivot_height', 0.26)    # tilt axis height [m]
        self.declare_parameter('projectile_speed', 8.0)  # m/s (foam dart / water jet)
        self.declare_parameter('rate', 20.0)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self, spin_thread=True)
        self.poses = PoseHistory(self, self.tf)
        self.est = None
        self.status = 'none'
        self.joints = {}
        self.create_subscription(Odometry, '/person/estimate', lambda m: setattr(self, 'est', m), 10)
        self.create_subscription(String, '/person/track_status', lambda m: setattr(self, 'status', m.data), 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.pan_pub = self.create_publisher(Float64, '/turret/pan_cmd', 10)
        self.tilt_pub = self.create_publisher(Float64, '/turret/tilt_cmd', 10)
        self.err_pub = self.create_publisher(Float64, '/turret/aim_error', 10)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.step)

    def on_js(self, m):
        for n, p in zip(m.name, m.position):
            self.joints[n] = p

    def step(self):
        pan_des, tilt_des = 0.0, 0.0
        have = self.est is not None and self.status != 'none'
        if have:
            pose = self.poses.now_pose((-0.064, 0.0, 0.0))
            if pose is None:
                return
            tx, ty, tyaw = pose
            p = self.est.pose.pose.position
            v = self.est.twist.twist.linear
            d = math.hypot(p.x - tx, p.y - ty)
            tof = d / self.get_parameter('projectile_speed').value
            ax, ay = p.x + v.x * tof, p.y + v.y * tof
            d = math.hypot(ax - tx, ay - ty)
            pan_des = wrap(math.atan2(ay - ty, ax - tx) - tyaw)
            # positive tilt pitches the barrel DOWN (rotation about +y), so aim up = negative
            dz = self.get_parameter('aim_height').value - self.get_parameter('pivot_height').value
            tilt_des = max(-0.9, min(0.5, -math.atan2(dz, max(d, 0.3))))
        self.pan_pub.publish(Float64(data=pan_des))
        self.tilt_pub.publish(Float64(data=tilt_des))
        pan, tilt = self.joints.get('turret_pan_joint'), self.joints.get('turret_tilt_joint')
        if have and pan is not None and tilt is not None:
            err = math.degrees(math.hypot(wrap(pan - pan_des), tilt - tilt_des))
            self.err_pub.publish(Float64(data=err))
        else:
            self.err_pub.publish(Float64(data=180.0))


def main():
    spin(TurretController)
