"""Pursuit state machine.

  WAIT_NAV ──► (track?) FOLLOW ◄──────────────── re-acquired (any state) ───────────┐
                  │ track lost                                                       │
                  ▼                                                                  │
             LAST_KNOWN  (drive to the coasting EKF estimate)                        │
                  │ arrived / timeout                                                │
                  ▼                                                                  │
     fresh security-camera report? ──yes──► GO_TO_ROOM ──arrived──► SEARCH (spin) ───┤
                  │ no                                                ▲    │ nothing │
                  ▼                                                   │    ▼         │
               SEARCH ───────── nothing ─────────────────────────► PATROL (rooms) ───┘
  FOLLOW + in range + line of sight + turret aligned ─► FIRE ─► HIT ─► DONE
"""
import json
import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, Float64, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from pursuit_msgs.msg import SecurityReport, ShotResult
from pursuit_perception.building import GridMap, load_building, room_center, room_of
from pursuit_perception.common import PoseHistory, spin


class PursuitManager(Node):
    def __init__(self):
        super().__init__('pursuit_manager')
        p = self.declare_parameter
        p('standoff', 1.2)              # follow distance behind the person [m]
        p('lead_time', 0.8)             # aim the follow goal at the predicted position [s]
        p('goal_update_dist', 0.4)      # re-send follow goal if it moved more than this [m]
        p('goal_min_period', 0.8)       # s between goal updates
        p('lost_grace', 1.0)            # s of 'lost' status before leaving FOLLOW
        p('last_known_timeout', 10.0)
        p('report_max_age', 3.0)        # s, security report freshness
        p('use_security', True)
        p('fire_enabled', True)
        p('engage_range', 3.0)
        p('min_engage_range', 0.6)      # never fire at a person (almost) touching the robot
        p('aim_tolerance_deg', 4.0)
        p('fire_cooldown', 2.0)
        p('stop_on_hit', True)
        p('mission_timeout', 300.0)     # s after GO
        p('goal_clearance', 0.35)
        g = self.get_parameter
        self.b = load_building()
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self, spin_thread=True)
        self.poses = PoseHistory(self, self.tf)
        self.grid = None
        self.est = None
        self.status = 'none'
        self.aim_err = 180.0
        self.reports = []
        self.state = 'WAIT_NAV'
        self.state_t = 0.0
        self.lost_since = None
        self.goal_handle = None
        self.goal_kind = None
        self.goal_xy = None
        self.goal_sent_t = -1e9
        self.goal_done = False
        self.goal_result = None
        self.spin_handle = None
        self.spin_done = False
        self.last_fire = -1e9
        self.go_t = None
        self.patrol_visited = []
        self.hits = 0
        self.shots = 0
        self.search_started = False
        self.room_target = None
        self.patrol_target = None

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'grid', GridMap(m)), qos)
        self.create_subscription(Odometry, '/person/estimate', lambda m: setattr(self, 'est', m), 10)
        self.create_subscription(String, '/person/track_status', lambda m: setattr(self, 'status', m.data), 10)
        self.create_subscription(Float64, '/turret/aim_error', lambda m: setattr(self, 'aim_err', m.data), 10)
        self.create_subscription(SecurityReport, '/security/reports', self.on_report, 20)
        self.create_subscription(ShotResult, '/turret/shot_result', self.on_shot, 10)
        self.state_pub = self.create_publisher(String, '/pursuit/state', 10)
        # keep the last 100 events for late subscribers (logger, `ros2 topic echo` started later)
        self.event_pub = self.create_publisher(
            String, '/pursuit/events',
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.go_pub = self.create_publisher(Empty, '/pursuit/go', 10)
        self.fire_pub = self.create_publisher(Empty, '/turret/fire', 10)
        self.goal_mk = self.create_publisher(Marker, '/pursuit/goal_marker', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spin_ac = ActionClient(self, Spin, 'spin')
        self.create_timer(0.2, self.tick)
        self.get_logger().info(f'use_security={g("use_security").value} fire_enabled={g("fire_enabled").value}')

    # ------------------------------------------------------------------ helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, kind, **kw):
        kw.update(t=round(self.now(), 3), event=kind, state=self.state)
        self.event_pub.publish(String(data=json.dumps(kw)))
        self.get_logger().info(f'[{self.state}] {kind} {kw}')

    def set_state(self, s, why=''):
        if s == self.state:
            return
        old = self.state
        self.state = s
        self.state_t = self.now()
        # per-state scratch variables
        self.search_started = False
        self.spin_done = False
        self.spin_handle = None
        self.room_target = None
        self.event('state', old=old, new=s, why=why)

    def robot_pose(self):
        return self.poses.now_pose()

    def on_report(self, r):
        self.reports.append((self.now(), r))
        self.reports = [x for x in self.reports if self.now() - x[0] < 10.0]

    def fresh_report(self):
        g = self.get_parameter('report_max_age').value
        if not self.get_parameter('use_security').value:
            return None
        fresh = [r for t, r in self.reports if self.now() - t <= g]
        return fresh[-1] if fresh else None

    def on_shot(self, r):
        self.shots += 1
        self.event('shot', hit=r.hit, range=round(r.range, 3), miss=round(r.miss_distance, 3), reason=r.reason)
        if r.hit:
            self.hits += 1
            if self.get_parameter('stop_on_hit').value:
                self.cancel_all()
                self.set_state('DONE', 'target hit')
                self.event('mission_end', success=True, time=round(self.now() - (self.go_t or self.now()), 2))

    # ------------------------------------------------------------------ nav
    def free_goal(self, x, y):
        if self.grid is None:
            return x, y
        return self.grid.nearest_free(x, y, self.get_parameter('goal_clearance').value)

    def send_goal(self, x, y, yaw, kind):
        now = self.now()
        if self.goal_kind == kind and self.goal_xy is not None and not self.goal_done:
            moved = math.hypot(x - self.goal_xy[0], y - self.goal_xy[1])
            if moved < self.get_parameter('goal_update_dist').value or \
                    now - self.goal_sent_t < self.get_parameter('goal_min_period').value:
                return
        if not self.nav.server_is_ready():
            return
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        goal = NavigateToPose.Goal(pose=ps)
        self.goal_kind, self.goal_xy, self.goal_sent_t = kind, (x, y), now
        self.goal_done, self.goal_result = False, None
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(lambda f, k=kind, t=now: self._goal_accepted(f, k, t))
        m = Marker()
        m.header = ps.header
        m.ns, m.id, m.type = 'goal', 0, Marker.ARROW
        m.pose = ps.pose
        m.scale.x, m.scale.y, m.scale.z = 0.5, 0.1, 0.1
        m.color.a, m.color.g, m.color.r = 1.0, 0.8, 1.0
        self.goal_mk.publish(m)

    def _goal_accepted(self, fut, kind, t):
        h = fut.result()
        if t != self.goal_sent_t:       # superseded by a newer goal
            return
        if not h.accepted:
            self.goal_done, self.goal_result = True, GoalStatus.STATUS_ABORTED
            return
        self.goal_handle = h
        h.get_result_async().add_done_callback(lambda f, t=t: self._goal_result(f, t))

    def _goal_result(self, fut, t):
        if t != self.goal_sent_t:
            return
        self.goal_done = True
        self.goal_result = fut.result().status

    def cancel_nav(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle = None
        self.goal_kind = None
        self.goal_xy = None
        self.goal_done = True

    def start_spin(self):
        if not self.spin_ac.server_is_ready():
            return False
        self.cancel_nav()
        self.spin_done = False
        fut = self.spin_ac.send_goal_async(Spin.Goal(target_yaw=2 * math.pi - 0.2))

        def accepted(f):
            h = f.result()
            self.spin_handle = h
            if not h.accepted:
                self.spin_done = True
                return
            h.get_result_async().add_done_callback(lambda _f: setattr(self, 'spin_done', True))
        fut.add_done_callback(accepted)
        return True

    def cancel_spin(self):
        if self.spin_handle is not None:
            self.spin_handle.cancel_goal_async()
        self.spin_handle = None
        self.spin_done = True

    def cancel_all(self):
        self.cancel_nav()
        self.cancel_spin()

    # ------------------------------------------------------------------ main loop
    def tick(self):
        now = self.now()
        self.state_pub.publish(String(data=self.state))
        if self.state == 'DONE':
            return
        rp = self.robot_pose()
        if self.state == 'WAIT_NAV':
            if rp is not None and self.grid is not None and self.nav.server_is_ready() and \
                    self.spin_ac.server_is_ready():
                self.go_pub.publish(Empty())
                self.go_t = now
                self.event('go')
                self.set_state('FOLLOW' if self.status == 'tracking' else 'LAST_KNOWN', 'nav ready')
                if self.state == 'LAST_KNOWN':
                    self.state_t -= 100  # nothing known yet: skip straight to camera / search
            return
        if self.go_t is not None and now - self.go_t > self.get_parameter('mission_timeout').value:
            self.cancel_all()
            self.set_state('DONE', 'mission timeout')
            self.event('mission_end', success=False, time=round(now - self.go_t, 2))
            return
        if rp is None:
            return
        # keep re-publishing GO for late subscribers (person mover) during the first seconds
        if now - self.go_t < 5.0:
            self.go_pub.publish(Empty())

        tracking = self.status == 'tracking'
        if tracking:
            self.lost_since = None
        elif self.lost_since is None:
            self.lost_since = now

        if self.state != 'FOLLOW' and tracking:
            self.cancel_all()
            self.set_state('FOLLOW', 're-acquired')
        getattr(self, 'do_' + self.state.lower())(now, rp)

    # ------------------------------------------------------------------ states
    def do_follow(self, now, rp):
        if self.status != 'tracking':
            if self.lost_since is not None and now - self.lost_since > self.get_parameter('lost_grace').value:
                self.set_state('LAST_KNOWN', 'track lost')
            return
        p, v = self.est.pose.pose.position, self.est.twist.twist.linear
        rx, ry, ryaw = rp
        dist = math.hypot(p.x - rx, p.y - ry)
        lead = self.get_parameter('lead_time').value
        tx, ty = p.x + v.x * lead, p.y + v.y * lead
        standoff = self.get_parameter('standoff').value
        dx, dy = rx - tx, ry - ty
        n = math.hypot(dx, dy) or 1.0
        gx, gy = tx + standoff * dx / n, ty + standoff * dy / n
        face = math.atan2(ty - gy, tx - gx)
        if dist < standoff + 0.25:
            # close enough: hold position, only turn to keep the person in the camera view
            gx, gy = rx, ry
            face = math.atan2(p.y - ry, p.x - rx)
            if abs(math.remainder(face - ryaw, 2 * math.pi)) > 0.5:
                self.send_goal(gx, gy, face, 'face')
            elif self.goal_kind == 'follow':
                self.cancel_nav()
        else:
            gx, gy = self.free_goal(gx, gy)
            self.send_goal(gx, gy, face, 'follow')
        self.try_fire(now, rp, dist)

    def try_fire(self, now, rp, dist):
        if not self.get_parameter('fire_enabled').value or self.grid is None:
            return
        if not self.get_parameter('min_engage_range').value <= dist <= self.get_parameter('engage_range').value:
            return
        if now - self.last_fire < self.get_parameter('fire_cooldown').value:
            return
        if self.aim_err > self.get_parameter('aim_tolerance_deg').value:
            return
        p = self.est.pose.pose.position
        if not self.grid.line_of_sight(rp[0], rp[1], p.x, p.y, margin=0.3):
            return
        self.last_fire = now
        self.event('fire', dist=round(dist, 3), aim_err=round(self.aim_err, 2))
        self.fire_pub.publish(Empty())

    def do_last_known(self, now, rp):
        elapsed = now - self.state_t
        if self.goal_kind != 'last_known':
            if self.est is not None and self.status == 'lost' and elapsed < 100:
                p = self.est.pose.pose.position
                gx, gy = self.free_goal(p.x, p.y)
                self.send_goal(gx, gy, math.atan2(gy - rp[1], gx - rp[0]), 'last_known')
                return
            self.cancel_nav()
            self.after_search_failed(rp, 'no usable last-known position')
            return
        # keep driving to the last-known position (even if the EKF dropped the track meanwhile)
        if not self.goal_done and elapsed < self.get_parameter('last_known_timeout').value:
            return
        self.cancel_nav()
        self.after_search_failed(rp, 'last-known position reached')

    def after_search_failed(self, rp, why):
        rep = self.fresh_report()
        if rep is not None:
            self.set_state('GO_TO_ROOM', f'{why}; camera {rep.camera} sees person in {rep.room}')
        else:
            self.set_state('SEARCH', why)

    def do_go_to_room(self, now, rp):
        rep = self.fresh_report()
        if rep is not None:
            tx, ty = self.free_goal(rep.position.x, rep.position.y)
            self.room_target = (tx, ty, rep.room)
            self.send_goal(tx, ty, math.atan2(ty - rp[1], tx - rp[0]), 'room')
        if self.room_target is None:
            self.set_state('SEARCH', 'no report')
            return
        tx, ty, _ = self.room_target
        near = math.hypot(tx - rp[0], ty - rp[1]) < 1.0
        if near or (self.goal_kind == 'room' and self.goal_done) or now - self.state_t > 60.0:
            self.cancel_nav()
            self.room_target = None
            self.set_state('SEARCH', 'reached reported location')

    def do_search(self, now, rp):
        if not self.search_started:
            self.search_started = self.start_spin()
            return
        rep = self.fresh_report()
        dist = math.hypot(rep.position.x - rp[0], rep.position.y - rp[1]) if rep is not None else 0.0
        if not self.spin_done and now - self.state_t < 20.0:
            if rep is not None and dist > 3.0 and now - self.state_t > 3.0:
                self.cancel_spin()
                self.set_state('GO_TO_ROOM', f'camera {rep.camera} reports {rep.room}')
            return
        if rep is not None and dist > 1.5:
            self.set_state('GO_TO_ROOM', f'camera {rep.camera} reports {rep.room}')
        else:
            self.set_state('PATROL', 'spin found nothing')

    def patrol_points(self):
        pts = []
        for name in self.b['rooms']:
            if name == 'corridor':
                pts += [('corridor_w', -4.5, 0.0), ('corridor_e', 4.5, 0.0)]
            else:
                cx, cy = room_center(self.b, name)
                pts.append((name, cx, cy))
        return pts

    def do_patrol(self, now, rp):
        rep = self.fresh_report()
        if rep is not None:
            self.cancel_nav()
            self.set_state('GO_TO_ROOM', f'camera {rep.camera} reports {rep.room}')
            return
        if self.goal_kind != 'patrol':
            here = room_of(self.b, rp[0], rp[1])
            cands = [(n, x, y) for n, x, y in self.patrol_points()
                     if n not in self.patrol_visited[-3:] and not (n == here)]
            if not cands:
                self.patrol_visited = []
                cands = self.patrol_points()
            n, x, y = min(cands, key=lambda c: math.hypot(c[1] - rp[0], c[2] - rp[1]))
            self.patrol_visited.append(n)
            gx, gy = self.free_goal(x, y)
            self.patrol_target = n
            self.send_goal(gx, gy, math.atan2(gy - rp[1], gx - rp[0]), 'patrol')
            self.event('patrol_target', room=n)
            return
        if self.goal_done or now - self.state_t > 60.0:
            self.cancel_nav()
            self.set_state('SEARCH', f'patrol point {self.patrol_target} reached')

    def do_wait_nav(self, now, rp):
        pass

    def do_done(self, now, rp):
        pass


def main():
    spin(PursuitManager)
