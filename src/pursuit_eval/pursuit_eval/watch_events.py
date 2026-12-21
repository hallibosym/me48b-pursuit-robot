"""Print the pursuit mission as it happens (states, security reports, shots), human-readable.

    ros2 run pursuit_eval watch_events

/pursuit/events keeps its last 100 messages (transient local), so this also shows what happened
before it was started.
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def fmt(e):
    t = f"[{e.get('t', 0):6.1f} s]"
    k = e.get('event')
    if k == 'state':
        return f"{t} {e['old']} -> {e['new']}: {e.get('why', '')}"
    if k == 'fire':
        return f"{t} FIRE  distance {e['dist']:.2f} m, aim error {e['aim_err']:.1f} deg"
    if k == 'shot':
        return f"{t} SHOT  {'HIT' if e['hit'] else 'MISS'}: {e['reason']}"
    if k == 'mission_end':
        return f"{t} MISSION {'SUCCESS' if e['success'] else 'FAILED'} after {e['time']:.1f} s"
    if k == 'go':
        return f"{t} GO (navigation ready, the person starts moving)"
    rest = {a: b for a, b in e.items() if a not in ('t', 'event', 'state')}
    return f"{t} {k}: {rest}"


class Watch(Node):
    def __init__(self):
        super().__init__('watch_events')
        qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/pursuit/events', self.on_event, qos)
        print('waiting for /pursuit/events ... (Ctrl+C to quit)', flush=True)

    def on_event(self, m):
        try:
            print(fmt(json.loads(m.data)), flush=True)
        except (ValueError, KeyError):
            print(m.data, flush=True)


def main():
    rclpy.init()
    n = Watch()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
