#!/usr/bin/env python3
"""Check the target points of a CV node by hand: direction, sign, age, rate.

  ros2 run loco_tracker check_target [--ros-args -r target:=/cv/rector_pos]

Prints twice a second: bearing (+ = left of the pelvis), side, distance, age of the point (now - stamp) and
rate. With loco_tracker running (tracking off is fine) it also prints the target heading in the world =
body_yaw from loco/status + bearing.

Sign check after any change in the CV node:
  1. Stand to the LEFT of the robot: bearing must be positive ("left"). Then to the right: negative.
  2. Stand still and turn the robot in place by 15-30 deg (remote, or loco/enable with tracking): `world` must
     stay within a few degrees. If it moves by twice the turn, the y axis of the points is mirrored.
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

try:
    from loco_tracker_msgs.msg import LocoStatus
except ImportError:         # loco_tracker_msgs not built: no world heading
    LocoStatus = None


class CheckTarget(Node):
    def __init__(self):
        super().__init__("check_target")
        self.lock = threading.Lock()
        self.last, self.n, self.body = None, 0, None
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointStamped, "target", self._on_point, qos)
        if LocoStatus is not None:
            self.create_subscription(LocoStatus, "loco/status", self._on_status, 10)
        self.t0 = time.time()
        self.create_timer(0.5, self._print)
        self.get_logger().info("listening on %s" % self.resolve_topic_name("target"))

    def _on_point(self, m):
        with self.lock:
            self.last = (m, time.time())
            self.n += 1

    def _on_status(self, m):
        with self.lock:
            self.body = (m.body_yaw, time.time())

    def _print(self):
        with self.lock:
            last, n, body = self.last, self.n, self.body
            self.n = 0
        if last is None:
            print("no points yet", flush=True)
            return
        m, t_rx = last
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        b = math.atan2(m.point.y, m.point.x)
        side = "ahead" if abs(b) < math.radians(3) else ("left" if b > 0 else "right")
        line = "frame %-9s bearing %+6.1f deg (%-5s) dist %4.2f m | age %4.0f ms | %4.1f Hz | last %.1f s ago" % (
            m.header.frame_id, math.degrees(b), side, math.hypot(m.point.x, m.point.y),
            (t_rx - stamp) * 1000, n / 0.5, time.time() - t_rx)
        if body is not None and time.time() - body[1] < 1.0:
            world = math.degrees(math.atan2(math.sin(body[0] + b), math.cos(body[0] + b)))
            line += " | body %+6.1f world %+6.1f deg" % (math.degrees(body[0]), world)
        print(line, flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = CheckTarget()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
