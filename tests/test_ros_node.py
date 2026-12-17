#!/usr/bin/env python3
"""Checks of the LocoTracker ROS 2 node with a fake unitree_sdk2py (tests/fake_sdk): services, topics, errors.

Needs ROS 2 Humble with the packages built (loco_tracker_msgs):

  colcon build --base-paths ros2 && source install/setup.bash
  python3 tests/test_ros_node.py         # about 1 min; skipped without rclpy

The node (loco_tracker.node from ros2/loco_tracker, not the installed copy), its robot process and loco process run
unchanged; only unitree_sdk2py is fake: the robot stands still, every command is recorded. A separate
ROS_DOMAIN_ID and namespace keep the test away from other nodes. Exit code 0 = all passed.
"""
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, "..", "ros2", "loco_tracker")
FAKE = os.path.join(HERE, "fake_sdk")
NS = "/loco_test"
os.environ.setdefault("ROS_DOMAIN_ID", "87")
os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")

try:
    import rclpy
    from geometry_msgs.msg import PointStamped
    from rclpy.executors import MultiThreadedExecutor
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, Trigger

    from loco_tracker_msgs.msg import LocoStatus
    HAVE_ROS = True
except ImportError as e:
    HAVE_ROS, WHY = False, str(e)


class NodeProcess:
    """loco_tracker node as a subprocess with the fake SDK; output goes to a file."""

    def __init__(self, *ros_args):
        self.dir = tempfile.mkdtemp(prefix="fake_sdk_")
        path = [FAKE, PKG] + ([os.environ["PYTHONPATH"]] if os.environ.get("PYTHONPATH") else [])
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(path), FAKE_SDK_DIR=self.dir)
        self.out = open(os.path.join(self.dir, "node.out"), "w")
        self.p = subprocess.Popen([sys.executable, "-u", "-m", "loco_tracker.node", "--ros-args",
                                   "-r", "__ns:=" + NS, "-r", "loco/target:=%s/target" % NS, *ros_args],
                                  stdout=self.out, stderr=subprocess.STDOUT, env=env)

    def control(self, name, value):
        with open(os.path.join(self.dir, name), "w") as f:
            f.write(str(value))

    def log(self, kind=None):
        try:
            with open(os.path.join(self.dir, "log")) as f:
                rows = [line.split() for line in f]
        except OSError:
            return []
        return [r for r in rows if kind is None or r[0] == kind]

    def output(self):
        with open(os.path.join(self.dir, "node.out")) as f:
            return f.read()

    def close(self):
        if self.p.poll() is None:
            self.p.send_signal(signal.SIGINT)
            try:
                self.p.wait(15)
            except subprocess.TimeoutExpired:
                self.p.kill()
                self.p.wait(5)
        self.out.close()
        shutil.rmtree(self.dir, ignore_errors=True)


def turning(rows):
    return [r for r in rows if abs(float(r[4])) > 1e-6]


@unittest.skipUnless(HAVE_ROS, "no ROS 2 (rclpy, loco_tracker_msgs): %s" % ("" if HAVE_ROS else WHY))
class LocoNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("loco_test_client", namespace=NS)
        cls.lock = threading.Lock()
        cls.statuses, cls.errors = [], []
        cls.node.create_subscription(LocoStatus, "loco/status", cls._on_status, 50)
        cls.node.create_subscription(String, "loco/error", cls._on_error, 50)
        cls.pub = cls.node.create_publisher(PointStamped, "target", 10)
        cls.cli = {name: cls.node.create_client(kind, "loco/" + name)
                   for name, kind in (("enable", SetBool), ("use_waist", SetBool), ("set_home", Trigger))}
        cls.target = None           # (bearing, frame, stamp offset) published at 10 Hz
        cls.ex = MultiThreadedExecutor(num_threads=2)
        cls.ex.add_node(cls.node)
        cls.spin = threading.Thread(target=cls.ex.spin, daemon=True)
        cls.spin.start()
        cls.running = True
        cls.feeder = threading.Thread(target=cls._feed, daemon=True)
        cls.feeder.start()

    @classmethod
    def tearDownClass(cls):
        cls.running = False
        cls.feeder.join(1.0)
        cls.ex.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_status(cls, m):
        with cls.lock:
            cls.statuses.append(m)

    @classmethod
    def _on_error(cls, m):
        with cls.lock:
            cls.errors.append(m.data)

    @classmethod
    def _feed(cls):
        while cls.running:
            tgt = cls.target
            if tgt is not None:
                bearing, frame, offset = tgt
                t = time.time() - 0.1 + offset          # captured 0.1 s ago
                m = PointStamped()
                m.header.frame_id = frame
                m.header.stamp.sec, m.header.stamp.nanosec = int(t), int((t - int(t)) * 1e9)
                m.point.x, m.point.y = 2.0 * math.cos(bearing), 2.0 * math.sin(bearing)
                cls.pub.publish(m)
            time.sleep(0.1)

    # ------------------------------------------------------------------------------------------ helpers
    def setUp(self):
        with self.lock:
            self.statuses.clear()
            self.errors.clear()
        type(self).target = None
        self.n = None

    def tearDown(self):
        type(self).target = None
        if self.n:
            self.n.close()

    def start(self, *ros_args):
        self.n = NodeProcess(*ros_args)
        self.assertTrue(self.wait(lambda: self.status() is not None, 20), "no loco/status:\n" + self.n.output())
        for c in self.cli.values():
            self.assertTrue(c.wait_for_service(5.0))
        return self.n

    def feed(self, bearing=0.5, frame="base_link", offset=0.0):
        type(self).target = (bearing, frame, offset)

    def status(self):
        with self.lock:
            return self.statuses[-1] if self.statuses else None

    def state(self):
        s = self.status()
        return s.state_name if s else None

    def error_codes(self):
        with self.lock:
            return [e.split(":", 1)[0] for e in self.errors]

    def wait(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if cond():
                return True
            time.sleep(0.05)
        return False

    def call(self, name, data=None, timeout=10.0):
        req = Trigger.Request() if data is None else SetBool.Request(data=data)
        fut = self.cli[name].call_async(req)
        self.assertTrue(self.wait(fut.done, timeout), "no answer from loco/%s" % name)
        return fut.result()

    # ------------------------------------------------------------------------------------------ tests
    def test_enable_disable_legs(self):
        n = self.start()
        self.assertEqual(self.state(), "IDLE")
        self.feed(0.5)
        time.sleep(1.5)                             # FSM reading, some points
        r = self.call("enable", True)
        self.assertTrue(r.success, r.message)
        self.assertTrue(self.wait(lambda: self.state() == "TRACKING", 3))
        self.assertTrue(self.wait(lambda: turning(n.log("VEL")), 3), "no turn commands reached the loco process")
        s = self.status()
        self.assertTrue(s.enabled and s.turn_ready and s.target_visible and not s.arm_sdk_owned)
        self.assertAlmostEqual(s.bearing, 0.5, delta=0.1)
        self.assertFalse(n.log("ARM"), "legs only must not publish to rt/arm_sdk")
        r = self.call("enable", False)
        self.assertTrue(r.success and r.message.endswith("done"), r.message)
        self.assertTrue(self.wait(lambda: self.state() == "IDLE", 1))
        self.assertFalse(self.status().turn_ready)
        self.assertEqual([float(x) for x in n.log("VEL")[-1][2:5]], [0.0, 0.0, 0.0])
        self.assertTrue(self.call("set_home").success)

    def test_bad_points_reported(self):
        self.start()
        self.feed(0.5, frame="camera_link")
        self.assertTrue(self.wait(lambda: "TARGET_FRAME" in self.error_codes(), 3), self.errors)
        self.feed(0.5, offset=5.0)
        self.assertTrue(self.wait(lambda: "TARGET_STAMP" in self.error_codes(), 3), self.errors)
        self.assertFalse(self.status().target_visible)
        self.feed(0.5, offset=-2.0)                 # 2 s old: the core drops it once tracking
        time.sleep(1.2)
        self.assertTrue(self.call("enable", True).success)
        self.assertTrue(self.wait(lambda: "TARGET_STALE" in self.error_codes(), 3), self.errors)

    def test_fsm_refusal(self):
        n = self.start()
        n.control("fsm", 0)
        time.sleep(1.5)
        r = self.call("enable", True)
        self.assertFalse(r.success)
        self.assertTrue(r.message.startswith("FSM_NOT_801"), r.message)
        self.assertTrue(self.wait(lambda: "FSM_NOT_801" in self.error_codes(), 2), self.errors)

    def test_waist_on_off(self):
        n = self.start("-p", "use_waist:=true")
        self.feed(0.2)
        time.sleep(1.2)
        self.assertTrue(self.call("enable", True).success)
        self.assertTrue(self.wait(lambda: self.status().arm_sdk_owned, 3))
        self.assertTrue(self.status().use_waist)
        r = self.call("use_waist", False)
        self.assertTrue(r.success and r.message.endswith("done"), r.message)
        self.assertFalse(self.status().arm_sdk_owned)
        self.assertEqual(float(n.log("ARM")[-1][2]), 0.0)
        self.assertEqual(self.state(), "TRACKING")

    def test_other_node_on_arm_sdk(self):
        n = self.start()
        self.feed(0.5)
        time.sleep(1.2)
        self.assertTrue(self.call("enable", True).success)
        n.control("foreign", 1.0)
        self.assertTrue(self.wait(lambda: self.state() == "BLOCKED", 3))
        self.assertFalse(self.status().turn_ready)
        self.assertTrue(self.wait(lambda: "LEGS_BLOCKED" in self.error_codes(), 2), self.errors)
        r = self.call("use_waist", True)
        self.assertFalse(r.success)
        self.assertTrue(r.message.startswith("ARM_SDK_BUSY"), r.message)
        n.control("foreign", "")
        self.assertTrue(self.wait(lambda: self.state() == "TRACKING", 3))

    def test_robot_process_restart(self):
        n = self.start()
        pid = re.search(r"pid=(\d+)", n.output())
        self.assertTrue(pid, n.output())
        os.kill(int(pid.group(1)), signal.SIGKILL)
        self.assertTrue(self.wait(lambda: "ROBOT_PROCESS" in self.error_codes(), 3), self.errors)
        r = self.call("enable", True)
        self.assertFalse(r.success)
        self.assertTrue(self.wait(lambda: n.output().count("robot process ready") >= 2, 15), n.output())
        self.feed(0.5)
        time.sleep(1.5)
        self.assertTrue(self.call("enable", True).success)

    def test_node_shutdown_stops_robot(self):
        n = self.start()
        self.feed(0.5)
        time.sleep(1.2)
        self.assertTrue(self.call("enable", True).success)
        self.assertTrue(self.wait(lambda: turning(n.log("VEL")), 3))
        n.p.send_signal(signal.SIGINT)
        n.p.wait(15)
        out = n.output()
        self.assertIn("[loco] STOPPED", out)
        self.assertEqual([float(x) for x in n.log("VEL")[-1][2:5]], [0.0, 0.0, 0.0])


if __name__ == "__main__":
    unittest.main(verbosity=2)
