#!/usr/bin/env python3
"""Checks of the LocoTracker robot process and loco process with a fake unitree_sdk2py (tests/fake_sdk).

  python tests/test_robot_worker.py      # plain Python 3.8+, real time, about 40 s

The robot process (loco_tracker.robot_worker), its SDK I/O (sdk_io.SdkIO) and the loco process (loco_worker.py)
run unchanged; only unitree_sdk2py is fake: the robot stands still, every command is recorded. Covers the stdin/
stdout protocol, enable/disable replies, FSM refusal, waist hand-over with our own rt/arm_sdk messages marked,
another node on rt/arm_sdk, heartbeat loss, shadow mode, SIGTERM. Exit code 0 = all passed.
"""
import json
import os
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
OWN_MARK = 0x4C54524B


class Worker:
    def __init__(self, *args):
        self.dir = tempfile.mkdtemp(prefix="fake_sdk_")
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([FAKE, PKG]), FAKE_SDK_DIR=self.dir)
        self.p = subprocess.Popen([sys.executable, "-u", "-m", "loco_tracker.robot_worker", *args],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True, bufsize=1, env=env)
        self.msgs, self.lock, self.next_id = [], threading.Lock(), 0
        threading.Thread(target=self._read, daemon=True).start()
        self.wait(lambda: self.find("ready"), 10)

    def _read(self):
        for line in self.p.stdout:
            try:
                m = json.loads(line)
            except ValueError:
                m = {"op": "raw", "text": line.rstrip()}
            with self.lock:
                self.msgs.append(m)

    def control(self, name, value):
        with open(os.path.join(self.dir, name), "w") as f:
            f.write(str(value))

    def send(self, **obj):
        self.p.stdin.write(json.dumps(obj) + "\n")
        self.p.stdin.flush()

    def find(self, op, **kw):
        with self.lock:
            return [m for m in self.msgs if m.get("op") == op and all(m.get(k) == v for k, v in kw.items())]

    def status(self):
        s = self.find("status")
        return s[-1] if s else {}

    def pump(self, seconds, bearing=0.5, ping=True):
        """Heartbeat and a target point (capture 0.1 s ago) every 0.1 s."""
        end = time.time() + seconds
        while time.time() < end:
            if ping:
                self.send(op="ping")
            self.send(op="target", t=time.time() - 0.1, bearing=bearing, distance=2.0)
            time.sleep(0.1)

    def call(self, op, timeout=8.0, **kw):
        self.next_id += 1
        rid = self.next_id
        self.send(op=op, id=rid, **kw)
        end = time.time() + timeout
        while time.time() < end:
            r = self.find("reply", id=rid)
            if r:
                return r[0]
            self.pump(0.1)
        raise AssertionError("no reply to %s" % op)

    def wait(self, cond, timeout, pump=False):
        end = time.time() + timeout
        while time.time() < end:
            if cond():
                return True
            if pump:
                self.pump(0.1)
            else:
                time.sleep(0.05)
        return False

    def log(self, kind=None):
        try:
            with open(os.path.join(self.dir, "log")) as f:
                rows = [line.split() for line in f]
        except OSError:
            return []
        return [r for r in rows if kind is None or r[0] == kind]

    def close(self):
        if self.p.poll() is None:
            try:
                self.p.stdin.close()
            except Exception:       # noqa: BLE001
                pass
            try:
                self.p.wait(10)
            except subprocess.TimeoutExpired:
                self.p.kill()
                self.p.wait(5)
        for f in (self.p.stdin, self.p.stdout):
            try:
                f.close()
            except Exception:       # noqa: BLE001
                pass
        shutil.rmtree(self.dir, ignore_errors=True)


def turning(rows):
    return [r for r in rows if abs(float(r[4])) > 1e-6]


class RobotProcess(unittest.TestCase):
    def setUp(self):
        self.w = None

    def tearDown(self):
        if self.w:
            self.w.close()

    def start(self, *args):
        self.w = Worker(*args)
        return self.w

    def test_legs_enable_disable(self):
        w = self.start()
        w.pump(1.5)
        self.assertEqual(w.status()["state"], "IDLE")
        r = w.call("enable")
        self.assertTrue(r["ok"], r)
        self.assertTrue(w.wait(lambda: w.status().get("state") == "TRACKING", 3, pump=True))
        w.pump(1.0)
        self.assertTrue(turning(w.log("VEL")), "no turn commands reached the loco process")
        self.assertFalse(w.log("ARM"), "legs only must not publish to rt/arm_sdk")
        r = w.call("disable")
        self.assertTrue(r["ok"] and r["message"].endswith("done"), r)
        self.assertEqual(w.status()["state"], "IDLE")
        last = w.log("VEL")[-1]
        self.assertEqual([float(x) for x in last[2:5]], [0.0, 0.0, 0.0])
        n = len(turning(w.log("VEL")))
        w.pump(1.0)
        self.assertEqual(len(turning(w.log("VEL"))), n, "turn commands after disable")

    def test_fsm_refusal(self):
        w = self.start()
        w.control("fsm", 0)
        w.pump(1.5)                     # the loco process reads the FSM every second
        r = w.call("enable")
        self.assertFalse(r["ok"])
        self.assertTrue(r["message"].startswith("FSM_NOT_801"), r)

    def test_waist_own_messages_marked(self):
        w = self.start()
        w.pump(1.0)
        self.assertTrue(w.call("use_waist", on=True)["ok"])
        self.assertTrue(w.call("enable")["ok"])
        self.assertTrue(w.wait(lambda: w.status().get("arm_sdk_owned"), 2, pump=True))
        w.pump(2.0, bearing=0.2)
        arm = w.log("ARM")
        self.assertTrue(arm and all(int(r[4]) == OWN_MARK for r in arm), "own rt/arm_sdk messages not marked")
        self.assertAlmostEqual(float(arm[-1][2]), 1.0)
        self.assertFalse(w.find("event", code="ARM_SDK_BUSY"), "own messages taken for another node")
        r = w.call("use_waist", on=False)
        self.assertTrue(r["ok"] and r["message"].endswith("done"), r)
        self.assertFalse(w.status()["arm_sdk_owned"])
        self.assertEqual(float(w.log("ARM")[-1][2]), 0.0)
        n = len(w.log("ARM"))
        w.pump(1.0)
        self.assertEqual(len(w.log("ARM")), n, "still publishing after the waist was released")
        self.assertEqual(w.status()["state"], "TRACKING")

    def test_other_node_on_arm_sdk(self):
        w = self.start()
        w.pump(1.0)
        self.assertTrue(w.call("enable")["ok"])
        w.pump(1.0)
        w.control("foreign", 1.0)
        self.assertTrue(w.wait(lambda: w.status().get("state") == "BLOCKED", 2, pump=True))
        self.assertTrue(w.find("event", code="LEGS_BLOCKED"))
        n = len(turning(w.log("VEL")))
        w.pump(1.0)
        self.assertEqual(len(turning(w.log("VEL"))), n, "turn commands while another node holds rt/arm_sdk")
        r = w.call("use_waist", on=True)
        self.assertFalse(r["ok"])
        self.assertTrue(r["message"].startswith("ARM_SDK_BUSY"), r)
        w.control("foreign", "")
        self.assertTrue(w.wait(lambda: w.status().get("state") == "TRACKING", 2, pump=True))

    def test_heartbeat_loss_stops_tracking(self):
        w = self.start()
        w.pump(1.0)
        self.assertTrue(w.call("enable")["ok"])
        w.pump(0.5)
        self.assertTrue(w.wait(lambda: w.status().get("state") == "IDLE", 3))     # silent: no pings, no targets
        self.assertTrue(w.find("event", code="NODE_LOST"))
        self.assertIsNone(w.p.poll(), "the robot process should stay up and wait for the node")

    def test_shadow_sends_nothing(self):
        w = self.start("--shadow")
        w.pump(1.0)
        self.assertTrue(w.call("use_waist", on=True)["ok"])
        self.assertTrue(w.call("enable")["ok"])
        w.pump(2.0)
        self.assertEqual(w.status()["state"], "TRACKING")
        w.p.stdin.close()
        self.assertEqual(w.p.wait(10), 0)
        self.assertFalse(w.log("ARM"))
        self.assertFalse(w.log("VEL"))

    def test_sigterm_stops_robot(self):
        w = self.start()
        w.pump(1.0)
        self.assertTrue(w.call("enable")["ok"])
        w.pump(0.5)
        w.p.send_signal(signal.SIGTERM)
        w.p.wait(10)
        time.sleep(0.2)
        self.assertTrue(w.find("log", text="[loco] STOPPED"))
        last = w.log("VEL")[-1]
        self.assertEqual([float(x) for x in last[2:5]], [0.0, 0.0, 0.0])


if __name__ == "__main__":
    unittest.main(verbosity=2)
