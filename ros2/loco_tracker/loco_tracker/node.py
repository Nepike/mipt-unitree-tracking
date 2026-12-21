#!/usr/bin/env python3
"""LocoTracker ROS 2 node: turns the robot towards the point on loco/target (remapped to cv/rector_pos).

The node itself has no unitree_sdk2py. It starts the robot process (robot_worker.py: SDK + control core, which
starts the loco process) and talks to it over a pipe, see robot_worker.py. If this node dies or hangs, the robot
process stops the robot on its own (closed pipe or no heartbeat for heartbeat_s).

  subscribes  loco/target       geometry_msgs/PointStamped, frame base_link, stamp = capture time of the frame
  services    loco/enable       std_srvs/SetBool   true: start tracking, false: stop (answers once stopped)
              loco/use_waist    std_srvs/SetBool   allow the waist (rt/arm_sdk); false answers once released
              loco/set_home     std_srvs/Trigger   current heading = home (body turn limit)
  publishes   loco/status       loco_tracker_msgs/LocoStatus, 10 Hz and on every state change
              loco/error        std_msgs/String "CODE: text", the same code at most every error_throttle_s

Interface and rules for the other nodes: docs/ros2-node.md.
"""
import json
import math
import os
import shlex
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from loco_tracker.core import Params
from loco_tracker_msgs.msg import LocoStatus

STATES = ["IDLE", "STARTING", "TRACKING", "SEARCHING", "LOST", "BLOCKED", "STOPPING", "FAULT"]
# core.Params fields that are not ROS parameters: fixed for the node or set otherwise
NOT_ROS = {"status_every", "dt"}
OPTIONAL = {"search_unverified_deg": "-1 = no limit"}     # None in Params <-> negative here
PKG_PARENT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
START_TIMEOUT = 15.0            # s for the robot process to say "ready" (SDK init, loco process start)
RESTART_S = 3.0                 # s before the robot process is started again after it died


class Worker:
    """The robot process: start, send JSON lines, read its output in a thread (handler(msg) per line)."""

    def __init__(self, cmd, env, handler, on_exit):
        self.lock = threading.Lock()
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env,
                                     text=True, bufsize=1)
        self.ready = threading.Event()
        self.handler, self.on_exit = handler, on_exit
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        for line in self.proc.stdout:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except ValueError:
                msg = {"op": "log", "text": line}       # stray print from a library
            if msg.get("op") == "ready":
                self.ready.set()
            try:
                self.handler(msg)
            except Exception as e:      # noqa: BLE001 - e.g. publishing after rclpy shut down: keep reading
                print("loco_tracker: %s: %s | %s" % (type(e).__name__, e, line[:200]), file=sys.stderr, flush=True)
        self.proc.wait()
        self.on_exit(self.proc.returncode)

    def send(self, **obj):
        with self.lock:
            try:
                self.proc.stdin.write(json.dumps(obj) + "\n")
                self.proc.stdin.flush()
                return True
            except (BrokenPipeError, ValueError, OSError):
                return False

    @property
    def alive(self):
        return self.proc.poll() is None

    def close(self, timeout):
        """Close the pipe (the robot process stops the robot and exits), kill it if it takes too long."""
        with self.lock:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
        try:
            self.proc.wait(timeout)
        except subprocess.TimeoutExpired:
            self.proc.terminate()
            try:
                self.proc.wait(2.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.thread.join(1.0)


class LocoTrackerNode(Node):
    def __init__(self):
        super().__init__("loco_tracker")
        self.params, extra = self._read_params()
        self.iface = extra["network_interface"]
        self.frames = [f for f in extra["target_frames"].replace(",", " ").split() if f]
        self.heartbeat_s = extra["heartbeat_s"]
        self.max_future_s = extra["max_future_s"]
        self.throttle_s = extra["error_throttle_s"]
        self.python = extra["python"] or sys.executable
        self.worker_extra = shlex.split(extra["worker_extra"])

        self.lock = threading.Lock()
        self.replies = {}               # id -> [Event, reply]
        self.next_id = 0
        self.last_error = {}            # code -> time published
        self.closing = False
        self.worker = None
        self.restart_at = None

        self.pub_status = self.create_publisher(LocoStatus, "loco/status", 10)
        self.pub_error = self.create_publisher(String, "loco/error", 10)
        # best effort accepts both reliable and best-effort publishers; only the newest points matter
        qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointStamped, "loco/target", self._on_target, qos)
        services = ReentrantCallbackGroup()         # they wait for the robot process: one must not block another
        self.create_service(SetBool, "loco/enable", self._srv_enable, callback_group=services)
        self.create_service(SetBool, "loco/use_waist", self._srv_use_waist, callback_group=services)
        self.create_service(Trigger, "loco/set_home", self._srv_home, callback_group=services)
        self.create_timer(0.1, self._tick, callback_group=MutuallyExclusiveCallbackGroup())

        self._start_worker()

    # ------------------------------------------------------------------------------------------ parameters
    def _read_params(self):
        # read once at start: read_only makes `ros2 param set` fail instead of silently doing nothing
        dyn = ParameterDescriptor(dynamic_typing=True, read_only=True)
        defaults = Params()
        values = {}
        for name in Params.__dataclass_fields__:
            if name in NOT_ROS:
                continue
            default = getattr(defaults, name)
            if name == "duration":
                raw = self.declare_parameter(name, -1.0, dyn).value
                if raw == -1:
                    continue
                if type(raw) not in (float, int) or not 0 < raw < float("inf"):
                    raise SystemExit("duration must be positive seconds or -1")
                values[name] = float(raw)
                continue
            if name in OPTIONAL:
                default = -1.0 if default is None else float(default)
            raw = self.declare_parameter(name, default, dyn).value
            try:
                if isinstance(default, bool):
                    if not isinstance(raw, bool):
                        raise ValueError("need true/false")
                    v = raw
                elif isinstance(default, int):
                    v = int(raw)
                    if v != raw:
                        raise ValueError("need an integer")
                else:
                    v = float(raw)
            except (TypeError, ValueError) as e:
                raise SystemExit("parameter %s = %r: %s" % (name, raw, e)) from None
            if name in OPTIONAL and v < 0:
                v = None
            if v != getattr(defaults, name):
                values[name] = v
        extra = {}
        for name, default in (("network_interface", "eth0"), ("target_frames", "base_link pelvis"),
                              ("heartbeat_s", 1.0), ("max_future_s", 0.5), ("error_throttle_s", 5.0),
                              ("python", ""), ("worker_extra", "")):
            raw = self.declare_parameter(name, default, dyn).value
            extra[name] = type(default)(raw)
        return values, extra

    # -------------------------------------------------------------------------------------- robot process
    def _start_worker(self):
        cmd = [self.python, "-u", "-m", "loco_tracker.robot_worker", "--iface", self.iface,
               "--params", json.dumps(self.params), "--heartbeat", str(self.heartbeat_s)] + self.worker_extra
        env = dict(os.environ)
        env["PYTHONPATH"] = PKG_PARENT + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
        self.get_logger().info("starting the robot process: %s" % " ".join(shlex.quote(c) for c in cmd))
        self.worker_started = time.monotonic()
        self.worker = Worker(cmd, env, self._on_worker_msg, self._on_worker_exit)

    def _on_worker_exit(self, code):
        if self.closing:
            return
        self._error("ROBOT_PROCESS", "robot process exited (code %s): restarting in %.0f s" % (code, RESTART_S))
        self._publish_status({"state": "FAULT", "phase": "", "error": "ROBOT_PROCESS"})
        with self.lock:
            for ev in self.replies.values():
                ev[1] = {"ok": False, "message": "ROBOT_PROCESS: robot process exited"}
                ev[0].set()
            self.restart_at = time.monotonic() + RESTART_S

    def _on_worker_msg(self, m):
        op = m.get("op")
        if op == "status":
            self._publish_status(m)
        elif op == "event":
            self._error(m.get("code", "?"), m.get("text", ""))
        elif op == "reply":
            with self.lock:
                ev = self.replies.get(m.get("id"))
            if ev is not None:
                ev[1] = m
                ev[0].set()
        elif op == "ready":
            self.get_logger().info("robot process ready: shadow=%s use_waist=%s legs=%s pid=%s" % (
                m.get("shadow"), m.get("use_waist"), m.get("legs_enabled"), m.get("pid")))
        elif op == "log":
            self._info("[robot] %s" % m.get("text", ""))

    def _info(self, text):
        if self.closing or not self.context.ok():      # rclpy is shut down: no rosout
            print("[loco_tracker] %s" % text, file=sys.stderr, flush=True)
        else:
            self.get_logger().info(text)

    def _request(self, timeout, **obj):
        """Send a command to the robot process and wait for its reply -> (ok, message)."""
        w = self.worker
        if w is None or not w.alive or not w.ready.is_set():
            return False, "ROBOT_PROCESS: robot process is not running"
        with self.lock:
            self.next_id += 1
            rid = self.next_id
            ev = self.replies[rid] = [threading.Event(), None]
        try:
            if not w.send(id=rid, **obj):
                return False, "ROBOT_PROCESS: robot process does not take commands"
            if not ev[0].wait(timeout):
                return False, "TIMEOUT: no answer from the robot process in %.0f s" % timeout
            return bool(ev[1].get("ok")), str(ev[1].get("message", ""))
        finally:
            with self.lock:
                self.replies.pop(rid, None)

    def _tick(self):
        w = self.worker
        if w is not None and w.alive:
            w.send(op="ping")
            if not w.ready.is_set() and time.monotonic() - self.worker_started > START_TIMEOUT:
                self._error("ROBOT_PROCESS", "robot process did not start in %.0f s: restarting" % START_TIMEOUT)
                w.close(3.0)            # its exit restarts it
        elif self.restart_at is not None and time.monotonic() >= self.restart_at and not self.closing:
            self.restart_at = None
            self._start_worker()

    # ------------------------------------------------------------------------------------------ topics
    def _on_target(self, msg):
        w = self.worker
        if w is None or not w.ready.is_set():
            return
        if msg.header.frame_id not in self.frames:
            self._error("TARGET_FRAME", "point in frame %r, need %s" % (msg.header.frame_id, " or ".join(self.frames)))
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = time.time()
        if t <= 0.0:
            self._error("TARGET_STAMP", "header.stamp is zero: need the capture time of the frame")
            return
        if t > now + self.max_future_s:
            self._error("TARGET_STAMP", "header.stamp is %.2f s in the future: clocks out of sync?" % (t - now))
            return
        x, y = msg.point.x, msg.point.y
        if not (math.isfinite(x) and math.isfinite(y)) or math.hypot(x, y) < 0.05:
            self._error("TARGET_POINT", "point (%.3f, %.3f) gives no direction" % (x, y))
            return
        w.send(op="target", t=t, bearing=math.atan2(y, x), distance=math.hypot(x, y))

    def _publish_status(self, s):
        if self.closing or not self.context.ok():
            return
        m = LocoStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        name = s.get("state", "FAULT")
        m.state = STATES.index(name) if name in STATES else LocoStatus.FAULT
        m.state_name = name
        m.phase = str(s.get("phase", ""))
        for f in ("enabled", "turn_ready", "use_waist", "arm_sdk_owned", "target_visible", "facing", "sign_verified"):
            setattr(m, f, bool(s.get(f, False)))
        for f in ("bearing", "distance", "waist_yaw", "body_yaw"):
            v = s.get(f)
            setattr(m, f, float(v) if isinstance(v, (int, float)) and v is not None else math.nan)
        m.error = str(s.get("error") or "")
        self._publish(self.pub_status, m)

    def _publish(self, publisher, message):
        # SIGINT can invalidate the ROS context after the reader's initial check.
        try:
            publisher.publish(message)
        except RuntimeError:
            if self.context.ok():
                raise

    def _error(self, code, text):
        now = time.monotonic()
        with self.lock:
            if now - self.last_error.get(code, -1e9) < self.throttle_s:
                return
            self.last_error[code] = now
        if self.closing or not self.context.ok():
            print("[loco_tracker] %s: %s" % (code, text), file=sys.stderr, flush=True)
            return
        self.get_logger().warning("%s: %s" % (code, text))
        self._publish(self.pub_error, String(data="%s: %s" % (code, text)))

    def _refusal(self, ok, message):
        if not ok and ":" in message:
            code, text = message.split(":", 1)
            if code.isupper():
                self._error(code, text.strip())
        return ok, message

    # ------------------------------------------------------------------------------------------ services
    def _srv_enable(self, req, res):
        if req.data:
            res.success, res.message = self._refusal(*self._request(3.0, op="enable"))
        else:
            res.success, res.message = self._refusal(*self._request(7.0, op="disable"))
        self.get_logger().info("loco/enable %s -> %s %s" % (req.data, res.success, res.message))
        return res

    def _srv_use_waist(self, req, res):
        res.success, res.message = self._refusal(*self._request(7.0, op="use_waist", on=bool(req.data)))
        self.get_logger().info("loco/use_waist %s -> %s %s" % (req.data, res.success, res.message))
        return res

    def _srv_home(self, req, res):
        res.success, res.message = self._request(3.0, op="home")
        return res

    def close(self):
        self.closing = True
        if self.worker is not None:
            self._info("stopping the robot process")
            self.worker.close(10.0)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LocoTrackerNode()
        ex = MultiThreadedExecutor(num_threads=4)
        ex.add_node(node)
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()            # the robot is stopped before the node is gone
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
