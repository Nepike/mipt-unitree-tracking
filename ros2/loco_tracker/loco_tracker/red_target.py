#!/usr/bin/env python3
"""Stand-in CV node: red hoodie or green canister -> geometry_msgs/PointStamped in base_link on cv/rector_pos.

For tests of LocoTracker before the colleagues' CV node is ready. Detector and camera code are those of the v1
tracker (tracker/red_tracker.py). There is no depth: the point lies on the ray to the target at `distance` m.

Bearing in base_link (+ = left) = waist yaw at the capture time - image angle (camera on the torso, as in v1;
the waist yaw is 0 unless waist_topic is set). Stamp = frame arrival time - cam_latency (capture time).

  ros2 run loco_tracker red_target --ros-args -p device:=auto -p hfov_deg:=75.0
  ros2 run loco_tracker red_target --ros-args -p device:=clip.avi      # a recorded video, in real time
"""
import bisect
import collections
import glob
import math
import subprocess
import threading
import time

import cv2
import rclpy
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

WAIST_YAW = 12


def find_color_device():
    """Prefer an external (non-RealSense) camera by its stable by-id path, else the RealSense colour node."""
    for path in sorted(glob.glob("/dev/v4l/by-id/*-video-index0")):
        if "RealSense" not in path:
            return path

    def idx(d):
        s = d[len("/dev/video"):]
        return int(s) if s.isdigit() else 999

    for dev in sorted(glob.glob("/dev/video*"), key=idx):
        try:
            out = subprocess.run(["v4l2-ctl", "-d", dev, "--list-formats"],
                                 capture_output=True, text=True, timeout=3).stdout
        except Exception:       # noqa: BLE001
            continue
        if "'YUYV'" in out and "'Z16" not in out:
            return dev
    return None


class Camera(threading.Thread):
    def __init__(self, dev, w, h, fps, fourcc="YUYV"):
        super().__init__(daemon=True)
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2) if dev.startswith("/dev/") else cv2.VideoCapture(dev)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.lock = threading.Lock()
        self.frame, self.t, self.n = None, 0.0, 0
        self.running = True
        self.file_period = 0.0 if dev.startswith("/dev/") else 1.0 / fps     # video file: play in real time

    def run(self):
        while self.running:
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            if self.file_period:
                time.sleep(self.file_period)
            with self.lock:
                self.frame, self.t, self.n = f, time.time(), self.n + 1

    def latest(self):
        with self.lock:
            return self.frame, self.t, self.n

    def stop(self):
        self.running = False
        self.join(timeout=1.0)
        self.cap.release()


class RedDetector:
    def __init__(self, h_lo, h_hi, s_min, v_min, min_area, green=False):
        self.green = green
        self.h_lo, self.h_hi, self.s_min, self.v_min, self.min_area = h_lo, h_hi, s_min, v_min, min_area
        self.k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self.k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))

    def detect(self, bgr):
        hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
        if self.green:
            raw = cv2.inRange(hsv, (40, 85, 35), (85, 255, 255))
        else:
            m1 = cv2.inRange(hsv, (0, self.s_min, self.v_min), (self.h_lo, 255, 255))
            m2 = cv2.inRange(hsv, (self.h_hi, self.s_min, self.v_min), (180, 255, 255))
            raw = cv2.bitwise_or(m1, m2)
        mask = cv2.morphologyEx(raw, cv2.MORPH_OPEN, self.k_open)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.k_close)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            return None
        h, w = mask.shape
        c = max(cnts, key=cv2.contourArea)
        area = cv2.contourArea(c) / float(w * h)
        m = cv2.moments(c)
        if area < self.min_area or m["m00"] <= 0:
            return None
        return dict(cx=m["m10"] / m["m00"], cy=m["m01"] / m["m00"], area=area)


class WaistHistory:
    """Waist yaw from the robot's low state (unitree_hg/LowState via unitree_ros2), interpolated in time."""

    def __init__(self, node, topic):
        from unitree_hg.msg import LowState     # only needed with waist_topic
        self.lock = threading.Lock()
        self.t = collections.deque(maxlen=2000)
        self.q = collections.deque(maxlen=2000)
        node.create_subscription(LowState, topic, self._on_state, 10)

    def _on_state(self, msg):
        with self.lock:
            self.t.append(time.time())
            self.q.append(msg.motor_state[WAIST_YAW].q)

    def at(self, t):
        with self.lock:
            if not self.t:
                return None
            if time.time() - self.t[-1] > 0.2:
                return None
            ts, qs = list(self.t), list(self.q)
        i = bisect.bisect_left(ts, t)
        if i <= 0:
            return qs[0]
        if i >= len(ts):
            return qs[-1]
        a = (t - ts[i - 1]) / max(ts[i] - ts[i - 1], 1e-6)
        return qs[i - 1] + a * (qs[i] - qs[i - 1])


class RedTarget(Node):
    def __init__(self):
        super().__init__("red_target")
        dyn = ParameterDescriptor(dynamic_typing=True)
        get = lambda name, default: type(default)(self.declare_parameter(name, default, dyn).value)  # noqa: E731
        self.topic = get("topic", "cv/rector_pos")
        self.frame = get("frame_id", "base_link")
        self.distance = get("distance", 2.0)            # m along the ray (no depth)
        self.cam_latency = get("cam_latency", 0.06)     # s from capture to arrival
        self.invert = get("invert", False)              # flip the sign (mirrored camera image)
        self.alpha = get("smooth", 0.5)                 # EMA of the blob centre (1 = none)
        self.max_rate = get("max_rate", 0.0)            # Hz, 0 = every camera frame with a detection
        dev = get("device", "auto")
        hfov = get("hfov_deg", 75.0)                    # webcam of v1; RealSense colour: 69.4
        w, h, fps = get("width", 640), get("height", 480), get("fps", 30)
        self.det = RedDetector(get("h_lo", 8), get("h_hi", 170), get("s_min", 140), get("v_min", 70),
                               get("min_area", 0.01), green=get("green", False))
        waist_topic = get("waist_topic", "")            # e.g. lowstate (unitree_hg/LowState); "" = waist at 0
        self.tan_half = math.tan(math.radians(hfov) / 2)
        self.waist = WaistHistory(self, waist_topic) if waist_topic else None

        if dev == "auto":
            dev = find_color_device()
            if dev is None:
                raise SystemExit("no colour camera found (set device:=/dev/videoN)")
        self.cam = Camera(dev, w, h, fps, get("fourcc", "YUYV"))
        self.cam.start()
        self.get_logger().info("camera %s, HFOV %.1f deg -> %s (%s, %.1f m)" % (dev, hfov, self.topic, self.frame,
                                                                               self.distance))
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(PointStamped, self.topic, qos)
        self.cx_f, self.last_seen, self.last_pub, self.last_n = None, 0.0, 0.0, -1
        self.frames = self.dets = 0
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        self.create_timer(5.0, self._report)

    def _loop(self):
        while self.running:
            f, t_arr, n = self.cam.latest()
            if f is None or n == self.last_n:
                time.sleep(0.003)
                continue
            self.last_n = n
            self.frames += 1
            d = self.det.detect(f)
            if d is None:
                continue
            t = t_arr - self.cam_latency
            wpx = f.shape[1]
            if self.cx_f is None or t - self.last_seen > 0.5:
                self.cx_f = d["cx"]
            else:
                self.cx_f = self.alpha * d["cx"] + (1 - self.alpha) * self.cx_f
            self.last_seen = t
            self.dets += 1
            if self.max_rate > 0 and t - self.last_pub < 1.0 / self.max_rate:
                continue
            ex = (self.cx_f - wpx / 2) / (wpx / 2)               # + = right in the image
            theta = math.atan(ex * self.tan_half)
            if self.invert:
                theta = -theta
            waist = 0.0
            if self.waist is not None:
                waist = self.waist.at(t)
                if waist is None:
                    self.get_logger().warning("no fresh waist angle on waist_topic: point skipped",
                                              throttle_duration_sec=5.0)
                    continue
            b = waist - theta                                   # + = left, relative to the pelvis
            m = PointStamped()
            m.header.frame_id = self.frame
            m.header.stamp.sec = int(t)
            m.header.stamp.nanosec = int((t - int(t)) * 1e9)
            m.point.x, m.point.y = self.distance * math.cos(b), self.distance * math.sin(b)
            if not self.running or not self.context.ok():
                return
            try:
                self.pub.publish(m)
            except RuntimeError:
                if self.context.ok():
                    raise
                return
            self.last_pub = t

    def _report(self):
        self.get_logger().info("frames %d, detections %d in the last 5 s" % (self.frames, self.dets))
        self.frames = self.dets = 0

    def close(self):
        self.running = False
        self.thread.join(1.0)
        self.cam.stop()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RedTarget()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
