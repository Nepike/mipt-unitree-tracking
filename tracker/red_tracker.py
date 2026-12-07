#!/usr/bin/env python3
"""G1 red-hoodie tracker.

Camera (webcam on the torso) -> largest red blob -> target bearing in the IMU/world frame, plus its angular
velocity. Two ways to turn the camera, which on this firmware can NOT be used at the same time (the loco
controller ignores velocity commands whenever rt/arm_sdk weight > 0 - see tools/legs_diag.py and tools/legs_diag2.py):

  WAIST  rt/arm_sdk holds the upper body; the waist yaw follows the target with velocity feed-forward.
         Used while the person stands or moves a little.
  LEGS   rt/arm_sdk silent (waist back at 0 under Unitree's controller); the robot turns in place with
         LocoClient.SetVelocity, vyaw = target angular velocity + k * angle, while an odometry position hold
         (vx/vy) keeps it on its spot. Used while the person walks around.

  WAIST -> LEGS early: person walking steadily away from the centre (anticipation), > turn-on-deg off the pelvis,
                       or waist near its limit. The waist only has to swing back a little, the person stays in view.
  LEGS -> WAIST       : person standing still near the centre and the legs settled.

Modes:
  --dry-run  camera + detection only. Nothing is read from or sent to the robot.
  --shadow   full control logic on live robot state, NOTHING is sent (logs what it would do).
  default    live, with safety aborts and a smooth hand-back at the end.

Signs: +waist / +vyaw / +IMU yaw = turn left (CCW seen from above). Target right of image centre -> turn right.
Sign/mount check (target-independent): background shift between frames (phase correlation) regressed on the
measured camera rotation (waist + IMU). ~+f px/rad = OK; ~0 = camera not on the torso (legs stay off);
clearly negative = mirrored / wrong sign => abort. Legs are only used after the check passed.

Stop: Ctrl+C / SIGTERM / SIGHUP -> legs stop, waist returns to centre, control is handed back.
Any button on the Unitree remote -> legs stop + immediate release (0.5 s ramp).
Operator ssh session closed (stdout gone, e.g. Ctrl+C on the PC when the script is piped over ssh) -> like Ctrl+C.
"""
import argparse
import base64
import bisect
import collections
import glob
import json
import math
import signal
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

WAIST_YAW, WAIST_ROLL, WAIST_PITCH, WEIGHT_IDX = 12, 13, 14, 29
LEGS = list(range(12))
ARMS = list(range(15, 29))
UPPER = [WAIST_YAW, WAIST_ROLL, WAIST_PITCH] + ARMS
KP_ARM, KD_ARM = 60.0, 1.5          # official arm_sdk example
KP_WAIST, KD_WAIST = 240.0, 6.0     # official ROS2 example (x4 for waist)
DT = 0.02                           # 50 Hz control

RAMP_IN_S, RAMP_OUT_S, ABORT_RAMP_S = 1.5, 1.5, 0.5
STALE_STATE_S = 0.1
ABORT_TILT = math.radians(8.0)
ABORT_WAIST_ERR = math.radians(20.0)
ABORT_ARM_DRIFT = math.radians(20.0)

# WAIST <-> LEGS hand-off
RETURN_V, RETURN_A = 1.5, 6.0       # waist back to 0 (rad/s, rad/s^2) before fading arm_sdk out
FADE_S = 0.2                        # arm_sdk weight 1 -> 0 (waist already ~0)
LEGS_LEAD_S = 0.4                   # loco command latency: steer on the angle expected 0.4 s ahead (no overshoot)
SEARCH_SWEEP_DEG, SEARCH_V, SEARCH_GIVEUP_S = 150.0, 0.6, 8.0   # target walked out of view: sweep that way
VYAW_MIN = 0.35                     # rad/s: smaller turn commands are executed sluggishly (robot marches, barely turns)
ENGAGE_S = 0.5                      # arm_sdk weight 0 -> 1 when going back to the waist
WAIST_DWELL_S = 0.8                 # min time in WAIST before a non-urgent hand-off (no flapping)
AWAY_OMEGA, AWAY_HOLD_S, AWAY_MIN_DEG = 0.15, 0.25, 8.0   # anticipation: walking away from the centre ...
ANTICIPATE_S = 1.0                  # ... and predicted to be beyond turn-on-deg within this time
CALM_DEG, CALM_OMEGA, CALM_S = 6.0, 0.10, 0.5             # LEGS -> WAIST when the person stands still
# legs stop stepping inside (STOP_DEG, STOP_OMEGA) and only restart outside (START_DEG, START_OMEGA): no marching
LEGS_STOP_DEG, LEGS_STOP_OMEGA, LEGS_START_DEG, LEGS_START_OMEGA = 5.0, 0.15, 9.0, 0.20
LEG_STILL_DQ = 0.5
OMEGA_ALPHA_WAIST, OMEGA_ALPHA_LEGS = 0.25, 0.15   # EMA weight of a new omega sample (camera sways while stepping)
FF_MIN_OMEGA = 0.05                 # waist: ignore target angular velocity below this (noise)
FF_MIN_OMEGA_LEGS = 0.10            # legs: camera sways while stepping, so a higher noise floor

# odometry position hold - ONLY while the legs are turning: on its own a small vx/vy is ignored by the loco
# controller (tools/odom_test.py: 0.1 m/s -> no motion) and only makes the robot march in place
HOLD_K, HOLD_VMAX, HOLD_DB = 1.5, 0.2, 0.02      # 1/s, m/s, m
HOLD_DIVERGE = 0.08                 # m: error grew this much while holding -> hold disabled for the rest of the run

# target motion prediction while out of view
PREDICT_S = 1.5
OMEGA_MAX = 1.0
OMEGA_FREEZE_S = 0.4                # no omega updates this long after a mode change (camera accelerating)

STOP = threading.Event()
STOP_SIGNALS = tuple(getattr(signal, n) for n in ("SIGTERM", "SIGHUP", "SIGINT") if hasattr(signal, n))  # no SIGHUP on Windows


def log(*a):
    try:
        print(*a, flush=True)
    except Exception:
        # stdout is gone: the operator's ssh session closed (Ctrl+C on the PC). Without a pty the robot-side
        # process gets no signal, so treat it as a stop request. Logging itself must never break the release.
        STOP.set()


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class HardAbort(Exception):
    """Safety trip: release immediately."""


# ----------------------------------------------------------------------------- legs (separate process)
# Loco RPC runs in its own process: in the same process as the 500 Hz lowstate callback it times out (3104).
# Every command has a short duration, so the robot stops by itself if commands stop for any reason.
LOCO_WORKER = r"""
import signal, sys, time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

def _bye(*_):
    raise SystemExit(0)
for s in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
    signal.signal(s, _bye)

def say(msg):
    try:
        print(msg, flush=True)
    except Exception:
        pass

ChannelFactoryInitialize(0, "eth0")
c = LocoClient()
c.SetTimeout(0.5)
c.Init()
time.sleep(0.3)
say("READY")
try:
    while True:
        line = sys.stdin.readline()
        if not line:
            break
        p = line.split()
        if not p:
            continue
        if p[0] == "Q":
            break
        if p[0] == "V":   # V vx vy vyaw duration
            t = time.time()
            try:
                code = c.SetVelocity(float(p[1]), float(p[2]), float(p[3]), float(p[4]))
            except Exception:
                code = -1
            say("ACK %d %.0f" % (code, (time.time() - t) * 1000))
finally:
    for _ in range(3):
        try:
            if c.SetVelocity(0.0, 0.0, 0.0, 0.3) == 0:
                break
        except Exception:
            pass
    say("STOPPED")
"""


class LegTurner:
    """Sends velocity commands to the loco worker process (max ~5 Hz, 0.6 s duration each)."""

    def __init__(self, enabled):
        self.proc = None
        self.failed = False
        self.ready = threading.Event()
        self.sent = self.acks = self.fails = 0
        self.lat_ms = []
        self.active = False
        self.cur_vyaw = 0.0
        self.last_sent = 0.0
        if not enabled:
            return
        self.proc = subprocess.Popen([sys.executable, "-u", "-c", LOCO_WORKER], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        threading.Thread(target=self._reader, daemon=True).start()
        if not self.ready.wait(8.0):
            log("[legs] loco worker did not start")
            self.failed = True
            self.close()

    def _reader(self):
        try:
            for line in self.proc.stdout:
                line = line.strip()
                if line == "READY":
                    self.ready.set()
                elif line.startswith("ACK "):
                    _, code, ms = line.split()
                    if int(code) == 0:
                        self.acks += 1
                    else:
                        self.fails += 1
                    self.lat_ms.append(float(ms))
                elif line:
                    log("[legs]", line)
        except Exception:
            pass

    def _send(self, vx, vy, vyaw, duration):
        if self.proc is None or self.proc.poll() is not None:
            return
        try:
            self.proc.stdin.write("V %.3f %.3f %.3f %.2f\n" % (vx, vy, vyaw, duration))
            self.proc.stdin.flush()
            self.sent += 1
        except Exception:
            pass

    def command(self, vx, vy, vyaw, now):
        if self.proc is None:
            return
        if abs(vx) < 1e-3 and abs(vy) < 1e-3 and abs(vyaw) < 1e-3:
            if self.active:
                self._send(0.0, 0.0, 0.0, 0.3)
                self.active, self.cur_vyaw, self.last_sent = False, 0.0, now
            return
        flip = abs(vyaw) > 1e-3 and abs(self.cur_vyaw) > 1e-3 and (vyaw > 0) != (self.cur_vyaw > 0)
        if not self.active or flip or now - self.last_sent >= 0.2:
            self._send(vx, vy, vyaw, 0.6)
            self.active, self.cur_vyaw, self.last_sent = True, vyaw, now

    def stop_now(self):
        if self.proc is not None:
            self._send(0.0, 0.0, 0.0, 0.3)
            self.active, self.cur_vyaw = False, 0.0

    def close(self):
        if self.proc is None:
            return
        self.stop_now()
        try:
            self.proc.stdin.write("Q\n")
            self.proc.stdin.flush()
            self.proc.stdin.close()
        except Exception:
            pass
        try:
            self.proc.wait(timeout=3.0)
        except Exception:
            self.proc.kill()
        self.proc = None


# ----------------------------------------------------------------------------- camera / vision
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
        except Exception:
            continue
        if "'YUYV'" in out and "'Z16" not in out:
            return dev
    return None


class Camera(threading.Thread):
    def __init__(self, dev, w, h, fps, fourcc="YUYV"):
        super().__init__(daemon=True)
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.lock = threading.Lock()
        self.frame, self.t, self.n = None, 0.0, 0
        self.running = True

    def run(self):
        while self.running:
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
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
    def __init__(self, h_lo, h_hi, s_min, v_min, min_area):
        self.h_lo, self.h_hi, self.s_min, self.v_min, self.min_area = h_lo, h_hi, s_min, v_min, min_area
        self.k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self.k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))

    def detect(self, bgr):
        hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
        m1 = cv2.inRange(hsv, (0, self.s_min, self.v_min), (self.h_lo, 255, 255))
        m2 = cv2.inRange(hsv, (self.h_hi, self.s_min, self.v_min), (180, 255, 255))
        mask = cv2.morphologyEx(cv2.bitwise_or(m1, m2), cv2.MORPH_OPEN, self.k_open)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.k_close)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            return None, mask
        h, w = mask.shape
        c = max(cnts, key=cv2.contourArea)
        area = cv2.contourArea(c) / float(w * h)
        m = cv2.moments(c)
        if area < self.min_area or m["m00"] <= 0:
            return None, mask
        return dict(cx=m["m10"] / m["m00"], cy=m["m01"] / m["m00"], area=area,
                    bbox=cv2.boundingRect(c)), mask


class Vision(threading.Thread):
    """Runs the detector and the global-shift estimator on every new camera frame."""

    def __init__(self, cam, det, hfov_deg, alpha):
        super().__init__(daemon=True)
        self.cam, self.det, self.alpha = cam, det, alpha
        self.tan_half = math.tan(math.radians(hfov_deg) / 2)
        self.lock = threading.Lock()
        self.result = None          # last detection (dict) - may be old, check last_seen
        self.last_seen = 0.0
        self.frames = 0
        self.detections = 0
        self.preview_src = None
        self.cx_f = None
        self.width, self.f_px = None, None
        self.flow = collections.deque(maxlen=600)   # (t_prev, t, dx_px, response): global background shift
        self._prev_small, self._prev_t, self._win = None, None, None
        self.running = True

    def _global_shift(self, f, t, w):
        g = cv2.resize(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), (160, 120), interpolation=cv2.INTER_AREA).astype(np.float32)
        if self._win is None:
            self._win = cv2.createHanningWindow((160, 120), cv2.CV_32F)
        entry = None
        if self._prev_small is not None:
            (sx, _sy), resp = cv2.phaseCorrelate(self._prev_small, g, self._win)
            entry = (self._prev_t, t, sx * w / 160.0, resp)    # +dx = content moved right in the newer frame
        self._prev_small, self._prev_t = g, t
        return entry

    def run(self):
        last_n = -1
        while self.running:
            f, t, n = self.cam.latest()
            if f is None or n == last_n:
                time.sleep(0.003)
                continue
            last_n = n
            d, mask = self.det.detect(f)
            w = f.shape[1]
            flow_entry = self._global_shift(f, t, w)
            with self.lock:
                if self.width is None:
                    self.width, self.f_px = w, (w / 2) / self.tan_half
                if flow_entry is not None:
                    self.flow.append(flow_entry)
                self.frames += 1
                self.preview_src = (f, mask, d)
                if d is None:
                    continue
                self.detections += 1
                if self.cx_f is None or t - self.last_seen > 0.5:
                    self.cx_f = d["cx"]
                else:
                    self.cx_f = self.alpha * d["cx"] + (1 - self.alpha) * self.cx_f
                ex = (self.cx_f - w / 2) / (w / 2)
                x, _y, bw, _bh = d["bbox"]
                self.result = dict(t=t, cx=self.cx_f, cy=d["cy"], ex=ex, edge=(x <= 3 or x + bw >= w - 3),
                                   theta=math.atan(ex * self.tan_half), area=d["area"], bbox=d["bbox"])
                self.last_seen = t

    def snapshot(self):
        with self.lock:
            return self.result, self.last_seen, self.frames, self.detections

    def flow_after(self, t):
        with self.lock:
            return [e for e in self.flow if e[1] > t]

    def preview_b64(self):
        with self.lock:
            src = self.preview_src
        if src is None:
            return None
        f, mask, d = src
        img = f.copy()
        sel = mask > 0
        img[sel] = (0.5 * img[sel] + np.array([0, 127, 0])).astype(np.uint8)
        h, w = img.shape[:2]
        cv2.line(img, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)
        if d is not None:
            x, y, bw, bh = d["bbox"]
            cv2.rectangle(img, (x, y), (x + bw, y + bh), (0, 255, 255), 2)
            cv2.circle(img, (int(d["cx"]), int(d["cy"])), 5, (0, 255, 255), -1)
        small = cv2.resize(img, (480, int(480 * h / w)))
        ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 60])
        return base64.b64encode(buf.tobytes()).decode() if ok else None

    def stop(self):
        self.running = False
        self.join(timeout=1.0)


def det_line(res, last_seen, now):
    if res is not None and now - last_seen < 0.5:
        return "det YES cx=%4.0f th=%+5.1f area=%4.1f%%" % (res["cx"], math.degrees(res["theta"]), res["area"] * 100)
    return "det  no"


# ----------------------------------------------------------------------------- dry run
def run_dry(args, vision):
    t0 = time.time()
    next_status, next_prev, n_prev = t0, t0 + 1.0, 0
    f_prev, t_prev = 0, t0
    while not STOP.is_set() and time.time() - t0 < args.duration:
        now = time.time()
        if now >= next_status:
            res, last_seen, frames, dets = vision.snapshot()
            fps = (frames - f_prev) / max(now - t_prev, 1e-3)
            f_prev, t_prev = frames, now
            log("%5.1fs  %4.1f fps  %s" % (now - t0, fps, det_line(res, last_seen, now)))
            next_status += 0.5
        if args.preview_every > 0 and now >= next_prev:
            b64 = vision.preview_b64()
            if b64:
                log("PREVIEW_JPEG %d %s" % (n_prev, b64))
                n_prev += 1
            next_prev += args.preview_every
        time.sleep(0.02)
    _, _, frames, dets = vision.snapshot()
    log("DRY RUN done: %d frames processed, red target in %.0f%% of them" % (frames, 100.0 * dets / max(frames, 1)))


# ----------------------------------------------------------------------------- camera latency estimate
def estimate_cam_latency(samples, head_log, f_px):
    """Lag between camera frame timestamps and robot state that best explains the background shift."""
    if len(samples) < 30 or len(head_log) < 100 or not f_px:
        return None
    ts = [h[0] for h in head_log]
    hs = [h[1] for h in head_log]

    def head_at(t):
        i = bisect.bisect_left(ts, t)
        if i <= 0 or i >= len(ts):
            return None
        a = (t - ts[i - 1]) / max(ts[i] - ts[i - 1], 1e-6)
        return hs[i - 1] + a * wrap(hs[i] - hs[i - 1])

    moving = [s for s in samples if abs(s[2]) > 2.0 and s[3] > 0.05]
    if len(moving) < 20:
        return None
    best = None
    for lag_ms in range(0, 301, 10):
        lag = lag_ms / 1000.0
        sse, n = 0.0, 0
        for t1, t2, dx, _r in moving:
            h1, h2 = head_at(t1 - lag), head_at(t2 - lag)
            if h1 is None or h2 is None:
                continue
            sse += (dx - f_px * wrap(h2 - h1)) ** 2
            n += 1
        if n > 10 and (best is None or sse / n < best[1]):
            best = (lag_ms, sse / n, n)
    return best


# ----------------------------------------------------------------------------- robot (live / shadow)
def run_robot(args, vision):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.g1.loco.g1_loco_api import ROBOT_API_ID_LOCO_GET_FSM_ID
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

    shadow = args.shadow
    lim = math.radians(args.limit_deg)
    vmax = math.radians(args.vmax_deg)
    deadband = math.radians(args.deadband_deg)
    amax, kp = args.amax, args.kp
    vret, kp_ret = 0.3, 1.5
    lost_s, center_after_s, cam_lat = 0.5, 3.0, args.cam_lat
    body_turn = not args.no_body_turn
    far = math.radians(args.turn_on_deg)
    urgent = far + math.radians(12)
    body_lim = math.radians(args.body_limit_deg)

    ChannelFactoryInitialize(0, "eth0")

    # Mode check before the 500 Hz subscriber exists (RPC is flaky next to it).
    loco = LocoClient()
    loco.SetTimeout(2.0)
    loco.Init()
    time.sleep(0.5)
    fsm = None
    for i in range(3):
        code, data = loco._Call(ROBOT_API_ID_LOCO_GET_FSM_ID, "{}")
        log("FSM check try %d: code=%s data=%s" % (i, code, data))
        if code == 0:
            fsm = json.loads(data)["data"]
            break
        time.sleep(0.5)
    if fsm != 801:
        log("ABORT before sending anything: fsm=%s (need 801)" % fsm)
        return

    legs = LegTurner(body_turn and not shadow)
    if legs.failed:
        log("ABORT before sending anything: leg worker failed")
        return

    latest = {"msg": None, "t": 0.0, "odom": None, "odom_t": 0.0}
    lock = threading.Lock()

    def on_state(msg):
        with lock:
            latest["msg"], latest["t"] = msg, time.time()

    def on_odom(msg):
        with lock:
            latest["odom"], latest["odom_t"] = (msg.position[0], msg.position[1], msg.imu_state.rpy[2]), time.time()

    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(on_state, 10)
    sub_odom = ChannelSubscriber("rt/lf/odommodestate", SportModeState_)
    sub_odom.Init(on_odom, 10)
    t_wait = time.time()
    while (latest["msg"] is None or latest["odom"] is None) and time.time() - t_wait < 3.0:
        time.sleep(0.05)
    if latest["msg"] is None:
        log("ABORT before sending anything: no lowstate")
        legs.close()
        return
    hold_on = latest["odom"] is not None and not args.no_hold
    time.sleep(0.2)
    with lock:
        s0 = latest["msg"]
        anchor = latest["odom"][:2] if latest["odom"] else None
    q0 = {j: s0.motor_state[j].q for j in UPPER}   # hold pose for arms / waist roll+pitch (refreshed on engage)
    rpy0 = list(s0.imu_state.rpy)
    yaw0 = rpy0[2]
    wr0 = list(s0.wireless_remote)
    keys0 = wr0[2] | (wr0[3] << 8)
    log("%s: waist %.1f deg | remote %s (keys=0x%04x) | waist +-%.0f deg @ %.0f deg/s | legs %s (hand-off >%.0f deg or "
        "walking away, max %.2f rad/s, body limit +-%.0f deg) | position hold %s | %.0f s" % (
            "SHADOW (nothing is sent)" if shadow else "LIVE", math.degrees(q0[WAIST_YAW]),
            "present" if any(wr0) else "ABSENT (button-stop inactive)", keys0, args.limit_deg, args.vmax_deg,
            "on" if body_turn else "off", args.turn_on_deg, args.vyaw_max, args.body_limit_deg,
            "on" if hold_on else "OFF", args.duration))

    pub = None
    if not shadow:
        pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
        pub.Init()
    crc = CRC()
    cmd = unitree_hg_msg_dds__LowCmd_()

    def send(weight, waist_q):
        if pub is None:
            return
        for j in UPPER:
            mc = cmd.motor_cmd[j]
            mc.q = waist_q if j == WAIST_YAW else q0[j]
            mc.dq, mc.tau = 0.0, 0.0
            if j in (WAIST_YAW, WAIST_ROLL, WAIST_PITCH):
                mc.kp, mc.kd = KP_WAIST, KD_WAIST
            else:
                mc.kp, mc.kd = KP_ARM, KD_ARM
        cmd.motor_cmd[WEIGHT_IDX].q = clamp(weight, 0.0, 1.0)
        cmd.crc = crc.Crc(cmd)
        pub.Write(cmd)

    hist = collections.deque(maxlen=150)   # (t, waist q, pelvis yaw) - last 3 s
    head_log = []                          # (t, camera heading) for the latency estimate
    lat_samples, lat_t = [], time.time()

    def hist_at(t):
        best = None
        for row in reversed(hist):
            if best is None or abs(row[0] - t) < abs(best[0] - t):
                best = row
            if row[0] < t:
                break
        return (best[1], best[2]) if best else (q0[WAIST_YAW], yaw0)

    weight, q_target, v = 0.0, q0[WAIST_YAW], 0.0
    phase, phase_t0, w_start = "ramp_in", time.time(), 1.0
    mode, mode_t0 = "WAIST", time.time()     # inside "track": WAIST -> RETURN -> FADE -> LEGS -> ENGAGE -> WAIST
    publishing = True                          # False while the legs own the robot (arm_sdk silent)
    t_start = time.time()
    track_t0 = None
    bearing_w, last_det_t, b_rel, omega = None, None, 0.0, 0.0
    sign_ok = shadow                           # cannot be verified without moving -> assumed in shadow
    flow_t, sxy, syy, sabs = time.time(), 0.0, 0.0, 0.0
    away_since, calm_since, hold_active, search_dir = None, None, False, 0
    legs_moving, hold_ref = False, 0.0
    vx = vy = vyaw = 0.0
    state = "-"
    stats = collections.Counter()
    max_abs_th, body_min, body_max, handoffs = 0.0, 0.0, 0.0, 0
    max_off_spot = 0.0
    next_status, next_prev, n_prev = t_start, t_start + 1.0, 0
    next_tick = time.perf_counter()
    abort_reason = None

    def set_mode(new, now_):
        nonlocal mode, mode_t0
        mode, mode_t0 = new, now_

    try:
        while True:
            now = time.time()
            with lock:
                st, t_st = latest["msg"], latest["t"]
                odom = latest["odom"]
            engaged = publishing and weight > 0.5 and not shadow
            # ---- safety checks
            if now - t_st > STALE_STATE_S:
                raise HardAbort("stale lowstate (%.0f ms)" % ((now - t_st) * 1000))
            rpy = st.imu_state.rpy
            tilt = max(abs(wrap(rpy[0] - rpy0[0])), abs(wrap(rpy[1] - rpy0[1])))
            if tilt > ABORT_TILT:
                raise HardAbort("tilt %.1f deg" % math.degrees(tilt))
            q_meas = st.motor_state[WAIST_YAW].q
            if engaged and abs(q_meas - q_target) > ABORT_WAIST_ERR:
                raise HardAbort("waist tracking error %.1f deg" % math.degrees(q_meas - q_target))
            if engaged:
                arm_drift = max(abs(st.motor_state[j].q - q0[j]) for j in ARMS)
                if arm_drift > ABORT_ARM_DRIFT:
                    raise HardAbort("arm drift %.1f deg" % math.degrees(arm_drift))
            wr = st.wireless_remote
            keys = wr[2] | (wr[3] << 8)
            if keys != 0 and keys != keys0:
                raise HardAbort("remote button pressed (keys=0x%04x)" % keys)
            yaw_now = rpy[2]
            body = wrap(yaw_now - yaw0)
            body_min, body_max = min(body_min, body), max(body_max, body)
            hist.append((now, q_meas, yaw_now))
            if len(head_log) < 6000:
                head_log.append((now, yaw_now + q_meas))
            off_spot = 0.0
            if anchor is not None and odom is not None:
                ex_w, ey_w = anchor[0] - odom[0], anchor[1] - odom[1]
                off_spot = math.hypot(ex_w, ey_w)
                max_off_spot = max(max_off_spot, off_spot)

            # ---- stop request / duration -> wind down from wherever we are
            if phase in ("ramp_in", "track") and (STOP.is_set() or (track_t0 and now - track_t0 > args.duration)):
                log("%s -> legs stop, waist back to centre" % ("stop requested" if STOP.is_set() else "duration reached"))
                legs.command(0.0, 0.0, 0.0, now)
                if not publishing or weight <= 0.0:
                    break                                   # legs own the robot, arm_sdk already silent
                if weight >= 0.999:
                    phase, phase_t0 = "center", now
                else:
                    phase, phase_t0, w_start = "ramp_out", now, weight

            res, last_seen, _, _ = vision.snapshot()
            fresh = res is not None and now - last_seen < lost_s
            if phase in ("ramp_in", "track") and fresh and res["t"] != last_det_t:
                th = -res["theta"] if args.invert else res["theta"]
                qa, ya = hist_at(res["t"] - cam_lat)
                b_new = ya + qa - th               # target heading (IMU frame) = camera heading - image angle
                # target angular velocity (EMA), not updated while the camera accelerates or the blob is cut off
                if bearing_w is not None and last_det_t is not None and 0.02 < res["t"] - last_det_t < 0.5:
                    if mode in ("WAIST", "LEGS") and now - mode_t0 > OMEGA_FREEZE_S and not res["edge"]:
                        w_inst = wrap(b_new - bearing_w) / (res["t"] - last_det_t)
                        a = OMEGA_ALPHA_LEGS if mode == "LEGS" else OMEGA_ALPHA_WAIST
                        omega = clamp((1 - a) * omega + a * w_inst, -OMEGA_MAX, OMEGA_MAX)
                else:
                    omega = 0.0
                bearing_w, last_det_t = b_new, res["t"]
                max_abs_th = max(max_abs_th, abs(th))
            # ---- sign / mount check: background shift vs measured camera rotation (target-independent)
            if not sign_ok and phase in ("ramp_in", "track") and vision.f_px:
                for t1, t2, dx, resp in vision.flow_after(flow_t):
                    flow_t = t2
                    if resp < 0.05:
                        continue
                    dpsi = wrap(sum(hist_at(t2 - cam_lat)) - sum(hist_at(t1 - cam_lat)))
                    sxy, syy, sabs = sxy + dx * dpsi, syy + dpsi * dpsi, sabs + abs(dpsi)
                if sabs > math.radians(8) and syy > 0:
                    slope = sxy / syy
                    ratio = slope / vision.f_px
                    if 0.4 <= ratio <= 2.5:
                        sign_ok = True
                        log("sign/mount check OK: background moves %.0f px/rad (expected %.0f, ratio %.2f, implied HFOV"
                            " %.0f deg) -> legs enabled" % (slope, vision.f_px, ratio,
                                                            math.degrees(2 * math.atan(vision.width / 2 / slope))))
                    elif ratio < -0.4:
                        if sabs > math.radians(12):
                            raise HardAbort("sign/mount check FAILED: background moves %.0f px/rad (expected ~+%.0f) "
                                            "over %.0f deg of rotation: mirrored image or wrong sign (--invert?)" % (
                                                slope, vision.f_px, math.degrees(sabs)))
                    else:
                        log("sign/mount check inconclusive (ratio %.2f) - legs stay off, retrying" % ratio)
                        sxy = syy = sabs = 0.0
            # latency-estimate samples (cheap)
            if len(lat_samples) < 3000:
                for e in vision.flow_after(lat_t):
                    lat_t = e[1]
                    lat_samples.append(e)

            if bearing_w is not None:
                extrap = 0.0 if fresh else clamp(now - last_det_t, 0.0, PREDICT_S)
                b_rel = wrap(bearing_w + omega * extrap - yaw_now)    # target relative to the pelvis, now
            recently_seen = bearing_w is not None and now - last_seen < PREDICT_S
            ff = omega if abs(omega) > FF_MIN_OMEGA else 0.0
            blocked = body_turn and abs(body) > body_lim and b_rel * body > 0
            leg_dq = max(abs(st.motor_state[j].dq) for j in LEGS)

            # ---- phase / mode logic
            v_cmd, vx, vy, vyaw = 0.0, 0.0, 0.0, 0.0
            a_lim = amax
            if phase == "ramp_in":
                weight = min(1.0, (now - phase_t0) / RAMP_IN_S)
                state = "RAMP_IN"
                if weight >= 1.0:
                    phase, track_t0 = "track", now
                    set_mode("WAIST", now)
            elif phase == "track":
                if mode == "WAIST":
                    if fresh or recently_seen:
                        state = "TRACK" if fresh else "PREDICT"
                        err = clamp(b_rel, -lim, lim) - q_target
                        v_cmd = clamp((0.0 if abs(err) < deadband else kp * err) + ff, -vmax, vmax)
                        # hand-off decision
                        if body_turn and sign_ok and not blocked:
                            away = (abs(omega) > AWAY_OMEGA and omega * b_rel > 0 and abs(b_rel) > math.radians(AWAY_MIN_DEG)
                                    and abs(b_rel + omega * ANTICIPATE_S) > far)
                            away_since = (away_since or now) if away else None
                            dwell_ok = now - mode_t0 > WAIST_DWELL_S
                            reason = None
                            if abs(b_rel) > urgent:
                                reason = "far"
                            elif dwell_ok and abs(b_rel) > far:
                                reason = "off-centre"
                            elif dwell_ok and away_since and now - away_since > AWAY_HOLD_S:
                                reason = "walking away"
                            elif dwell_ok and abs(q_target) > lim - math.radians(3):
                                reason = "waist limit"
                            if reason:
                                handoffs += 1
                                away_since = None
                                set_mode("RETURN", now)
                                log("%5.1fs hand-off to legs (%s): target %+.0f deg off the pelvis, moving %+.0f deg/s, "
                                    "waist %+.0f deg" % (now - t_start, reason, math.degrees(b_rel), math.degrees(omega),
                                                         math.degrees(q_meas)))
                    else:
                        away_since = None
                        if now - last_seen < center_after_s:
                            state = "LOST"
                        else:
                            state = "CENTER"
                            v_cmd = clamp(kp_ret * (0.0 - q_target), -vret, vret)
                elif mode == "RETURN":                     # waist back to 0 under our control (fast, short)
                    state = "RETURN"
                    a_lim = RETURN_A
                    v_cmd = clamp(5.0 * (0.0 - q_target), -RETURN_V, RETURN_V)
                    if (abs(q_target) < math.radians(1.5) and abs(q_meas) < math.radians(4)) or now - mode_t0 > 1.5:
                        set_mode("FADE", now)
                elif mode == "FADE":                       # arm_sdk weight 1 -> 0
                    state = "FADE"
                    weight = max(0.0, 1.0 - (now - mode_t0) / FADE_S)
                    if weight <= 0.0:
                        set_mode("LEGS", now)               # publishing stops after this tick's weight-0 message
                        calm_since, hold_active, legs_moving = None, False, True
                elif mode == "LEGS":                       # legs own the robot, arm_sdk silent
                    body_rate = st.imu_state.gyroscope[2]
                    if fresh or recently_seen:
                        state = "LEGS" if fresh else "LEGS-P"
                        # steer on where the target will be relative to the pelvis once the command takes effect
                        b_pred = b_rel + (omega - body_rate) * LEGS_LEAD_S
                        # hysteresis: stop inside the small zone, restart only on a clear offset or motion
                        if legs_moving:
                            legs_moving = not (abs(b_pred) < math.radians(LEGS_STOP_DEG) and abs(omega) < LEGS_STOP_OMEGA)
                        else:
                            legs_moving = abs(b_rel) > math.radians(LEGS_START_DEG) or abs(omega) > LEGS_START_OMEGA
                        if legs_moving:
                            ff_legs = omega if abs(omega) > FF_MIN_OMEGA_LEGS else 0.0
                            vyaw = clamp(ff_legs + args.k_body * b_pred, -args.vyaw_max, args.vyaw_max)
                            if abs(vyaw) < VYAW_MIN:      # below this the robot marches instead of turning
                                vyaw = math.copysign(VYAW_MIN, vyaw if vyaw != 0.0 else b_pred)
                    elif now - last_seen < SEARCH_GIVEUP_S:
                        # walked out of view: sweep towards where it went until the camera sees it again,
                        # at most SEARCH_SWEEP_DEG past the predicted position
                        state = "SEARCH"
                        aim_base = bearing_w + omega * PREDICT_S
                        if search_dir == 0:
                            rel0 = wrap(aim_base - yaw_now)
                            search_dir = (1 if rel0 > 0 else -1) if abs(rel0) > math.radians(LEGS_STOP_DEG) else \
                                (1 if omega > 0 else -1)
                        if wrap(yaw_now - aim_base) * search_dir < math.radians(SEARCH_SWEEP_DEG):
                            vyaw = search_dir * SEARCH_V
                    else:
                        state = "LEGS-L"
                    if fresh:
                        search_dir = 0
                    if blocked and vyaw * body > 0:
                        vyaw = 0.0
                    # odometry position hold (body frame) - only while turning, with a divergence guard
                    was_holding = hold_active
                    hold_active = (hold_on and vyaw != 0.0 and anchor is not None and odom is not None
                                   and off_spot > HOLD_DB)
                    if hold_active:
                        if not was_holding:
                            hold_ref = off_spot
                        hold_ref = min(hold_ref, off_spot)
                        if off_spot > hold_ref + HOLD_DIVERGE:
                            hold_on, hold_active = False, False
                            log("%5.1fs position hold disabled: error grew %.0f -> %.0f cm while holding" % (
                                now - t_start, hold_ref * 100, off_spot * 100))
                    if hold_active:
                        c, s = math.cos(odom[2]), math.sin(odom[2])
                        vx = clamp(HOLD_K * (c * ex_w + s * ey_w), -HOLD_VMAX, HOLD_VMAX)
                        vy = clamp(HOLD_K * (-s * ex_w + c * ey_w), -HOLD_VMAX, HOLD_VMAX)
                    # back to the waist when the person stands still near the centre
                    # (or: target lost and the search has reached its aim / given up -> waist takes over, then centres)
                    calm = (fresh and abs(b_rel) < math.radians(CALM_DEG) and abs(omega) < CALM_OMEGA) or \
                           (not recently_seen and vyaw == 0.0)
                    if calm and vyaw == 0.0:
                        calm_since = calm_since or now
                    else:
                        calm_since = None
                    if calm_since and now - calm_since > CALM_S and leg_dq < LEG_STILL_DQ:
                        q0 = {j: st.motor_state[j].q for j in UPPER}   # hold the pose the robot has now
                        q_target, v, weight, publishing = q_meas, 0.0, 0.0, True
                        vx = vy = vyaw = 0.0
                        set_mode("ENGAGE", now)
                elif mode == "ENGAGE":                     # arm_sdk weight 0 -> 1, then waist tracking again
                    state = "ENGAGE"
                    weight = min(1.0, (now - mode_t0) / ENGAGE_S)
                    if weight >= 1.0:
                        set_mode("WAIST", now)
                stats[state] += 1
            elif phase == "center":
                state = "STOPPING"
                v_cmd = clamp(kp_ret * (0.0 - q_target), -vret, vret)
                if (abs(q_target) < math.radians(0.3) and abs(v) < 0.01) or now - phase_t0 > 6.0:
                    phase, phase_t0, w_start = "ramp_out", now, weight
            elif phase == "ramp_out":
                state = "RAMP_OUT"
                weight = max(0.0, w_start * (1.0 - (now - phase_t0) / RAMP_OUT_S))
                if weight <= 0.0:
                    break

            legs.command(vx, vy, vyaw, now)

            # ---- waist target: integrate while we own the waist, otherwise follow the measured joint
            if publishing:
                v += clamp(v_cmd - v, -a_lim * DT, a_lim * DT)
                q_target += v * DT
                if abs(q_target) > lim:
                    q_target, v = math.copysign(lim, q_target), 0.0
                send(weight, q_target)
                if phase == "track" and mode == "LEGS":
                    publishing = False                 # FADE just finished: last message had weight 0
            else:
                q_target, v = q_meas, 0.0

            if now >= next_status:
                log("%5.1fs %-8s w=%.2f waist tgt=%+5.1f q=%+5.1f | target rel=%+6.1f %+4.0fdeg/s | body=%+6.1f "
                    "vyaw=%+.2f v=(%+.2f,%+.2f) spot %4.1fcm | %s" % (
                        now - t_start, state, weight, math.degrees(q_target), math.degrees(q_meas), math.degrees(b_rel),
                        math.degrees(omega), math.degrees(body), vyaw, vx, vy, off_spot * 100,
                        det_line(res, last_seen, now)))
                next_status += 0.5
            if args.preview_every > 0 and now >= next_prev:
                b64 = vision.preview_b64()
                if b64:
                    log("PREVIEW_JPEG %d %s" % (n_prev, b64))
                    n_prev += 1
                next_prev += args.preview_every

            next_tick += DT
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.perf_counter()
    except BaseException as e:  # noqa: BLE001 - any failure -> legs stop + fast release
        for sig in STOP_SIGNALS:
            signal.signal(sig, signal.SIG_IGN)
        legs.stop_now()
        abort_reason = repr(e)
        log("ABORT:", abort_reason, "-> legs stopped, releasing over %.1f s" % ABORT_RAMP_S)
        if publishing:
            w0, n = weight, int(ABORT_RAMP_S / DT)
            for k in range(1, n + 1):
                send(w0 * (1 - k / n), q_target)
                time.sleep(DT)
    finally:
        for sig in STOP_SIGNALS:
            signal.signal(sig, signal.SIG_IGN)
        legs.close()
        if publishing:
            for _ in range(10):
                send(0.0, q_target)
                time.sleep(DT)
        log("legs stopped, arm_sdk released (weight=0)" if not shadow else "shadow run finished (nothing was sent)")

    total = max(sum(stats.values()), 1)
    log("DONE | aborted: %s | sign check: %s | hand-offs to legs %d | body rotation %+.1f..%+.1f deg | max off spot "
        "%.1f cm | leg cmds sent %d, ok %d, failed %d%s" % (
            abort_reason, "OK" if sign_ok and not shadow else ("assumed (shadow)" if shadow else "not reached"),
            handoffs, math.degrees(body_min), math.degrees(body_max), max_off_spot * 100,
            legs.sent, legs.acks, legs.fails, (", rpc %.0f ms max" % max(legs.lat_ms)) if legs.lat_ms else ""))
    log("time share: " + "  ".join("%s %.0f%%" % (k, 100.0 * n / total) for k, n in stats.most_common()))
    lat = estimate_cam_latency(lat_samples, head_log, vision.f_px)
    if lat and math.sqrt(lat[1]) < 3.0:
        log("camera latency estimate: %d ms (rms %.1f px over %d moving frames; --cam-lat is %.0f ms)" % (
            lat[0], math.sqrt(lat[1]), lat[2], cam_lat * 1000))
    elif lat:
        log("camera latency estimate: unreliable (best %d ms but rms %.1f px - camera sways while stepping)" % (
            lat[0], math.sqrt(lat[1])))
    else:
        log("camera latency estimate: not enough camera motion")


# ----------------------------------------------------------------------------- main
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dry-run", action="store_true", help="camera + detection only, robot untouched")
    p.add_argument("--shadow", action="store_true", help="read robot state, run all logic, send NOTHING")
    p.add_argument("--duration", type=float, default=40.0, help="tracking time, s")
    p.add_argument("--limit-deg", type=float, default=45.0, help="waist yaw range +-deg")
    p.add_argument("--kp", type=float, default=2.5, help="waist bearing P gain, 1/s")
    p.add_argument("--vmax-deg", type=float, default=60.0, help="max waist speed, deg/s")
    p.add_argument("--amax", type=float, default=4.0, help="max waist accel, rad/s^2")
    p.add_argument("--deadband-deg", type=float, default=1.5)
    p.add_argument("--invert", action="store_true", help="flip steering sign")
    p.add_argument("--no-body-turn", action="store_true", help="waist only, never move the legs")
    p.add_argument("--turn-on-deg", type=float, default=28.0, help="hand off to the legs when the target is this far off")
    p.add_argument("--k-body", type=float, default=1.2, help="leg turn rate = target angular velocity + k * angle, 1/s")
    p.add_argument("--vyaw-max", type=float, default=0.6, help="max leg turn rate, rad/s")
    p.add_argument("--body-limit-deg", type=float, default=170.0, help="max body rotation from start, +-deg")
    p.add_argument("--no-hold", action="store_true", help="no odometry position hold while turning")
    p.add_argument("--cam-lat", type=float, default=0.06, help="camera latency used to align frames with state, s")
    p.add_argument("--device", default="auto")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--fourcc", default="YUYV", help="YUYV or MJPG")
    p.add_argument("--hfov-deg", type=float, default=None,
                   help="horizontal FOV; default: 75 for the webcam (measured), 69.4 for the RealSense")
    p.add_argument("--h-lo", type=int, default=8, help="red hue upper bound of the low band (0..h_lo)")
    p.add_argument("--h-hi", type=int, default=170, help="red hue lower bound of the high band (h_hi..180)")
    p.add_argument("--s-min", type=int, default=140, help="min saturation (120 picked up skin under warm light)")
    p.add_argument("--v-min", type=int, default=70)
    p.add_argument("--min-area", type=float, default=0.01, help="min blob area, fraction of frame")
    p.add_argument("--smooth", type=float, default=0.5, help="EMA alpha for blob centre (1 = no smoothing)")
    p.add_argument("--preview-every", type=float, default=0.0, help="emit annotated JPEG (base64) every N s")
    args = p.parse_args()

    for sig in STOP_SIGNALS:
        signal.signal(sig, lambda *_: STOP.set())

    dev = find_color_device() if args.device == "auto" else args.device
    if dev is None:
        log("ABORT: no camera found")
        return
    cam = Camera(dev, args.width, args.height, args.fps, args.fourcc)
    cam.start()
    t0 = time.time()
    while cam.latest()[0] is None and time.time() - t0 < 5.0:
        time.sleep(0.05)
    frame = cam.latest()[0]
    if frame is None:
        log("ABORT: no frames from %s" % dev)
        cam.stop()
        return
    if args.hfov_deg is None:
        is_rs = "RealSense" in dev or "RealSense" in subprocess.run(
            ["v4l2-ctl", "-d", dev, "--info"], capture_output=True, text=True).stdout
        args.hfov_deg = 69.4 if is_rs else 75.0   # webcam value fitted from waist-rotation frames
    log("camera %s: %dx%d, HFOV %.1f deg" % (dev, frame.shape[1], frame.shape[0], args.hfov_deg))

    det = RedDetector(args.h_lo, args.h_hi, args.s_min, args.v_min, args.min_area)
    vision = Vision(cam, det, args.hfov_deg, args.smooth)
    vision.start()
    try:
        if args.dry_run:
            run_dry(args, vision)
        else:
            run_robot(args, vision)
    finally:
        vision.stop()
        cam.stop()


if __name__ == "__main__":
    main()
