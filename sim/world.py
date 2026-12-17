"""Virtual G1, torso camera and person for the offline simulation, in virtual time (no threads, no sleeping).

The virtual robot reproduces what was measured on the real G1 (docs/robot-notes.md):

  * the waist follows rt/arm_sdk (~80 ms lag); without arm_sdk Unitree's controller pulls it back to 0
  * loco velocity commands take effect after 0.25 s and are IGNORED while rt/arm_sdk weight > 0
  * the turn rate is ~0.7x the command; commands below 0.3 rad/s are executed sluggishly (marching)
  * a small translation command without turning is not executed: the robot marches in place and the
    odometry drifts (~3 cm/s)
  * turning in place walks the robot slightly forward
  * the camera (75 deg HFOV) sits on the torso, takes frames at a fixed rate, delivers them after a fixed
    latency; image noise grows while the robot steps
"""
import collections
import math
import random

HFOV = math.radians(75.0)
F_PX = 320 / math.tan(HFOV / 2)         # 640 px wide


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def walk(points):
    """Person's world bearing (deg, + = left of the robot's start heading) as a piecewise-linear walk over time."""
    def f(t):
        for (t0, d0), (t1, d1) in zip(points, points[1:]):
            if t0 <= t < t1:
                return math.radians(d0 + (d1 - d0) * (t - t0) / (t1 - t0))
        return math.radians(points[-1][1])
    return f


class World:
    """person: world time -> person's bearing (rad). fps / latency / drop: camera + detector frame rate, delay
    from capture to result, share of frames without a detection. distance: person's distance (m).
    mirrored: the camera image is mirrored (wrong sign). off_torso: the camera does not turn with the waist."""

    def __init__(self, person, seed=1, fps=12.0, latency=0.06, drop=0.0, distance=2.0, mirrored=False,
                 off_torso=False):
        self.person, self.mirrored, self.off_torso = person, mirrored, off_torso
        self.drop, self.distance = drop, distance
        self.rng = random.Random(seed)
        self.fsm = 801                                  # FSM id the loco service reports
        self.keys = 0                                   # remote buttons held
        self.ext_w = 0.0                                # rt/arm_sdk weight of another node (it holds the waist at 0)
        self.ext_since = None
        self.t = 0.0
        # robot
        self.q = self.yaw = self.rate = 0.0             # waist yaw, pelvis yaw, pelvis yaw rate
        self.yaw_min = self.yaw_max = 0.0               # pelvis yaw range so far (unwrapped)
        self.w = self.qc = 0.0                          # last arm_sdk weight and waist command
        self.arm_t = -1e9                               # time of the last arm_sdk message
        self.x = self.y = self.vxb = self.vyb = 0.0     # true position, body-frame velocity
        self.ox = 0.0                                   # odometry drift
        self.cmdq = collections.deque()                 # (time it takes effect, (vx, vy, vyaw), duration)
        self.cmd, self.cmd_until = (0.0, 0.0, 0.0), 0.0
        self.marching = False
        self.odom, self.odom_t = (0.0, 0.0, 0.0), -1.0  # rt/lf/odommodestate sample (20 Hz)
        # what the robot was told
        self.leg_cmd_times = []                         # times of non-zero SetVelocity calls
        self.blocked_cmds = 0                           # ... made while our own arm_sdk was engaged
        self.foreign_cmds = 0                           # ... made while another node held arm_sdk (after 0.1 s)
        self.arm_log = []                               # (t, weight) of our rt/arm_sdk messages
        # camera
        self.period, self.latency = 1.0 / fps, latency
        self.next_cap = 0.0
        self.prev_cap = None                            # (t, camera heading) of the previous frame
        self.frames = collections.deque()               # captured, not yet delivered
        self.seen_err = []                              # |target angle off the image centre| per detection, rad

    # ---------------------------------------------------------------------------------------- commands
    def own_engaged(self):
        return self.w > 1e-6 and self.t - self.arm_t < 0.2

    def arm_engaged(self):
        """Any rt/arm_sdk weight > 0: the loco controller ignores velocity commands."""
        return self.own_engaged() or self.ext_w > 0

    def send_arm(self, weight, waist_q):
        self.w, self.qc, self.arm_t = weight, waist_q, self.t
        self.arm_log.append((self.t, weight))

    def send_legs(self, vx, vy, vyaw, duration):
        if abs(vx) + abs(vy) + abs(vyaw) > 1e-6:
            self.leg_cmd_times.append(self.t)
            if self.own_engaged():
                self.blocked_cmds += 1
            if self.ext_w > 0 and self.t - self.ext_since > 0.1:
                self.foreign_cmds += 1
        self.cmdq.append((self.t + 0.25, (vx, vy, vyaw), duration))

    def set_ext(self, weight):
        """Another node (ArmControl) starts / stops publishing to rt/arm_sdk."""
        if weight > 0 and self.ext_w <= 0:
            self.ext_since = self.t
        self.ext_w = weight

    # ---------------------------------------------------------------------------------------- time
    def advance(self, dt, step=0.004):
        end = self.t + dt
        while self.t < end - 1e-9:
            h = min(step, end - self.t)
            self.t += h
            self._physics(h)
            if self.t >= self.next_cap - 1e-9:
                self._capture()
                self.next_cap += self.period
            if self.t - self.odom_t >= 0.05 - 1e-9:
                self.odom, self.odom_t = (self.x + self.ox, self.y, wrap(self.yaw)), self.t

    def _physics(self, dt):
        now = self.t
        if self.ext_w > 0:
            self.q += (0 - self.q) * min(1, dt / 0.08)
        elif self.own_engaged():
            self.q += (self.w * self.qc - self.q) * min(1, dt / 0.08)
        else:
            self.q += (0 - self.q) * min(1, dt / 0.15)
        while self.cmdq and self.cmdq[0][0] <= now:
            _, c, dur = self.cmdq.popleft()
            self.cmd, self.cmd_until = c, now + dur
        vx, vy, vyaw = self.cmd if (now < self.cmd_until and not self.arm_engaged()) else (0.0, 0.0, 0.0)
        marching = abs(vyaw) < 0.05 and 0 < math.hypot(vx, vy) < 0.3     # small pure translation: no motion
        if marching:
            vx = vy = 0.0
            self.ox += 0.03 * dt                                         # odometry drifts while marching
        eff = vyaw * (0.7 if abs(vyaw) >= 0.3 else 0.25)                 # sluggish small turn commands
        self.marching = marching or 0 < abs(vyaw) < 0.3
        self.rate += (eff - self.rate) * min(1, dt / 0.3)
        self.yaw += self.rate * dt
        self.yaw_min, self.yaw_max = min(self.yaw_min, self.yaw), max(self.yaw_max, self.yaw)
        drift = 0.06 * abs(self.rate) / 0.4                              # turning in place walks forward a bit
        self.vxb += (vx + drift - self.vxb) * min(1, dt / 0.3)
        self.vyb += (vy - self.vyb) * min(1, dt / 0.3)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * self.vxb - s * self.vyb) * dt
        self.y += (s * self.vxb + c * self.vyb) * dt

    def legs_dq(self):
        """Leg joint speed as seen in rt/lowstate: high while stepping."""
        return abs(self.rate) * 5 + math.hypot(self.vxb, self.vyb) * 10 + (2.0 if self.marching else 0.0)

    # ---------------------------------------------------------------------------------------- camera
    def head(self):
        return self.yaw + (0.0 if self.off_torso else self.q)

    def _capture(self):
        t, head = self.t, self.head()
        stepping = abs(self.rate) > 0.05
        frame = dict(t_cap=t, t_arr=t + self.latency, flow=None, det=None)
        if self.prev_cap is not None:       # global background shift since the previous frame (+ = content right)
            dx = (-1 if self.mirrored else 1) * F_PX * wrap(head - self.prev_cap[1]) + self.rng.gauss(0, 0.1)
            frame["flow"] = (self.prev_cap[0], t, dx, 0.9)
        th = wrap(self.person(t) - head) + self.rng.gauss(0, math.radians(1.0 if stepping else 0.3))
        if abs(th) < HFOV / 2 and not (self.drop > 0 and self.rng.random() < self.drop):
            # th_img: angle the image shows, + = left; mount: camera heading relative to the pelvis
            frame["det"] = dict(th_img=-th if self.mirrored else th, edge=abs(th) > math.radians(34),
                                mount=head - self.yaw, dist=self.distance)
            self.seen_err.append(abs(th))
        self.prev_cap = (t, head)
        self.frames.append(frame)

    def delivered(self):
        """Frames whose processing has finished by now, oldest first."""
        out = []
        while self.frames and self.frames[0]["t_arr"] <= self.t + 1e-9:
            out.append(self.frames.popleft())
        return out
