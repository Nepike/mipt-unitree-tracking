"""Target heading in the IMU (world) frame and its angular velocity."""
import collections
import math

from .interfaces import clamp, wrap


class TargetEstimator:
    """Folds timestamped pelvis-frame bearings into a world heading plus an angular velocity (EMA).

    World heading = pelvis IMU yaw at the capture time + bearing. The yaw comes from a short history recorded
    every control tick, so the robot turning between capture and processing does not matter.
    """

    def __init__(self, params):
        self.p = params
        self.hist = collections.deque(maxlen=150)   # (t, pelvis yaw, waist yaw): last 3 s at 50 Hz
        self.default = (0.0, 0.0, 0.0)
        self.pending = None         # newest point not yet taken in: (t, bearing, edge, distance)
        self.obs = None             # latest point taken in
        self.last_seen = None       # its capture time
        self.bearing_w = None       # target heading, IMU frame, at last_det_t
        self.last_det_t = None      # capture time of the last point folded in
        self.omega = 0.0            # target angular velocity, rad/s
        self.distance = None        # m, last known

    def observe(self, t, bearing, edge=False, distance=None):
        """Target seen at capture time t: bearing in the pelvis frame (rad, + = left). edge: cut off by the image
        border (its centre is unreliable for the velocity). distance: horizontal, m, if known."""
        if (self.pending is not None and t <= self.pending[0]) or (self.last_seen is not None and t <= self.last_seen):
            return                  # duplicate or out of order
        self.pending = (t, bearing, edge, distance)

    def accept(self, now):
        """Take the newest point in. False if it was too old to use (dropped)."""
        if self.pending is None:
            return True
        o, self.pending = self.pending, None
        if now - o[0] > self.p.max_target_age:
            return False
        self.obs, self.last_seen = o, o[0]
        return True

    def age(self, now):
        return math.inf if self.last_seen is None else now - self.last_seen

    def record(self, now, yaw, waist):
        if not self.hist:
            self.default = (now, yaw, waist)
        self.hist.append((now, yaw, waist))

    def _row(self, t):
        best = None
        for row in reversed(self.hist):
            if best is None or abs(row[0] - t) < abs(best[0] - t):
                best = row
            if row[0] < t:
                break
        return best or self.default

    def yaw_at(self, t):
        return self._row(t)[1]

    def head_at(self, t):
        """Camera (torso) heading = pelvis yaw + waist yaw."""
        row = self._row(t)
        return row[1] + row[2]

    def update(self, allow_omega, legs):
        """Fold in the latest point once. allow_omega: camera not accelerating; legs: stepping (noisier).
        Returns (t, world heading) of the point folded in, or None."""
        if self.obs is None or self.obs[0] == self.last_det_t:
            return None
        t, bearing, edge, distance = self.obs
        b_new = self.yaw_at(t) + bearing
        jump = self.bearing_w is not None and abs(wrap(b_new - self.bearing_w)) > math.radians(self.p.jump_deg)
        # not updated while the camera accelerates or the target is cut off by the image border
        if self.bearing_w is not None and self.last_det_t is not None and 0.02 < t - self.last_det_t < 0.5 \
                and not jump:
            if allow_omega and not edge:
                w_inst = wrap(b_new - self.bearing_w) / (t - self.last_det_t)
                a = self.p.omega_alpha_legs if legs else self.p.omega_alpha_waist
                self.omega = clamp((1 - a) * self.omega + a * w_inst, -self.p.omega_max, self.p.omega_max)
        else:
            self.omega = 0.0
        self.bearing_w, self.last_det_t = b_new, t
        if distance is not None:
            self.distance = distance
        return t, b_new
