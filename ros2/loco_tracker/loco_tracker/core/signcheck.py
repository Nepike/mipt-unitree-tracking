"""Runtime check that the target points have the right sign.

A mirrored axis in the CV node (for example y with the wrong sign) turns tracking into positive feedback: the
robot turns away from the person, and the search finishes the job. v1 checked this with the background shift in
the camera frames; the node has no frames, only points.

From points alone a wrong sign looks like a person walking at twice the robot's turn rate, so the check only
decides in a clear situation: the camera rests, the target stands still off the camera axis, then the camera
turns (because of that offset). A standing target keeps its world heading; with a wrong sign the reported
heading moves with the turn by twice its amount. Once passed, the sign counts as verified for the session.
A person who starts walking in the direction of the turn at the same moment can cause a false trip; a person
who starts walking first makes the check give up (inconclusive).
"""
import math

from .interfaces import wrap


class SignCheck:
    def __init__(self, params):
        self.p = params
        self.reset()

    def reset(self):
        self.armed = None           # (t0, heading0, omega0, camera heading0) taken while at rest
        self.recent = []            # (t, world heading) of recent points
        self.new_session()

    def new_session(self):
        """The sign counts as unverified again; an arming made while idle is kept (the first turn decides)."""
        self.verified = False
        self.result = None          # last decision: (ok, text)

    def on_point(self, t, b_w, omega, head_at):
        """A point was folded in. Returns None, or (True, text) when verified, or (False, text) for RUNAWAY."""
        p = self.p
        self.recent = [r for r in self.recent if r[0] >= t - p.tc_rest_s] + [(t, b_w)]
        if self.verified:
            return None
        h = head_at(t)
        if abs(wrap(h - head_at(t - p.tc_rest_s))) < math.radians(p.tc_rest_deg):
            # camera at rest: (re)arm if the target stands still off the camera axis, otherwise give up;
            # a single point in the window (missed frames) says nothing: keep the arming as it is
            if len(self.recent) < 2:
                return None
            spread = max(abs(wrap(b - self.recent[0][1])) for _, b in self.recent)
            static = spread < math.radians(p.tc_static_deg) and abs(omega) < p.tc_static_omega
            off_axis = abs(wrap(b_w - h)) > math.radians(p.tc_min_offset_deg)
            self.armed = (t, b_w, omega, h) if static and off_axis else None
            return None
        if self.armed is None:
            return None
        t0, b0, w0, h0 = self.armed
        if t - t0 > p.tc_window_s:
            self.armed = None
            return None
        turn = wrap(h - h0)
        moved = wrap(b_w - b0 - w0 * (t - t0))      # target heading change not explained by its own motion
        if abs(turn) < math.radians(p.tc_rest_deg):
            if abs(moved) > math.radians(p.tc_static_deg):
                self.armed = None                    # the target moved before the camera did: inconclusive
            return None
        if abs(turn) < math.radians(p.tc_deg):
            return None
        self.armed = None
        text = "camera turned %+.1f deg, target heading moved %+.1f deg" % (math.degrees(turn), math.degrees(moved))
        if moved * math.copysign(1.0, turn) > p.tc_ratio * abs(turn):
            self.result = (False, text + " with it: wrong sign of the target points (mirrored axis in the CV?)")
        else:
            self.verified = True
            self.result = (True, text + ": sign OK")
        return self.result
