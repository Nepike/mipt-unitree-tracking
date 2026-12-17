"""Leg command stream and odometry position hold."""
import math

from .interfaces import clamp


class LegCommandStream:
    """Decides which SetVelocity calls to make (v1 LegTurner.command / stop_now).

    A turn command lasts leg_cmd_duration and is refreshed every leg_refresh_s, or at once when it starts or
    changes direction. A stop is sent once. If the calls stop for any reason, the robot stops by itself.
    """

    def __init__(self, params):
        self.p = params
        self.active = False
        self.cur_vyaw = 0.0
        self.last_sent = 0.0

    def command(self, vx, vy, vyaw, now):
        """The call to make now for the wanted velocity, or None."""
        if abs(vx) < 1e-3 and abs(vy) < 1e-3 and abs(vyaw) < 1e-3:
            if self.active:
                self.active, self.cur_vyaw, self.last_sent = False, 0.0, now
                return (0.0, 0.0, 0.0, self.p.leg_stop_duration)
            return None
        flip = abs(vyaw) > 1e-3 and abs(self.cur_vyaw) > 1e-3 and (vyaw > 0) != (self.cur_vyaw > 0)
        if not self.active or flip or now - self.last_sent >= self.p.leg_refresh_s:
            self.active, self.cur_vyaw, self.last_sent = True, vyaw, now
            return (vx, vy, vyaw, self.p.leg_cmd_duration)
        return None

    def stop_now(self):
        self.active, self.cur_vyaw = False, 0.0
        return (0.0, 0.0, 0.0, self.p.leg_stop_duration)


class PositionHold:
    """vx/vy that bring the robot back to its start spot (odometry), only while the legs are turning.

    Turning in place walks the G1 forward/sideways (~13 cm per 40 deg); with the hold ~4 cm. Pure translation
    commands are ignored by the loco controller, so the hold only acts during turns. If the error grows by
    hold_diverge while holding (odometry drifting), the hold is switched off for the rest of the session.
    """

    def __init__(self, params, anchor, log):
        self.p = params
        self.anchor = anchor                # (x, y) at the start, or None without odometry
        self.on = anchor is not None and params.position_hold
        self.active = False
        self.ref = 0.0
        self.log = log
        self.just_disabled = False          # set on the tick the hold gave up

    def error(self, odom):
        """(ex, ey, distance): start spot minus current position, world frame. Zeros without odometry."""
        if self.anchor is None or odom is None:
            return 0.0, 0.0, 0.0
        ex, ey = self.anchor[0] - odom.x, self.anchor[1] - odom.y
        return ex, ey, math.hypot(ex, ey)

    def reset(self):
        self.active = False

    def command(self, turning, odom, ex, ey, off_spot, t_rel):
        """(vx, vy) in the body frame for this tick. t_rel: session time for the log."""
        p = self.p
        was_holding = self.active
        self.active = self.on and turning and odom is not None and off_spot > p.hold_db
        if self.active:
            if not was_holding:
                self.ref = off_spot
            self.ref = min(self.ref, off_spot)
            if off_spot > self.ref + p.hold_diverge:
                self.on = self.active = False
                self.just_disabled = True
                self.log("%5.1fs position hold disabled: error grew %.0f -> %.0f cm while holding" % (
                    t_rel, self.ref * 100, off_spot * 100))
        if not self.active:
            return 0.0, 0.0
        c, s = math.cos(odom.yaw), math.sin(odom.yaw)
        return (clamp(p.hold_k * (c * ex + s * ey), -p.hold_vmax, p.hold_vmax),
                clamp(p.hold_k * (-s * ex + c * ey), -p.hold_vmax, p.hold_vmax))
