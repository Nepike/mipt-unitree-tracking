"""LocoTracker control core: turns the robot towards a target point with the waist and/or the legs.

No ROS, no Unitree SDK, no camera, no clock: the caller (robot process, simulation) owns the I/O and passes the
time in. The tracker lives as long as the node; tracking sessions are switched on and off with enable/disable.

    tr = Tracker(Params(...), log=print)
    every params.dt seconds, always (also while idle):
        tr.observe(t, bearing, distance=d)     # for each target point that arrived since the last tick
        out = tr.step(now, state, odom, fsm=(fsm_id, t_read), arm_ext=w, arm_busy=b)
        publish out.arm to rt/arm_sdk unless None; make the out.legs SetVelocity calls in order;
        report out.events on loco/error
    tr.enable() / tr.disable() / tr.set_use_waist(on) / tr.set_home()   -> (ok, message), between ticks
    tr.status()                                                        -> dict for loco/status

`bearing` is the target direction in the pelvis frame (base_link) at capture time t: atan2(y, x) of
cv/rector_pos, rad, + = left. Its world heading is the IMU yaw at time t plus the bearing, so the robot turning
between capture and processing does not matter. `arm_ext` is the largest rt/arm_sdk weight another node
published during the last moments (0 if nobody): any weight > 0 makes the loco controller ignore the legs.
`arm_busy`: another node publishes to rt/arm_sdk at all (even weight 0): then we must not take the waist, two
publishers would fight. `fsm` is the latest FSM id read by the loco process.

Phases: idle -> [ramp_in] -> track -> [center -> ramp_out] -> release -> idle
                         any of them -> abort -> release -> fault          (safety trip; enable() again to go on)
Modes inside track: WAIST -> RETURN -> FADE -> LEGS -> ENGAGE -> WAIST, and YIELD (another node took rt/arm_sdk:
fast release) -> LEGS. Without the waist (use_waist False, the default) a session starts in LEGS and stays there.
The waist/legs logic is that of the v1 tracker, see docs/how-it-works.md and docs/ros2-node.md.
"""
import collections
import math

from .estimator import TargetEstimator
from .g1 import FSM_WALK, LEGS, UPPER, WAIST_YAW
from .interfaces import ArmCommand, HardAbort, Output, clamp, wrap
from .legs import LegCommandStream, PositionHold
from .params import Params
from .safety import check_safety
from .signcheck import SignCheck

ACTIVE = ("ramp_in", "track", "center", "ramp_out", "abort", "release")


class Tracker:
    def __init__(self, params=None, log=None):
        self.p = params if params is not None else Params()
        self.log = log if log is not None else (lambda *_: None)
        p = self.p
        self.lim = math.radians(p.limit_deg)
        self.vmax = math.radians(p.vmax_deg)
        self.deadband = math.radians(p.deadband_deg)
        self.far = math.radians(p.turn_on_deg)
        self.urgent = self.far + math.radians(p.urgent_extra_deg)
        self.body_lim = math.radians(p.body_limit_deg)

        self.phase = "idle"
        self.mode, self.mode_t0 = "-", 0.0
        self.state = "IDLE"                 # detailed label (status line, time share)
        self.use_waist = p.use_waist
        self.home = None                    # pelvis yaw the body limit counts from
        self._home_request = False
        self.body = 0.0                     # pelvis rotation from home, unwrapped (rad)
        self._last_yaw = None
        self.est = TargetEstimator(p)       # lives across sessions: the status shows the target also while idle
        self.legs = LegCommandStream(p)
        self.sign = SignCheck(p)
        self.hold = PositionHold(p, None, self.log)
        self.last_error = ""
        self._in = None                     # latest inputs: (now, state, odom, fsm, arm_ext, arm_busy)
        self._out = Output()
        self.weight, self.q_target, self.v = 0.0, 0.0, 0.0
        self.publishing = False             # we publish to rt/arm_sdk (also while the weight ramps)
        self.b_rel = 0.0                    # target relative to the pelvis, now (rad)
        self.vx = self.vy = self.vyaw = 0.0
        self.t_start = 0.0
        self.stop_requested = False
        self.abort_reason = None
        self.stats = collections.Counter()
        self.handoffs = 0
        self.body_min = self.body_max = 0.0
        self.max_off_spot = 0.0

    # ------------------------------------------------------------------------------------------------ inputs
    def observe(self, t, bearing, edge=False, distance=None):
        """Target seen at capture time t: bearing in the pelvis frame, rad, + = left. edge: touches the image
        border (unreliable for the velocity). distance: horizontal distance in m, if known."""
        self.est.observe(t, bearing, edge, distance)

    def step(self, now, st, odom=None, fsm=None, arm_ext=0.0, arm_busy=None):
        """One control tick. st: latest RobotState (None if none yet); odom: Odom or None; fsm: (id, t_read) or
        None; arm_ext: rt/arm_sdk weight from other nodes; arm_busy: other nodes publish to rt/arm_sdk at all
        (default: arm_ext > 0). Returns what to send."""
        out = self._out = Output()
        busy = arm_ext > 0.0 if arm_busy is None else bool(arm_busy)
        self._in = (now, st, odom, fsm, arm_ext, busy)
        if st is not None:
            yaw = st.rpy[2]
            if self.home is None or self._home_request:
                self.home, self._home_request, self.body = yaw, False, 0.0
            elif self._last_yaw is not None:
                self.body += wrap(yaw - self._last_yaw)
            self._last_yaw = yaw
            self.est.record(now, yaw, st.q[WAIST_YAW])
        if self.phase in ("idle", "fault"):
            self._idle_tick(now, st)
        elif self.phase in ("abort", "release"):
            self._wind_down(out)
        else:
            try:
                self._tick(now, st, odom, fsm, arm_ext, busy, out)
            except HardAbort as e:
                self._begin_abort(e.code, e.text, out)
            except Exception as e:          # noqa: BLE001 - a bug in the logic: same safe release
                self._begin_abort("INTERNAL", "%s: %s" % (type(e).__name__, e), out)
        return out

    # ------------------------------------------------------------------------------------------------ commands
    @property
    def active(self):
        return self.phase in ACTIVE

    @property
    def arm_owned(self):
        return self.active and self.publishing

    def enable(self):
        """Start tracking. (ok, message); the message starts with an error code when refused."""
        p = self.p
        if self.phase in ("ramp_in", "track"):
            return True, "already tracking"
        if self.active:
            return False, "STOPPING: still stopping, try again in a moment"
        if self._in is None or self._in[1] is None:
            return False, "NO_LOWSTATE: no robot state yet"
        now, st, odom, fsm, arm_ext, busy = self._in
        if now - st.t > p.stale_state_s:
            return False, "NO_LOWSTATE: robot state is %.0f ms old" % ((now - st.t) * 1000)
        if fsm is None or now - fsm[1] > p.fsm_max_age:
            return False, "LOCO_WORKER: no FSM reading from the loco process"
        if fsm[0] != FSM_WALK:
            return False, "FSM_NOT_801: robot is in FSM %s, need %d (walking mode from the remote)" % (fsm[0], FSM_WALK)
        if not self.use_waist and not p.legs_enabled:
            return False, "NOTHING_TO_MOVE: waist not allowed and legs disabled"
        if self.use_waist and busy:
            return False, "ARM_SDK_BUSY: another node publishes to rt/arm_sdk (weight %.2f)" % arm_ext
        self._start(now, st, odom)
        return True, "tracking with %s" % self._how()

    def disable(self):
        """Stop tracking. Returns at once; `active` turns False when the legs stopped and arm_sdk is released."""
        if not self.active:
            self.phase, self.state = "idle", "IDLE"     # also clears a fault
            return True, "not tracking"
        self.stop_requested = True
        return True, "stopping"

    def set_use_waist(self, on):
        """Allow or forbid the waist. Forbidding it while tracking hands the robot over to the legs; `arm_owned`
        turns False when rt/arm_sdk is released."""
        now = self._in[0] if self._in else 0.0
        if on:
            if self._in is not None and self._in[5]:
                return False, "ARM_SDK_BUSY: another node publishes to rt/arm_sdk (weight %.2f)" % self._in[4]
            self.use_waist = True
            if self.phase == "track" and self.mode == "LEGS":
                return True, "waist allowed: it takes over when the person stands still"
            return True, "waist allowed"
        self.use_waist = False
        if self.active and not self.p.legs_enabled:
            self.stop_requested = True
            return True, "waist off: tracking stops (legs are disabled)"
        if self.publishing and self.phase == "ramp_in":
            self.phase, self.track_t0 = "track", now
            self._set_mode("RETURN", now)
        elif self.publishing and self.phase == "track" and self.mode in ("WAIST", "ENGAGE"):
            self._set_mode("RETURN", now)
            self.log("%5.1fs hand-off to legs (waist off)" % (now - self.t_start))
        return True, "waist off" + (": releasing rt/arm_sdk" if self.arm_owned else "")

    def set_home(self):
        self._home_request = True
        return True, "home = current heading"

    # ------------------------------------------------------------------------------------------------ status
    def status(self):
        p = self.p
        now, st = (self._in[0], self._in[1]) if self._in else (0.0, None)
        waist = st.q[WAIST_YAW] if st is not None else 0.0
        visible = self.est.age(now) < p.lost_s
        known = self.est.bearing_w is not None
        bearing = wrap(self.b_rel - waist) if known else float("nan")
        if self.phase in ("idle", "fault"):
            state = self.phase.upper()
        elif self.phase == "ramp_in":
            state = "STARTING"
        elif self.phase != "track":
            state = "STOPPING"
        elif self.state == "BLOCKED":
            state = "BLOCKED"
        elif self.state == "SEARCH":
            state = "SEARCHING"
        elif self.state in ("LOST", "CENTER", "LEGS-L"):
            state = "LOST"
        else:
            state = "TRACKING"
        return dict(state=state, phase=self.state, enabled=self.active, use_waist=self.use_waist,
                    turn_ready=state in ("TRACKING", "SEARCHING", "LOST"),
                    arm_sdk_owned=self.arm_owned, target_visible=visible,
                    facing=bool(visible and known and abs(bearing) <= math.radians(p.facing_tol_deg)),
                    bearing=bearing, distance=self.est.distance if self.est.distance is not None else float("nan"),
                    waist_yaw=waist, body_yaw=self.body,
                    error=self.last_error, sign_verified=self.sign.verified)

    def summary(self):
        total = max(sum(self.stats.values()), 1)
        return dict(aborted=self.abort_reason, handoffs=self.handoffs,
                    body_min_deg=math.degrees(self.body_min), body_max_deg=math.degrees(self.body_max),
                    max_off_spot_cm=self.max_off_spot * 100,
                    time_share={k: n / total for k, n in self.stats.most_common()})

    def summary_lines(self):
        s = self.summary()
        return ["DONE | aborted: %s | hand-offs to legs %d | body rotation %+.1f..%+.1f deg | max off spot %.1f cm" % (
                    s["aborted"], s["handoffs"], s["body_min_deg"], s["body_max_deg"], s["max_off_spot_cm"]),
                "time share: " + "  ".join("%s %.0f%%" % (k, 100 * v) for k, v in s["time_share"].items())]

    # ------------------------------------------------------------------------------------------------ session
    def _how(self):
        if self.use_waist:
            return "waist and legs" if self.p.legs_enabled else "waist only"
        return "legs only"

    def _event(self, code, text):
        self.last_error = code
        self._out.events.append((code, text))
        self.log("EVENT %s: %s" % (code, text))

    def _set_mode(self, new, now):
        self.mode, self.mode_t0 = new, now

    def _legs(self, out, vx, vy, vyaw, now):
        cmd = self.legs.command(vx, vy, vyaw, now)
        if cmd is not None:
            out.legs.append(cmd)

    def _start(self, now, st, odom):
        """New session: capture the references and the hold pose, then ramp arm_sdk in or start on the legs."""
        p = self.p
        self.q0 = {j: st.q[j] for j in UPPER}       # hold pose for arms / waist roll+pitch (refreshed on engage)
        self.rpy0 = tuple(st.rpy[:3])
        self.keys0 = st.keys
        self.hold = PositionHold(p, (odom.x, odom.y) if odom is not None else None, self.log)
        self.legs = LegCommandStream(p)
        self.sign.new_session()
        self.last_error = ""
        self.q_target, self.v = st.q[WAIST_YAW], 0.0
        self.t_start = now
        self.away_since = self.calm_since = None
        self.search_dir, self.search_from = 0, 0.0
        self.legs_moving = False
        self.blocked = self.at_limit_reported = False
        self.vx = self.vy = self.vyaw = 0.0
        self.stop_requested = False
        self.abort_reason = None
        self._k, self._abort_w0, self._abort_n, self._end = 0, 0.0, 1, "idle"
        self._ramp_s, self._yield_w0, self._fade_w0 = p.ramp_out_s, 1.0, 1.0
        self.stats = collections.Counter()
        self.handoffs = 0
        self.body_min = self.body_max = 0.0
        self.max_off_spot = 0.0
        self.next_status = now
        self.weight = 0.0
        if self.use_waist:
            self.publishing = True
            self.phase, self.phase_t0, self.track_t0 = "ramp_in", now, None
            self._set_mode("WAIST", now)
            self.state = "RAMP_IN"
        else:
            self.publishing = False
            self.phase, self.phase_t0, self.track_t0 = "track", now, now
            self._set_mode("LEGS", now)
            self.state = "LEGS"
        self.log("tracking on (%s)" % self._how())

    def _target(self, now, yaw_now, fresh):
        est = self.est
        if est.bearing_w is not None:
            if fresh and not self.p.extrapolate_always:
                extrap = 0.0
            else:
                extrap = clamp(now - est.last_det_t, 0.0, self.p.predict_s)
            self.b_rel = wrap(est.bearing_w + est.omega * extrap - yaw_now)

    def _idle_tick(self, now, st):
        """Not tracking: keep the target estimate up to date for the status, move nothing."""
        if not self.est.accept(now):
            self._event("TARGET_STALE", "target point older than %.1f s dropped" % self.p.max_target_age)
        fresh = self.est.age(now) < self.p.lost_s
        if fresh:
            folded = self.est.update(True, False)
            if folded is not None and self.p.sign_check:     # arms the sign check before the first turn
                self.sign.on_point(folded[0], folded[1], self.est.omega, self.est.head_at)
        if st is not None:
            self._target(now, st.rpy[2], fresh)

    # ------------------------------------------------------------------------------------------------ tick
    def _tick(self, now, st, odom, fsm, arm_ext, busy, out):
        p, est = self.p, self.est
        if st is None:
            raise HardAbort("NO_LOWSTATE", "no robot state")
        engaged = self.publishing and self.weight > 0.5 and not p.shadow
        check_safety(p, now, st, self.rpy0, self.keys0, self.q0, engaged, self.q_target)
        if fsm is None or now - fsm[1] > p.fsm_max_age:
            raise HardAbort("LOCO_WORKER", "no FSM reading from the loco process for %.1f s" % (
                (now - fsm[1]) if fsm else p.fsm_max_age))
        if fsm[0] != FSM_WALK:
            raise HardAbort("FSM_NOT_801", "robot left the walking mode: FSM %s" % fsm[0])
        q_meas = st.q[WAIST_YAW]
        yaw_now = st.rpy[2]
        body = self.body
        self.body_min, self.body_max = min(self.body_min, body), max(self.body_max, body)
        ex_w, ey_w, off_spot = self.hold.error(odom)
        self.max_off_spot = max(self.max_off_spot, off_spot)
        foreign = arm_ext > 0.0                     # legs blocked
        # ---- stop request / duration -> wind down from wherever we are
        if self.phase in ("ramp_in", "track") and (self.stop_requested or (
                p.duration is not None and self.track_t0 is not None and now - self.track_t0 > p.duration)):
            self.log("%s -> legs stop, waist back to centre" % (
                "stop requested" if self.stop_requested else "duration reached"))
            self._legs(out, 0.0, 0.0, 0.0, now)
            if not self.publishing or self.weight <= 0.0:
                self._begin_release(out)            # legs own the robot, arm_sdk already silent
                return
            if self.weight >= 0.999 and not busy:
                self.phase, self.phase_t0 = "center", now
            else:
                self.phase, self.phase_t0, self.w_start = "ramp_out", now, self.weight
                self._ramp_s = p.yield_s if busy else p.ramp_out_s

        # ---- another node publishes to rt/arm_sdk while we hold it: let go fast
        if busy and self.publishing:
            if self.phase in ("ramp_in", "track") and self.mode not in ("YIELD", "LEGS"):
                self._event("ARM_SDK_BUSY", "another node publishes to rt/arm_sdk (weight %.2f): releasing the waist"
                            % arm_ext)
                if self.track_t0 is None:
                    self.track_t0 = now
                self.phase, self._yield_w0 = "track", self.weight
                self._set_mode("YIELD", now)
            elif self.phase == "center":
                self._event("ARM_SDK_BUSY", "another node publishes to rt/arm_sdk: releasing at once")
                self.phase, self.phase_t0, self.w_start, self._ramp_s = "ramp_out", now, self.weight, p.yield_s

        # ---- target estimate
        if not est.accept(now):
            self._event("TARGET_STALE", "target point older than %.1f s dropped" % p.max_target_age)
        fresh = est.age(now) < p.lost_s
        if self.phase in ("ramp_in", "track") and fresh:
            folded = est.update(self.mode in ("WAIST", "LEGS") and now - self.mode_t0 > p.omega_freeze_s,
                                self.mode == "LEGS")
            if folded is not None and p.sign_check:
                res = self.sign.on_point(folded[0], folded[1], est.omega, est.head_at)
                if res is not None:
                    if not res[0]:
                        raise HardAbort("RUNAWAY", res[1])
                    self.log("%5.1fs sign check: %s" % (now - self.t_start, res[1]))
        self._target(now, yaw_now, fresh)
        b_rel, omega = self.b_rel, est.omega
        recently_seen = est.bearing_w is not None and est.age(now) < p.predict_s
        ff = omega if abs(omega) > p.ff_min_omega else 0.0
        # body limit, with the rotation still to come from the commands already sent
        beyond = abs(body + st.gyro_z * p.legs_lead_s) > self.body_lim
        at_body_limit = p.legs_enabled and beyond and b_rel * body > 0
        leg_dq = max(abs(st.dq[j]) for j in LEGS)

        # ---- phase / mode logic
        v_cmd, vx, vy, vyaw = 0.0, 0.0, 0.0, 0.0
        a_lim = p.amax
        if self.phase == "ramp_in":
            self.weight = min(1.0, (now - self.phase_t0) / p.ramp_in_s)
            self.state = "RAMP_IN"
            if self.weight >= 1.0:
                self.phase, self.track_t0 = "track", now
                self._set_mode("WAIST", now)
        elif self.phase == "track":
            if self.mode == "WAIST":
                if fresh or recently_seen:
                    self.state = "TRACK" if fresh else "PREDICT"
                    err = clamp(b_rel, -self.lim, self.lim) - self.q_target
                    v_cmd = clamp((0.0 if abs(err) < self.deadband else p.kp * err) + ff, -self.vmax, self.vmax)
                    if p.legs_enabled and not at_body_limit:
                        self._handoff_check(now, b_rel, omega, q_meas)
                else:
                    self.away_since = None
                    if est.age(now) < p.center_after_s:
                        self.state = "LOST"
                    else:
                        self.state = "CENTER"
                        v_cmd = clamp(p.center_kp * (0.0 - self.q_target), -p.center_v, p.center_v)
            elif self.mode == "RETURN":                 # waist back to 0 under our control (fast, short)
                self.state = "RETURN"
                a_lim = p.return_a
                v_cmd = clamp(p.return_kp * (0.0 - self.q_target), -p.return_v, p.return_v)
                centred = abs(self.q_target) < math.radians(p.return_done_deg) and \
                    abs(q_meas) < math.radians(p.return_done_meas_deg)
                if centred or now - self.mode_t0 > p.return_timeout_s:
                    self._fade_w0 = self.weight
                    self._set_mode("FADE", now)
            elif self.mode in ("FADE", "YIELD"):        # arm_sdk weight -> 0 (YIELD: fast, waist where it is)
                self.state = self.mode
                w0, dur = (self._fade_w0, p.fade_s) if self.mode == "FADE" else (self._yield_w0, p.yield_s)
                self.weight = max(0.0, w0 * (1.0 - (now - self.mode_t0) / dur))
                if self.weight <= 0.0:
                    self._set_mode("LEGS", now)         # publishing stops after this tick's weight-0 message
                    self.calm_since, self.legs_moving = None, True
                    self.hold.reset()
            elif self.mode == "LEGS":                   # legs own the robot, arm_sdk silent
                vx, vy, vyaw = self._legs_mode(now, st, odom, b_rel, omega, fresh, recently_seen, yaw_now,
                                               body, beyond, ex_w, ey_w, off_spot, q_meas, leg_dq, foreign, busy)
            elif self.mode == "ENGAGE":                 # arm_sdk weight 0 -> 1, then waist tracking again
                self.state = "ENGAGE"
                self.weight = min(1.0, (now - self.mode_t0) / p.engage_s)
                if self.weight >= 1.0:
                    self._set_mode("WAIST", now)
            self.stats[self.state] += 1
        elif self.phase == "center":
            self.state = "STOPPING"
            if p.stop_fast:                             # as RETURN before a hand-off
                a_lim = p.return_a
                v_cmd = clamp(p.return_kp * (0.0 - self.q_target), -p.return_v, p.return_v)
                done = ((abs(self.q_target) < math.radians(p.return_done_deg)
                         and abs(q_meas) < math.radians(p.return_done_meas_deg))
                        or now - self.phase_t0 > p.return_timeout_s)
            else:                                       # v1: slow and smooth
                v_cmd = clamp(p.center_kp * (0.0 - self.q_target), -p.center_v, p.center_v)
                done = (abs(self.q_target) < math.radians(p.center_done_deg) and abs(self.v) < p.center_done_v) or \
                    now - self.phase_t0 > p.center_timeout_s
            if done:
                self.phase, self.phase_t0, self.w_start, self._ramp_s = "ramp_out", now, self.weight, p.ramp_out_s
        elif self.phase == "ramp_out":
            self.state = "RAMP_OUT"
            self.weight = max(0.0, self.w_start * (1.0 - (now - self.phase_t0) / self._ramp_s))
            if self.weight <= 0.0:
                self._begin_release(out)
                return

        self.vx, self.vy, self.vyaw = vx, vy, vyaw
        self._legs(out, vx, vy, vyaw, now)

        # ---- waist target: integrate while we own the waist, otherwise follow the measured joint
        if self.publishing:
            self.v += clamp(v_cmd - self.v, -a_lim * p.dt, a_lim * p.dt)
            self.q_target += self.v * p.dt
            if abs(self.q_target) > self.lim:
                self.q_target, self.v = math.copysign(self.lim, self.q_target), 0.0
            out.arm = ArmCommand(clamp(self.weight, 0.0, 1.0), self.q_target, self.q0)
            if self.phase == "track" and self.mode == "LEGS":
                self.publishing = False             # FADE/YIELD just finished: this message has weight 0
        else:
            self.q_target, self.v = q_meas, 0.0

        if p.status_every > 0 and now >= self.next_status:
            self.log(self.status_line(now, q_meas, body, off_spot))
            self.next_status += p.status_every

    def _handoff_check(self, now, b_rel, omega, q_meas):
        """WAIST -> LEGS early: far off, walking away from the centre, or the waist near its limit."""
        p = self.p
        away = (abs(omega) > p.away_omega and omega * b_rel > 0 and abs(b_rel) > math.radians(p.away_min_deg)
                and abs(b_rel + omega * p.anticipate_s) > self.far)
        if not away:
            self.away_since = None
        elif self.away_since is None:
            self.away_since = now
        dwell_ok = now - self.mode_t0 > p.waist_dwell_s
        reason = None
        if abs(b_rel) > self.urgent:
            reason = "far"
        elif dwell_ok and abs(b_rel) > self.far:
            reason = "off-centre"
        elif dwell_ok and self.away_since is not None and now - self.away_since > p.away_hold_s:
            reason = "walking away"
        elif dwell_ok and abs(self.q_target) > self.lim - math.radians(p.waist_limit_margin_deg):
            reason = "waist limit"
        if reason:
            self.handoffs += 1
            self.away_since = None
            self._set_mode("RETURN", now)
            self.log("%5.1fs hand-off to legs (%s): target %+.0f deg off the pelvis, moving %+.0f deg/s, "
                     "waist %+.0f deg" % (now - self.t_start, reason, math.degrees(b_rel), math.degrees(omega),
                                          math.degrees(q_meas)))

    def _legs_mode(self, now, st, odom, b_rel, omega, fresh, recently_seen, yaw_now, body, beyond,
                   ex_w, ey_w, off_spot, q_meas, leg_dq, foreign, busy):
        """LEGS: turn in place towards the target, search if it walked out of view, back to the waist when calm."""
        p, est = self.p, self.est
        if foreign:
            # another node holds rt/arm_sdk: the loco controller ignores velocity commands, so do not send any
            if not self.blocked:
                self._event("LEGS_BLOCKED", "another node holds rt/arm_sdk: the legs cannot turn, waiting")
            self.blocked, self.state, self.calm_since = True, "BLOCKED", None
            self.hold.reset()
            return 0.0, 0.0, 0.0
        if self.blocked:
            self.blocked, self.legs_moving = False, False
            self.log("%5.1fs rt/arm_sdk free again: legs resume" % (now - self.t_start))
        vx = vy = vyaw = 0.0
        if fresh or recently_seen:
            self.state = "LEGS" if fresh else "LEGS-P"
            # steer on where the target will be relative to the pelvis once the command takes effect
            b_pred = b_rel + (omega - st.gyro_z) * p.legs_lead_s
            # hysteresis: stop inside the small zone, restart only on a clear offset or motion
            if self.legs_moving:
                self.legs_moving = not (abs(b_pred) < math.radians(p.legs_stop_deg) and abs(omega) < p.legs_stop_omega)
            else:
                self.legs_moving = abs(b_rel) > math.radians(p.legs_start_deg) or abs(omega) > p.legs_start_omega
            if self.legs_moving:
                ff_legs = omega if abs(omega) > p.ff_min_omega_legs else 0.0
                vyaw = clamp(ff_legs + p.k_body * b_pred, -p.vyaw_max, p.vyaw_max)
                if abs(vyaw) < p.vyaw_min:              # below this the robot marches instead of turning
                    vyaw = math.copysign(p.vyaw_min, vyaw if vyaw != 0.0 else b_pred)
        elif p.search_enabled and est.bearing_w is not None and est.age(now) < p.search_giveup_s:
            # walked out of view: sweep towards where it went until the camera sees it again, at most
            # search_sweep_deg past the predicted position (search_unverified_deg past the last seen heading
            # while the sign of the points is not verified)
            self.state = "SEARCH"
            aim_base = est.bearing_w + omega * p.predict_s
            if self.search_dir == 0:
                rel0 = wrap(aim_base - yaw_now)
                if abs(rel0) > math.radians(p.legs_stop_deg):
                    self.search_dir = 1 if rel0 > 0 else -1
                else:
                    self.search_dir = 1 if omega > 0 else -1
                self.search_from = est.yaw_at(est.last_det_t)    # robot heading when last seen
            go = wrap(yaw_now - aim_base) * self.search_dir < math.radians(p.search_sweep_deg)
            if go and p.search_unverified_deg is not None and not self.sign.verified:
                go = wrap(yaw_now - self.search_from) * self.search_dir < math.radians(p.search_unverified_deg)
            if go:
                vyaw = self.search_dir * p.search_v
        else:
            self.state = "LEGS-L"
        if fresh:
            self.search_dir = 0
        if p.legs_enabled and beyond and vyaw * body > 0:
            vyaw = 0.0
            if not self.at_limit_reported:
                self._event("BODY_LIMIT", "body turned %+.0f deg from home: not turning further" % math.degrees(body))
                self.at_limit_reported = True
        elif not beyond:
            self.at_limit_reported = False
        vx, vy = self.hold.command(vyaw != 0.0, odom, ex_w, ey_w, off_spot, now - self.t_start)
        if self.hold.just_disabled:
            self.hold.just_disabled = False
            self._event("HOLD_OFF", "position hold disabled: odometry error grew while holding")
        # back to the waist when the person stands still near the centre
        # (or: target lost and the search has reached its aim / given up -> waist takes over, then centres)
        calm = (fresh and abs(b_rel) < math.radians(p.calm_deg) and abs(omega) < p.calm_omega) or \
               (not recently_seen and vyaw == 0.0)
        if not (calm and vyaw == 0.0 and self.use_waist and not busy):
            self.calm_since = None
        elif self.calm_since is None:
            self.calm_since = now
        if self.calm_since is not None and now - self.calm_since > p.calm_s and leg_dq < p.leg_still_dq:
            self.q0 = {j: st.q[j] for j in UPPER}       # hold the pose the robot has now
            self.q_target, self.v, self.weight, self.publishing = q_meas, 0.0, 0.0, True
            vx = vy = vyaw = 0.0
            self._set_mode("ENGAGE", now)
        return vx, vy, vyaw

    # ------------------------------------------------------------------------------------------------ end
    def _begin_release(self, out):
        self.phase, self._k = "release", 0
        self._wind_down(out)

    def _begin_abort(self, code, text, out):
        self.abort_reason = "%s: %s" % (code, text)
        self._event(code, text)
        out.legs.append(self.legs.stop_now())
        self.log("ABORT: %s -> legs stopped, releasing over %.1f s" % (self.abort_reason, self.p.abort_ramp_s))
        self._end = "fault"
        if not self.publishing:
            self._begin_release(out)
            return
        self.phase, self._k = "abort", 0
        self._abort_w0, self._abort_n = self.weight, max(1, int(round(self.p.abort_ramp_s / self.p.dt)))
        self._wind_down(out)

    def _wind_down(self, out):
        """abort: arm_sdk weight -> 0 over abort_ramp_s. release: legs stop, release_msgs weight-0 messages."""
        if self.phase == "abort":
            self._k += 1
            self.weight = self._abort_w0 * (1.0 - self._k / self._abort_n)
            out.arm = ArmCommand(self.weight, self.q_target, self.q0)
            if self._k >= self._abort_n:
                self.phase, self._k = "release", 0
            return
        if self._k == 0:
            out.legs.append(self.legs.stop_now())
        if self.publishing:
            self.weight = 0.0
            out.arm = ArmCommand(0.0, self.q_target, self.q0)
        self._k += 1
        if not self.publishing or self._k >= self.p.release_msgs:
            self.phase, self.publishing, self.state = self._end, False, self._end.upper()
            out.done = True
            self.log("shadow session finished (nothing was sent)" if self.p.shadow
                     else "tracking off: legs stopped, arm_sdk released")

    def status_line(self, now, q_meas, body, off_spot):
        age = self.est.age(now)
        det = "det YES age %3.0f ms" % (age * 1000) if age < self.p.lost_s else "det  no"
        return ("%5.1fs %-8s w=%.2f waist tgt=%+5.1f q=%+5.1f | target rel=%+6.1f %+4.0fdeg/s | body=%+6.1f "
                "vyaw=%+.2f v=(%+.2f,%+.2f) spot %4.1fcm | %s" % (
                    now - self.t_start, self.state, self.weight, math.degrees(self.q_target), math.degrees(q_meas),
                    math.degrees(self.b_rel), math.degrees(self.est.omega), math.degrees(body), self.vyaw,
                    self.vx, self.vy, off_spot * 100, det))
