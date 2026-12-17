"""All tunables of the tracker in one place.

Defaults are for the ROS node (legs only, target points from a CV node with up to 0.3 s latency). Params.v1()
gives the behaviour of the v1 tracker (tracker/red_tracker.py) for comparisons in the simulation.
"""
import dataclasses
from dataclasses import dataclass
from typing import Optional


@dataclass
class Params:
    # --- session
    use_waist: bool = False             # waist (rt/arm_sdk) allowed at start; False = legs only
    legs_enabled: bool = True           # False = waist only (v1 --no-body-turn)
    position_hold: bool = True          # odometry position hold while turning (v1 --no-hold = False)
    shadow: bool = False                # nothing reaches the robot (the caller drops commands): no waist/arm trips
    duration: Optional[float] = None    # s of tracking after the start, then stop by itself; None = until disable()
    status_every: float = 0.0           # s between status log lines, 0 = none (v1: 0.5)
    dt: float = 0.02                    # control period, s (50 Hz)

    # --- waist (rt/arm_sdk)
    limit_deg: float = 45.0             # waist yaw range +-deg
    vmax_deg: float = 60.0              # max waist speed, deg/s
    amax: float = 4.0                   # max waist accel, rad/s^2
    kp: float = 2.5                     # waist bearing P gain, 1/s
    deadband_deg: float = 1.5
    ramp_in_s: float = 1.5              # arm_sdk weight 0 -> 1 at start
    ramp_out_s: float = 0.5             # ... 1 -> 0 at the end (v1: 1.5)
    stop_fast: bool = True              # stopping: waist back to centre as fast as before a hand-off (v1: slow)
    abort_ramp_s: float = 0.5           # ... after a safety trip
    yield_s: float = 0.5                # ... when another node starts publishing to rt/arm_sdk
    release_msgs: int = 10              # weight-0 messages before going silent
    center_v: float = 0.3               # waist back to centre (target gone / stopping), rad/s
    center_kp: float = 1.5
    center_after_s: float = 3.0         # target gone this long -> waist back to centre
    center_done_deg: float = 0.3        # stopping: waist counts as centred ...
    center_done_v: float = 0.01         # ... and still (rad/s)
    center_timeout_s: float = 6.0

    # --- safety trips (any time while tracking)
    stale_state_s: float = 0.1          # no fresh rt/lowstate
    abort_tilt_deg: float = 8.0         # body roll/pitch change from the start
    abort_waist_err_deg: float = 20.0   # waist tracking error while arm_sdk holds it
    abort_arm_drift_deg: float = 20.0   # arm joint off its hold pose while arm_sdk holds it
    fsm_max_age: float = 3.0            # no FSM reading from the loco process this long -> LOCO_WORKER

    # --- target estimate
    lost_s: float = 0.8                 # the target counts as visible this long after the capture of the last point
    max_target_age: float = 0.6         # points older than this when they arrive are dropped (TARGET_STALE)
    extrapolate_always: bool = True     # predict the target to `now` also while it is visible (CV latency)
    jump_deg: float = 20.0              # heading jump between points (other target, false detection): velocity reset
    facing_tol_deg: float = 10.0        # status `facing`: target this close to the chest direction
    predict_s: float = 1.5              # target motion prediction while out of view
    omega_max: float = 1.0              # rad/s
    omega_freeze_s: float = 0.4         # no omega updates this long after a mode change (camera accelerating)
    omega_alpha_waist: float = 0.25     # EMA weight of a new omega sample ...
    omega_alpha_legs: float = 0.15      # ... lower while stepping: the camera sways
    ff_min_omega: float = 0.05          # waist: ignore target angular velocity below this (noise)
    ff_min_omega_legs: float = 0.10     # legs: camera sways while stepping, so a higher noise floor

    # --- sign check (a mirrored axis in the CV makes the robot turn away from the target: RUNAWAY).
    # Armed while the camera rests and the target stands still off the camera axis; checked once the camera has
    # turned tc_deg: a static target keeps its world heading, with a wrong sign it moves by twice the turn.
    sign_check: bool = True
    tc_rest_s: float = 0.6              # camera at rest: turned less than tc_rest_deg in this time ...
    tc_rest_deg: float = 0.5
    tc_static_deg: float = 2.0          # target static: world heading spread below this over tc_rest_s ...
    tc_static_omega: float = 0.1        # ... and angular velocity below this (rad/s)
    tc_min_offset_deg: float = 4.0      # ... and this far off the camera axis (the robot is about to turn to it)
    tc_deg: float = 5.0                 # decide after the camera turned this much
    tc_ratio: float = 1.2               # RUNAWAY if the target heading moved with the turn by more than ratio * turn
    tc_window_s: float = 3.0            # give up if the turn takes longer
    search_unverified_deg: Optional[float] = 45.0   # until the sign check passed, search at most this far past
                                                    # the heading where the target was last seen (None = no limit)

    # --- WAIST <-> LEGS hand-off
    turn_on_deg: float = 28.0           # hand off to the legs when the target is this far off the pelvis ...
    urgent_extra_deg: float = 12.0      # ... at once when this much further
    waist_limit_margin_deg: float = 3.0     # hand off when the waist is this close to its limit
    waist_dwell_s: float = 0.8          # min time in WAIST before a non-urgent hand-off (no flapping)
    away_omega: float = 0.15            # anticipation: walking away from the centre faster than this (rad/s) ...
    away_hold_s: float = 0.25           # ... for this long ...
    away_min_deg: float = 8.0           # ... already this far off ...
    anticipate_s: float = 1.0           # ... and predicted to be beyond turn_on_deg within this time
    return_v: float = 1.5               # waist back to 0 before fading arm_sdk out, rad/s ...
    return_a: float = 6.0               # ... rad/s^2
    return_kp: float = 5.0
    return_done_deg: float = 1.5        # waist target counts as centred ...
    return_done_meas_deg: float = 4.0   # ... and the measured waist
    return_timeout_s: float = 1.5
    fade_s: float = 0.2                 # arm_sdk weight 1 -> 0 (waist already ~0)
    engage_s: float = 0.5               # arm_sdk weight 0 -> 1 when going back to the waist
    calm_deg: float = 9.0               # LEGS -> WAIST when the person stands still near the centre (inside
                                        # legs_start_deg, else the legs may stop just outside it; v1: 6) ...
    calm_omega: float = 0.10
    calm_s: float = 0.5
    leg_still_dq: float = 0.5           # ... and the legs have settled (max leg joint speed, rad/s)

    # --- legs (LocoClient.SetVelocity)
    k_body: float = 1.2                 # leg turn rate = target angular velocity + k * angle, 1/s
    vyaw_max: float = 0.6               # max leg turn rate, rad/s
    vyaw_min: float = 0.35              # smaller turn commands are executed sluggishly (robot marches, barely turns)
    legs_lead_s: float = 0.4            # loco command latency: steer on the angle expected this far ahead
    legs_stop_deg: float = 5.0          # legs stop stepping inside (stop_deg, stop_omega) ...
    legs_stop_omega: float = 0.15
    legs_start_deg: float = 9.0         # ... and only restart outside (start_deg, start_omega): no marching
    legs_start_omega: float = 0.20
    body_limit_deg: float = 170.0       # max body rotation from the home heading (no wrap at 180)
    search_enabled: bool = True         # target walked out of view: turn where it went (False: stand, LOST)
    search_sweep_deg: float = 150.0     # target walked out of view: sweep that way at most this far past the prediction
    search_v: float = 0.6               # rad/s
    search_giveup_s: float = 8.0
    leg_cmd_duration: float = 0.6       # every turn command expires by itself: the robot stops if commands stop
    leg_refresh_s: float = 0.2          # refresh period of a running command
    leg_stop_duration: float = 0.3

    # --- odometry position hold, ONLY while the legs are turning: on its own a small vx/vy is ignored by the
    # loco controller (tools/odom_test.py: 0.1 m/s -> no motion) and only makes the robot march in place
    hold_k: float = 1.5                 # 1/s
    hold_vmax: float = 0.2              # m/s
    hold_db: float = 0.02               # m
    hold_diverge: float = 0.08          # m: error grew this much while holding -> hold off for the rest of the session

    @classmethod
    def v1(cls, **kw):
        """Behaviour of the v1 tracker: waist and legs, its freshness rules, no sign check (v1 checked the sign
        with the camera frames)."""
        base = dict(use_waist=True, lost_s=0.5, max_target_age=0.5, extrapolate_always=False,
                    sign_check=False, search_unverified_deg=None, ramp_out_s=1.5, stop_fast=False, calm_deg=6.0)
        base.update(kw)
        return cls(**base)

    def replace(self, **kw):
        return dataclasses.replace(self, **kw)
