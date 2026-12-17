#!/usr/bin/env python3
"""Checks of the LocoTracker control core (ros2/loco_tracker/loco_tracker/core) - no robot, no ROS.

  python tests/test_core.py          # plain Python 3.8+

Covers: leg command stream, odometry position hold, safety trips, target estimator, sign check, enable/disable
rules, session wind-down (stop while the waist or the legs own the robot, safety abort), and that the core with
Params.v1() behaves like the v1 tracker in the simulation (same hand-offs, same final heading).
Exit code 0 = all passed.
"""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "ros2", "loco_tracker"))
sys.path.insert(0, os.path.join(HERE, "..", "sim"))

from loco_tracker.core import HardAbort, Odom, Params, RobotState, Tracker    # noqa: E402
from loco_tracker.core.estimator import TargetEstimator                      # noqa: E402
from loco_tracker.core.legs import LegCommandStream, PositionHold            # noqa: E402
from loco_tracker.core.safety import check_safety                            # noqa: E402
from loco_tracker.core.signcheck import SignCheck                            # noqa: E402

DEG = math.pi / 180
ODOM = Odom(0.0, 0.0, 0.0)


def state(t, yaw=0.0, waist=0.0, keys=0, roll=0.0, legs_dq=0.0):
    q = [0.0] * 29
    q[12] = waist
    return RobotState(t=t, rpy=(roll, 0.0, yaw), gyro_z=0.0, q=q, dq=[legs_dq] * 12 + [0.0] * 17, keys=keys)


class LegStream(unittest.TestCase):
    def test_refresh_flip_stop(self):
        s = LegCommandStream(Params())
        self.assertEqual(s.command(0, 0, 0.4, 0.0), (0, 0, 0.4, 0.6))
        self.assertIsNone(s.command(0, 0, 0.4, 0.1))                  # running, not due yet
        self.assertEqual(s.command(0, 0, 0.45, 0.2), (0, 0, 0.45, 0.6))   # refreshed every 0.2 s
        self.assertEqual(s.command(0, 0, -0.4, 0.25)[2], -0.4)         # direction change: at once
        self.assertEqual(s.command(0, 0, 0, 0.3), (0.0, 0.0, 0.0, 0.3))  # stop is sent once
        self.assertIsNone(s.command(0, 0, 0, 0.35))


class Hold(unittest.TestCase):
    def test_pushes_back_only_while_turning(self):
        h = PositionHold(Params(), (0.0, 0.0), lambda *_: None)
        o = Odom(0.10, 0.0, 0.0)                                        # 10 cm ahead of the spot
        vx, vy = h.command(True, o, *h.error(o), 0.0)
        self.assertLess(vx, 0)
        self.assertAlmostEqual(vy, 0.0)
        self.assertEqual(h.command(False, o, *h.error(o), 0.0), (0.0, 0.0))

    def test_body_frame(self):
        h = PositionHold(Params(), (0.0, 0.0), lambda *_: None)
        o = Odom(-0.10, 0.0, math.pi / 2)        # spot is +x in the world = to the robot's right
        vx, vy = h.command(True, o, *h.error(o), 0.0)
        self.assertAlmostEqual(vx, 0.0, places=6)
        self.assertLess(vy, 0)

    def test_gives_up_when_error_grows(self):
        logs = []
        h = PositionHold(Params(), (0.0, 0.0), logs.append)
        for x in (0.10, 0.15, 0.19):
            o = Odom(x, 0.0, 0.0)
            h.command(True, o, *h.error(o), 1.0)
        self.assertFalse(h.on)
        self.assertTrue(h.just_disabled)
        self.assertTrue(logs and "position hold disabled" in logs[0])
        o = Odom(0.10, 0.0, 0.0)
        self.assertEqual(h.command(True, o, *h.error(o), 1.0), (0.0, 0.0))

    def test_without_odometry(self):
        h = PositionHold(Params(), None, lambda *_: None)
        self.assertEqual(h.error(None), (0.0, 0.0, 0.0))
        self.assertEqual(h.command(True, None, 0.0, 0.0, 0.0, 0.0), (0.0, 0.0))


class Safety(unittest.TestCase):
    def check(self, st, engaged=False, q_target=0.0, keys0=0, now=1.0):
        check_safety(Params(), now, st, (0.0, 0.0, 0.0), keys0, {j: 0.0 for j in range(12, 29)}, engaged, q_target)

    def code(self, *a, **kw):
        with self.assertRaises(HardAbort) as c:
            self.check(*a, **kw)
        return c.exception.code

    def test_trips(self):
        self.check(state(1.0))
        self.assertEqual(self.code(state(0.85)), "NO_LOWSTATE")
        self.assertEqual(self.code(state(1.0, roll=10 * DEG)), "TILT")
        self.assertEqual(self.code(state(1.0, keys=0x10)), "REMOTE_BUTTON")
        self.check(state(1.0, keys=0x10), keys0=0x10)                  # held since the start: not a new press

    def test_waist_error_only_while_engaged(self):
        st = state(1.0, waist=25 * DEG)
        self.check(st, engaged=False)
        self.assertEqual(self.code(st, engaged=True), "WAIST_ERROR")


class Estimator(unittest.TestCase):
    def setUp(self):
        self.e = TargetEstimator(Params())
        for i in range(51):                                             # pelvis turns left at 0.5 rad/s
            self.e.record(i * 0.02, 0.5 * i * 0.02, 0.0)

    def take(self, t, bearing, now=None):
        self.e.observe(t, bearing)
        ok = self.e.accept(t + 0.05 if now is None else now)
        self.e.update(True, False)
        return ok

    def test_world_heading_uses_yaw_at_capture(self):
        self.take(0.5, 0.1)
        self.assertAlmostEqual(self.e.bearing_w, 0.25 + 0.1)

    def test_omega_and_reset_after_gap(self):
        self.take(0.5, 0.1)
        self.take(0.6, 0.1)                          # world heading +0.05 rad in 0.1 s -> 0.5 rad/s sample
        self.assertAlmostEqual(self.e.omega, 0.25 * 0.5)
        self.take(1.2, 0.1)                          # 0.6 s gap: velocity unknown again
        self.assertEqual(self.e.omega, 0.0)

    def test_jump_resets_velocity(self):
        self.take(0.5, 0.1)
        self.take(0.6, 0.1)
        self.take(0.7, 0.1 + 30 * DEG)               # another target / false detection
        self.assertEqual(self.e.omega, 0.0)

    def test_stale_point_dropped(self):
        self.assertFalse(self.take(0.5, 0.1, now=0.5 + Params().max_target_age + 0.1))
        self.assertIsNone(self.e.bearing_w)

    def test_out_of_order_ignored(self):
        self.e.observe(0.6, 0.1)
        self.e.observe(0.5, 0.3)
        self.assertEqual(self.e.pending[:2], (0.6, 0.1))


class Sign(unittest.TestCase):
    """Camera at rest, target standing 20 deg off the axis, then the camera turns 10 deg towards it."""

    def run_turn(self, mirrored=False, person_moves_first=False):
        p = Params()
        sc = SignCheck(p)
        heads = []

        def head_at(t):
            return next((h for tt, h in reversed(heads) if tt <= t + 1e-9), 0.0)

        res = None
        for i in range(30):                          # points at 5 Hz
            t = i * 0.2
            h = 0.0 if t < 1.0 else min(10 * DEG, (t - 1.0) * 10 * DEG)     # turns from t = 1 s
            heads.append((t, h))
            person = 20 * DEG + (max(0.0, t - 0.6) * 15 * DEG if person_moves_first else 0.0)
            b_w = 2 * h - person if mirrored else person   # mirrored: heading = 2 * camera - true
            r = sc.on_point(t, b_w, 0.0, head_at)
            res = res or r
        return sc, res

    def test_correct_sign_verified(self):
        sc, res = self.run_turn()
        self.assertTrue(res[0])
        self.assertTrue(sc.verified)

    def test_mirrored_trips(self):
        sc, res = self.run_turn(mirrored=True)
        self.assertFalse(res[0])
        self.assertFalse(sc.verified)

    def test_target_moving_first_is_inconclusive(self):
        sc, res = self.run_turn(person_moves_first=True)
        self.assertIsNone(res)
        self.assertFalse(sc.verified)


def tick(tr, t, st=None, fsm=801, arm_ext=0.0, obs=0.0):
    if obs is not None:
        tr.observe(t, obs)
    return tr.step(t, st if st is not None else state(t), ODOM, fsm=(fsm, t), arm_ext=arm_ext)


def run_until(tr, t0, until, st_fn=None, outs=None, **kw):
    """Tick every 20 ms with a target straight ahead until `until(t)` or the session is over."""
    t = t0
    while not until(t) and (tr.active or t == t0):
        out = tick(tr, t, st_fn(t) if st_fn else None, **kw)
        if outs is not None:
            outs.append((t, out))
        t += 0.02
    return t


class Enable(unittest.TestCase):
    def test_refusals(self):
        tr = Tracker(Params())
        self.assertTrue(tr.enable()[1].startswith("NO_LOWSTATE"))
        tick(tr, 0.0, fsm=0)
        self.assertTrue(tr.enable()[1].startswith("FSM_NOT_801"))
        tr.step(0.02, state(0.02), ODOM, fsm=None)
        self.assertTrue(tr.enable()[1].startswith("LOCO_WORKER"))
        tr = Tracker(Params(use_waist=True))
        tick(tr, 0.0, arm_ext=1.0)
        self.assertTrue(tr.enable()[1].startswith("ARM_SDK_BUSY"))
        self.assertTrue(Tracker(Params(legs_enabled=False)).set_use_waist(False)[0])
        tr = Tracker(Params(legs_enabled=False))
        tick(tr, 0.0)
        self.assertTrue(tr.enable()[1].startswith("NOTHING_TO_MOVE"))

    def test_legs_only_never_touches_arm_sdk(self):
        tr = Tracker(Params())
        tick(tr, 0.0)
        self.assertTrue(tr.enable()[0])
        outs = []
        run_until(tr, 0.02, lambda t: t > 3.0, outs=outs, obs=30 * DEG)
        self.assertTrue(any(o.legs for _, o in outs))
        self.assertFalse(any(o.arm for _, o in outs))
        self.assertEqual(tr.status()["state"], "TRACKING")

    def test_disable_legs_only_is_immediate(self):
        tr = Tracker(Params())
        tick(tr, 0.0)
        tr.enable()
        run_until(tr, 0.02, lambda t: t > 1.0, obs=30 * DEG)
        tr.disable()
        out = tick(tr, 1.02, obs=30 * DEG)
        self.assertTrue(out.done)
        self.assertFalse(tr.active)
        self.assertIn((0.0, 0.0, 0.0, 0.3), out.legs)


class Session(unittest.TestCase):
    def test_stop_while_waist_owns(self):
        tr, outs = Tracker(Params.v1()), []
        tick(tr, 0.0)
        self.assertTrue(tr.enable()[0])
        t = run_until(tr, 0.02, lambda t: t > 2.0, outs=outs)
        self.assertEqual((tr.phase, tr.mode), ("track", "WAIST"))
        self.assertTrue(tr.arm_owned)
        tr.disable()
        run_until(tr, t, lambda t: t > 12.0, outs=outs)
        self.assertEqual(tr.phase, "idle")
        weights = [o.arm.weight for _, o in outs if o.arm is not None]
        self.assertEqual(weights[-10:], [0.0] * 10)                     # released, then silent
        self.assertTrue(outs[-1][1].done)
        self.assertFalse(tr.arm_owned)
        self.assertEqual(sum(1 for _, o in outs for c in o.legs if any(c[:3])), 0)

    def test_fast_stop_of_the_node(self):
        tr, outs = Tracker(Params(use_waist=True)), []
        tick(tr, 0.0)
        tr.enable()
        t = run_until(tr, 0.02, lambda t: t > 3.0, outs=outs, obs=20 * DEG)
        tr.disable()
        t_end = run_until(tr, t, lambda t: t > 12.0)
        self.assertLess(t_end - t, 2.0)                                 # waist centred and released within 2 s

    def test_abort_ramps_out(self):
        tr, outs = Tracker(Params.v1()), []
        tick(tr, 0.0)
        tr.enable()
        run_until(tr, 0.02, lambda t: t > 10.0, lambda t: state(t, keys=0x20 if t > 2.0 else 0), outs)
        self.assertEqual(tr.phase, "fault")
        self.assertEqual(tr.status()["state"], "FAULT")
        self.assertTrue(tr.abort_reason.startswith("REMOTE_BUTTON"))
        i = next(k for k, (_, o) in enumerate(outs) if o.legs)          # the abort tick: legs stop at once
        self.assertEqual(outs[i][1].events[0][0], "REMOTE_BUTTON")
        weights = [o.arm.weight for _, o in outs[i:]]
        self.assertEqual(len(weights), 25 + 10)                         # 0.5 s ramp, then 10 weight-0 messages
        self.assertTrue(all(a >= b for a, b in zip(weights, weights[1:])))
        self.assertEqual(weights[-11:], [0.0] * 11)
        self.assertTrue(tr.disable()[0])                                # disable clears the fault
        self.assertEqual(tr.phase, "idle")

    def test_stale_state_aborts(self):
        tr = Tracker(Params.v1())
        tick(tr, 0.0)
        tr.enable()
        run_until(tr, 0.02, lambda t: t > 5.0, lambda t: state(min(t, 1.0)))
        self.assertTrue(tr.abort_reason.startswith("NO_LOWSTATE"))
        self.assertEqual(tr.phase, "fault")

    def test_fsm_change_aborts(self):
        tr = Tracker(Params())
        tick(tr, 0.0)
        tr.enable()
        run_until(tr, 0.02, lambda t: t > 1.0)
        tick(tr, 1.02, fsm=0)
        self.assertEqual(tr.phase, "fault")
        self.assertEqual(tr.status()["error"], "FSM_NOT_801")

    def test_waist_off_hands_over_to_legs(self):
        tr = Tracker(Params(use_waist=True))
        tick(tr, 0.0)
        tr.enable()
        t = run_until(tr, 0.02, lambda t: t > 3.0, obs=10 * DEG)
        self.assertTrue(tr.arm_owned)
        self.assertTrue(tr.set_use_waist(False)[0])
        run_until(tr, t, lambda t: not tr.arm_owned or t > 6.0, obs=10 * DEG)
        self.assertFalse(tr.arm_owned)
        self.assertTrue(tr.active)
        self.assertEqual(tr.mode, "LEGS")

    def test_home_and_unwrapped_body(self):
        tr = Tracker(Params())
        for i in range(400):                                            # pelvis turns 1.5 turns left
            t = i * 0.02
            tick(tr, t, state(t, yaw=math.atan2(math.sin(i * 0.025), math.cos(i * 0.025))), obs=None)
        self.assertAlmostEqual(tr.status()["body_yaw"], 399 * 0.025, places=6)
        tr.set_home()
        tick(tr, 8.0, state(8.0, yaw=0.3), obs=None)
        self.assertEqual(tr.status()["body_yaw"], 0.0)

    def test_stop_while_legs_turn(self):
        import simulate as S
        import world as W
        w = W.World(W.walk([(0, 0), (2, 0), (4.5, 60), (40, 60)]), seed=1)
        tr = Tracker(Params.v1())
        stopped_at = None
        while w.t < 30 and (tr.active or w.t < 1.0):
            if w.t >= S.STARTUP_S and not tr.active and stopped_at is None:
                tr.enable()
            for f in w.delivered():
                if f["det"]:
                    tr.observe(f["t_cap"], f["det"]["mount"] + f["det"]["th_img"], f["det"]["edge"])
            if tr.phase == "track" and tr.mode == "LEGS" and tr.vyaw != 0.0 and stopped_at is None:
                tr.disable()
                stopped_at = w.t
            out = tr.step(w.t, S.robot_state(w), Odom(*w.odom), fsm=(801, w.t))
            if out.arm is not None:
                w.send_arm(out.arm.weight, out.arm.waist_q)
            for c in out.legs:
                w.send_legs(*c)
            if stopped_at == w.t:
                self.assertTrue(out.done)                               # legs stop, nothing to release
                self.assertIsNone(out.arm)
                self.assertEqual(out.legs[0][:3], (0.0, 0.0, 0.0))
            w.advance(0.02)
        self.assertIsNotNone(stopped_at)
        self.assertEqual(tr.phase, "idle")


class SameAsV1(unittest.TestCase):
    """The core with Params.v1() keeps v1's behaviour: same hand-offs (+-0.25 s) and final heading (+-3 deg)."""

    def run_impl(self, impl, key, seed):
        import simulate as S
        import world as W
        sc = S.SCENARIOS[key]
        w = W.World(W.walk(sc["walk"]), seed=seed, **sc["world"])
        logs = []
        S.IMPLS[impl](w, sc, lambda *a: logs.append(" ".join(str(x) for x in a)), False)
        return [float(s.split("s ")[0]) for s in logs if "hand-off to legs" in s], math.degrees(w.yaw)

    def test_scenarios(self):
        for key in ("walk", "small", "fastoff", "stop"):
            for seed in (1, 2, 3):
                with self.subTest(scenario=key, seed=seed):
                    h_core, yaw_core = self.run_impl("core", key, seed)
                    h_v1, yaw_v1 = self.run_impl("v1", key, seed)
                    self.assertEqual(len(h_core), len(h_v1))
                    for a, b in zip(h_core, h_v1):
                        self.assertLess(abs(a - b), 0.25)
                    self.assertLess(abs(yaw_core - yaw_v1), 3.0)


if __name__ == "__main__":
    unittest.main(verbosity=1)
