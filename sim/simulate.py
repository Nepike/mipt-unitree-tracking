#!/usr/bin/env python3
"""Offline simulation of the tracker logic against a virtual G1 (sim/world.py), in virtual time.

Runs the control core of the ROS node (ros2/loco_tracker/loco_tracker/core) and, for comparison, the frozen
v1 tracker (tracker/red_tracker.py, run_robot) unchanged. In every scenario a virtual person walks along a
scripted bearing, and a script switches tracking on/off, allows the waist, makes another node take rt/arm_sdk,
changes the robot mode or presses a remote button. The run is checked against expectations (PASS / FAIL).
Exit code 0 = all passed.

  python sim/simulate.py                    # all scenarios on the core, a few seconds
  python sim/simulate.py walk armctl -v     # selected scenarios, with the 2 Hz status lines
  python sim/simulate.py --impl v1          # the v1 tracker in the same virtual world (v1 scenarios only)
  python sim/simulate.py --impl both        # both, one after the other
  python sim/simulate.py --seed 3           # other image noise
  python sim/simulate.py --list             # scenarios with descriptions

Scenarios `walk` ... `offtorso` are the v1 ones: the core runs them with Params.v1() (waist and legs, v1 freshness
rules, 12 fps camera with 0.06 s latency). `mirrored` and `offtorso` test v1's camera sign/mount check and run on
v1 only. The other scenarios are for the node: default Params (legs only unless the script allows the waist) and
a CV node at 5 points/s with 0.25 s latency. Needs only Python 3.8+.
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ros2", "loco_tracker"))

import world as W                                                    # noqa: E402
from loco_tracker.core import Odom, Params, RobotState, Tracker      # noqa: E402

STARTUP_S = 0.75        # robot process before the first enable: FSM check, first lowstate, settle (as v1)
RAMP_IN_S = 1.5
NODE_CV = dict(fps=5.0, latency=0.25)       # what the CV node is expected to deliver (docs/ros2-node.md)


# ----------------------------------------------------------------------------------------------- core
def robot_state(w):
    q = [0.0] * 29
    q[12] = w.q
    return RobotState(t=w.t, rpy=(0.0, 0.0, W.wrap(w.yaw)), gyro_z=w.rate, q=q,
                      dq=[w.legs_dq()] * 12 + [0.0] * 17, keys=w.keys)


def apply(tr, w, what, arg):
    if what == "enable":
        return tr.enable()
    if what == "disable":
        return tr.disable()
    if what == "waist":
        return tr.set_use_waist(arg)
    if what == "home":
        return tr.set_home()
    if what == "ext_arm":
        w.set_ext(arg)
    elif what == "fsm":
        w.fsm = arg
    elif what == "keys":
        w.keys = arg
    else:
        raise ValueError(what)
    return None


def run_core(w, sc, log, verbose):
    params = sc["params"].replace(status_every=0.5) if verbose else sc["params"]
    tr = Tracker(params, log=log)
    script = sorted(sc["script"], key=lambda a: a[0])
    trace, replies = [], []
    while w.t < sc["length"] - 1e-9:
        while script and script[0][0] <= w.t + 1e-9:
            _, what, *arg = script.pop(0)
            r = apply(tr, w, what, arg[0] if arg else None)
            if r is not None:
                replies.append((w.t, what, r))
                log("%5.2fs %s -> %s: %s" % (w.t, what, "ok" if r[0] else "REFUSED", r[1]))
        for f in w.delivered():
            d = f["det"]
            if d:       # the CV node publishes the point in base_link: camera mount + image angle
                tr.observe(f["t_cap"], d["mount"] + d["th_img"], d["edge"], d["dist"])
        out = tr.step(w.t, robot_state(w), Odom(*w.odom), fsm=(w.fsm, w.t), arm_ext=w.ext_w)
        if out.arm is not None:
            w.send_arm(out.arm.weight, out.arm.waist_q)
        for c in out.legs:
            w.send_legs(*c)
        s = tr.status()
        trace.append(dict(t=w.t, state=s["state"], owned=s["arm_sdk_owned"], facing=s["facing"],
                          events=[e[0] for e in out.events]))
        w.advance(params.dt)
    if tr.stats:
        for line in tr.summary_lines():
            log(line)
    return dict(trace=trace, replies=replies, tracker=tr)


# ----------------------------------------------------------------------------------------------- v1
_V1 = {}


def run_v1(w, sc, log, verbose):
    import v1_adapter
    if "mod" not in _V1:
        _V1["mod"] = v1_adapter.load(os.path.join(HERE, "..", "tracker", "red_tracker.py"))

    def filtered(*a):
        s = " ".join(str(x) for x in a)
        is_status = " w=" in s and s[:7].strip().rstrip("s").replace(".", "").isdigit()
        if verbose or not is_status:
            log(s)

    args = argparse.Namespace(shadow=False, limit_deg=45.0, vmax_deg=60.0, deadband_deg=1.5, amax=4.0, kp=2.5,
                              no_body_turn=False, turn_on_deg=28.0, k_body=1.2, vyaw_max=0.6, body_limit_deg=170.0,
                              no_hold=False, cam_lat=w.latency, duration=sc["duration"], invert=False,
                              preview_every=0)
    v1_adapter.run(_V1["mod"], w, args, filtered)
    return dict(trace=[], replies=[], tracker=None)


IMPLS = {"core": run_core, "v1": run_v1}


# ----------------------------------------------------------------------------------------------- scenarios
def fails(*pairs):
    return [msg for ok, msg in pairs if not ok]


def v1_case(desc, walk, duration, checks, world=None, impls=("core", "v1")):
    return dict(desc=desc, walk=walk, world=world or {}, params=Params.v1(duration=duration), duration=duration,
                script=[(STARTUP_S, "enable")], length=STARTUP_S + RAMP_IN_S + duration + 3.0,
                late=(STARTUP_S + RAMP_IN_S + duration - 4.0, STARTUP_S + RAMP_IN_S + duration), impls=impls,
                checks=checks)


def node_case(desc, walk, length, script, checks, params=None, world=None):
    wk = dict(NODE_CV)
    wk.update(world or {})
    return dict(desc=desc, walk=walk, world=wk, params=params or Params(), script=script, length=length,
                late=(length - 4.0, length), impls=("core",), checks=checks)


def facing(r, deg, tol=15):
    return abs(W.wrap(math.radians(r["body"] - deg))) < math.radians(tol)


def states_between(r, t0, t1):
    return {x["state"] for x in r["trace"] if t0 <= x["t"] < t1}


def reply(r, i):
    return r["replies"][i][2]


WALK = [(0, 10), (3, 10), (6.6, 100), (10.6, 100), (16, -60), (40, -60)]

SCENARIOS = {
    # ---- v1 scenarios: core with Params.v1() and v1 itself
    "walk": v1_case("stands, walks left to +100, stands, walks right to -60", WALK, 24.0,
                    lambda r: fails((r["aborted"] is None, "aborted"),
                                    (facing(r, -60), "did not end facing the person"),
                                    (r["late_cmds"] == 0, "still stepping while the person stands"))),
    "small": v1_case("only small moves (+-15 deg): waist only, legs never",
                     [(0, 0), (2, 0), (4, 15), (6, -12), (8, 8), (10, 0), (40, 0)], 12.0,
                     lambda r: fails((r["aborted"] is None, "aborted"), (r["leg_cmds"] == 0, "used the legs"),
                                     (r["median"] < 4, "tracking error too large"))),
    "fastoff": v1_case("walks off fast right at the start, later comes back across",
                       [(0, 0), (1.0, 0), (3.3, 70), (12, 70), (15.5, -35), (40, -35)], 20.0,
                       lambda r: fails((r["aborted"] is None, "aborted"),
                                       (facing(r, -35), "did not end facing the person"))),
    "stop": v1_case("walks left to +60, then stands still: must stop stepping and go back to the waist",
                    [(0, 0), (2, 0), (4.5, 60), (40, 60)], 18.0,
                    lambda r: fails((r["aborted"] is None, "aborted"), (facing(r, 60), "did not end facing the person"),
                                    (r["late_cmds"] == 0, "still stepping while the person stands"))),
    "mirrored": v1_case("mirrored camera: the sign/mount check must abort",
                        [(0, 0), (1.5, 0), (3.5, 40), (40, 40)], 8.0,
                        lambda r: ([] if r["aborted"] and "sign/mount check FAILED" in r["aborted"]
                                   else ["did not abort"]),
                        world={"mirrored": True}, impls=("v1",)),
    "offtorso": v1_case("camera not on the torso: legs must stay off, no abort",
                        [(0, 0), (1.5, 0), (3.5, 40), (40, 40)], 8.0,
                        lambda r: fails((r["aborted"] is None, "aborted"), (r["leg_cmds"] == 0, "used the legs")),
                        world={"off_torso": True}, impls=("v1",)),

    # ---- node scenarios: default Params, CV at 5 Hz with 0.25 s latency
    "legs": node_case(
        "legs only (default): the walk of `walk`, never touches rt/arm_sdk", WALK, 28.0, [(STARTUP_S, "enable")],
        lambda r: fails((r["aborted"] is None, "aborted"), (facing(r, -60), "did not end facing the person"),
                        (r["late_cmds"] == 0, "still stepping while the person stands"),
                        (r["arm_msgs"] == 0, "published to rt/arm_sdk"), (r["final"] == "TRACKING", "not tracking"),
                        (r["sign_verified"], "sign check did not pass"))),
    "legs_stop": node_case(
        "legs only: walks left to +60 and stands; the legs must settle", [(0, 0), (2, 0), (4.5, 60), (40, 60)], 18.0,
        [(STARTUP_S, "enable")],
        lambda r: fails((r["aborted"] is None, "aborted"), (facing(r, 60, 10), "not facing the person"),
                        (r["late_cmds"] == 0, "still stepping while the person stands"),
                        (r["facing_end"], "status does not say `facing`"))),
    "nosearch": node_case(
        "legs only, search off: the person runs out of view to +150; the robot stops, LOST, no search",
        [(0, 0), (2, 0), (3.5, 150), (40, 150)], 14.0, [(STARTUP_S, "enable")],
        lambda r: fails((r["aborted"] is None, "aborted"), (r["final"] == "LOST", "not LOST at the end"),
                        ("SEARCHING" not in states_between(r, 0, 99), "searched"),
                        (r["late_cmds"] == 0, "still stepping at the end"),
                        (r["body"] < 120, "turned on towards the person")),
        params=Params(search_enabled=False)),
    "drops": node_case(
        "legs only, CV misses 30% of the frames", WALK, 28.0, [(STARTUP_S, "enable")],
        lambda r: fails((r["aborted"] is None, "aborted"), (facing(r, -60), "did not end facing the person"),
                        (r["late_cmds"] == 0, "still stepping while the person stands")),
        world={"drop": 0.3}),
    "waist": node_case(
        "waist and legs with the node's CV; disabled at the end", WALK, 30.0,
        [(0.5, "waist", True), (STARTUP_S, "enable"), (27.0, "disable")],
        lambda r: fails((r["aborted"] is None, "aborted"), (facing(r, -60), "did not end facing the person"),
                        (r["handoffs"] >= 1, "never handed off to the legs"),
                        (r["final"] == "IDLE", "not idle after disable"),
                        (r["final_weight"] == 0, "arm_sdk not released"))),
    "armctl": node_case(
        "legs only; ArmControl holds rt/arm_sdk 8-12 s while the person walks to +60: wait, then catch up",
        [(0, 0), (8.5, 0), (10.5, 60), (40, 60)], 22.0,
        [(STARTUP_S, "enable"), (8.0, "ext_arm", 1.0), (12.0, "ext_arm", 0.0)],
        lambda r: fails((r["aborted"] is None, "aborted"), (r["foreign_cmds"] == 0, "sent leg commands while blocked"),
                        ("LEGS_BLOCKED" in r["events"], "no LEGS_BLOCKED"),
                        (states_between(r, 8.2, 11.9) == {"BLOCKED"}, "status not BLOCKED while blocked"),
                        (facing(r, 60), "did not catch up with the person"))),
    "armctl_waist": node_case(
        "waist allowed; ArmControl takes rt/arm_sdk at 8 s while we hold the waist: let go within 0.5 s",
        [(0, 15), (40, 15)], 18.0,
        [(0.5, "waist", True), (STARTUP_S, "enable"), (8.0, "ext_arm", 1.0), (12.0, "ext_arm", 0.0)],
        lambda r: fails((r["aborted"] is None, "aborted"), ("ARM_SDK_BUSY" in r["events"], "no ARM_SDK_BUSY"),
                        (r["own_weight_after"](8.6, 12.0) == 0, "still publishing weight > 0 after 0.6 s"),
                        (r["foreign_cmds"] == 0, "sent leg commands while blocked"),
                        (r["owned_at"](17.5), "waist not taken back when arm_sdk was free again"),
                        (facing(r, 15), "not facing the person at the end"))),
    "waist_toggle": node_case(
        "waist allowed, switched off at 6 s (hand over to the legs) and on again at 12 s",
        [(0, 15), (8, 15), (10, -30), (40, -30)], 22.0,
        [(0.5, "waist", True), (STARTUP_S, "enable"), (6.0, "waist", False), (12.0, "waist", True)],
        lambda r: fails((r["aborted"] is None, "aborted"),
                        (not r["owned_at"](8.0), "arm_sdk still held 2 s after waist off"),
                        (r["owned_at"](21.0), "waist not taken back after waist on"),
                        (facing(r, -30), "not facing the person"))),
    "cycle": node_case(
        "legs only: enable, disable at 6 s, enable again at 9 s", [(0, 20), (40, 20)], 16.0,
        [(STARTUP_S, "enable"), (6.0, "disable"), (9.0, "enable")],
        lambda r: fails((reply(r, 1)[0] and reply(r, 2)[0], "a command was refused"),
                        (states_between(r, 6.05, 8.9) == {"IDLE"}, "not idle between the sessions"),
                        (r["final"] == "TRACKING", "not tracking at the end"), (facing(r, 20, 10), "not facing"))),
    "fsm": node_case(
        "robot leaves the walking mode at 6 s: FAULT; enable refused until it is back", [(0, 20), (40, 20)], 14.0,
        [(STARTUP_S, "enable"), (6.0, "fsm", 0), (7.0, "enable"), (8.0, "fsm", 801), (9.0, "enable")],
        lambda r: fails(("FSM_NOT_801" in r["events"], "no FSM_NOT_801"),
                        (states_between(r, 6.1, 8.9) == {"FAULT"}, "not FAULT after leaving 801"),
                        (not reply(r, 1)[0] and "FSM_NOT_801" in reply(r, 1)[1], "enable not refused in FSM 0"),
                        (reply(r, 2)[0] and r["final"] == "TRACKING", "did not track again"))),
    "remote": node_case(
        "remote button pressed while the waist is held: FAULT, arm_sdk released", [(0, 10), (40, 10)], 10.0,
        [(0.5, "waist", True), (STARTUP_S, "enable"), (5.0, "keys", 0x20)],
        lambda r: fails((r["aborted"] is not None and r["aborted"].startswith("REMOTE_BUTTON"), "did not abort"),
                        (r["final"] == "FAULT", "not FAULT"), (r["final_weight"] == 0, "arm_sdk not released"),
                        (r["own_weight_after"](5.7, 10.0) == 0, "arm_sdk weight > 0 after the abort ramp"))),
    "body_limit": node_case(
        "person keeps walking around the robot: stop at the body limit (170 deg from home)",
        [(0, 0), (2, 0), (24, 230), (40, 230)], 30.0, [(STARTUP_S, "enable")],
        lambda r: fails((r["aborted"] is None, "aborted"), (r["max_body"] < 176, "turned past the body limit"),
                        ("BODY_LIMIT" in r["events"], "no BODY_LIMIT"))),
    "mirrored_static": node_case(
        "CV with a mirrored axis, person standing at +20 deg: RUNAWAY right at the first turn", [(0, 20), (40, 20)],
        8.0, [(STARTUP_S, "enable")],
        lambda r: fails((r["aborted"] is not None and r["aborted"].startswith("RUNAWAY"), "no RUNAWAY"),
                        (r["max_body"] < 20, "turned too far before stopping")),
        world={"mirrored": True}),
    "mirrored_static_waist": node_case(
        "same with the waist allowed", [(0, 20), (40, 20)], 8.0,
        [(0.5, "waist", True), (STARTUP_S, "enable")],
        lambda r: fails((r["aborted"] is not None and r["aborted"].startswith("RUNAWAY"), "no RUNAWAY"),
                        (r["max_body"] < 15, "turned too far"), (r["final_weight"] == 0, "arm_sdk not released")),
        world={"mirrored": True}),
    "mirrored_walk": node_case(
        "CV with a mirrored axis, person walks off-centre after the start: unverified search keeps the turn bounded",
        [(0, 0), (2, 0), (4, 40), (40, 40)], 16.0, [(STARTUP_S, "enable")],
        lambda r: fails((r["max_body"] < 80, "turned too far away")),
        world={"mirrored": True}),
}


def run_case(impl, key, seed, verbose, quiet):
    sc = SCENARIOS[key]
    w = W.World(W.walk(sc["walk"]), seed=seed, **sc["world"])
    logged = []

    def log(*a):
        s = " ".join(str(x) for x in a)
        logged.append(s)
        if not quiet:
            print("  [%s] %s" % (impl, s))

    print("=" * 30, "%s [%s]: %s" % (key, impl, sc["desc"]))
    res = IMPLS[impl](w, sc, log, verbose)
    tr, trace = res["tracker"], res["trace"]
    e = sorted(w.seen_err)
    t0, t1 = sc["late"]
    r = dict(aborted=next((s.split("ABORT: ", 1)[1] for s in logged if s.startswith("ABORT:")), None),
             handoffs=sum("hand-off to legs" in s for s in logged),
             body=math.degrees(w.yaw), max_body=math.degrees(max(abs(w.yaw_min), abs(w.yaw_max))),
             off_spot=100 * math.hypot(w.x, w.y),
             median=math.degrees(e[len(e) // 2]) if e else float("nan"),
             leg_cmds=len(w.leg_cmd_times), late_cmds=sum(1 for t in w.leg_cmd_times if t0 < t < t1),
             blocked=w.blocked_cmds, foreign_cmds=w.foreign_cmds, arm_msgs=len(w.arm_log), final_weight=w.w,
             events={c for x in trace for c in x["events"]},
             final=trace[-1]["state"] if trace else None, facing_end=bool(trace and trace[-1]["facing"]),
             sign_verified=bool(tr and tr.sign.verified), trace=trace, replies=res["replies"],
             own_weight_after=lambda a, b: sum(1 for t, wt in w.arm_log if a <= t < b and wt > 0),
             owned_at=lambda t: next((x["owned"] for x in trace if x["t"] >= t), None))
    problems = sc["checks"](r) + (["leg command sent while our arm_sdk was engaged"] if r["blocked"] else [])
    if impl == "v1" or not (tr and tr.active):
        problems += ["arm_sdk not released"] if r["final_weight"] > 0 else []
    print("RESULT %-21s %-4s %s | hand-offs %d, body %+.0f deg (max %.0f), off spot %.1f cm, target off centre "
          "median %.1f deg, leg cmds %d (late %d)%s" % (
              key, impl, "PASS" if not problems else "FAIL: " + "; ".join(problems), r["handoffs"], r["body"],
              r["max_body"], r["off_spot"], r["median"], r["leg_cmds"], r["late_cmds"],
              " | " + r["aborted"] if r["aborted"] else ""))
    return not problems


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("scenarios", nargs="*", choices=[[]] + list(SCENARIOS), default=[],
                   help="scenarios to run (default: all)")
    p.add_argument("--impl", choices=["core", "v1", "both"], default="core",
                   help="what to simulate: the core of the ROS node (default), the v1 tracker, or both")
    p.add_argument("--seed", type=int, default=1, help="image noise seed")
    p.add_argument("-v", "--verbose", action="store_true", help="also print the 2 Hz status lines")
    p.add_argument("-q", "--quiet", action="store_true", help="only the RESULT lines")
    p.add_argument("--list", action="store_true", help="list the scenarios and exit")
    a = p.parse_args()
    if a.list:
        for k, sc in SCENARIOS.items():
            print("%-22s %-9s %s" % (k, "/".join(sc["impls"]), sc["desc"]))
        return
    impls = ["core", "v1"] if a.impl == "both" else [a.impl]

    failed = []
    for key in (a.scenarios or list(SCENARIOS)):
        for impl in impls:
            if impl in SCENARIOS[key]["impls"] and not run_case(impl, key, a.seed, a.verbose, a.quiet):
                failed.append("%s [%s]" % (key, impl))
    print("\n%s" % ("ALL PASSED" if not failed else "FAILED: " + ", ".join(failed)))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
