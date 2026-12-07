#!/usr/bin/env python3
"""Offline simulation of the tracker's control logic - no robot, no camera, no Unitree SDK needed.

The real tracker code (tracker/red_tracker.py, function run_robot) runs unchanged against a fake robot and a fake
camera. The fake robot reproduces what was measured on the real G1 (see docs/robot-notes.md):

  * waist follows rt/arm_sdk commands (~80 ms lag); without arm_sdk Unitree pulls the waist back to 0
  * loco velocity commands arrive with a 0.25 s delay and are IGNORED while rt/arm_sdk weight > 0
  * turn rate is ~0.7x the command; commands below 0.3 rad/s are executed very sluggishly (marching)
  * a small translation command without turning is not executed - the robot only marches in place and the
    odometry drifts (~3 cm/s)
  * turning in place walks the robot slightly forward
  * the camera (75 deg HFOV, ~12 fps) sits on the torso; image noise grows while the robot steps

A virtual person walks along a scripted world bearing. Each scenario prints what the tracker logged plus a
summary, and is checked against expectations (PASS / FAIL). Exit code 0 = all scenarios passed.

  python sim/simulate.py                 # all scenarios
  python sim/simulate.py walk stop -v    # selected scenarios, with the tracker's 2 Hz status lines

Runs in real time (each scenario 8-26 s). Needs only Python 3.8+; OpenCV/numpy are stubbed if not installed.
"""
import argparse
import collections
import importlib.util
import math
import os
import random
import signal
import sys
import threading
import time
import types


# ----------------------------------------------------------------------------- stubs and mocks
def _stub_if_missing(name):
    try:
        __import__(name)
    except ImportError:          # the simulation never touches the real camera/image code
        sys.modules[name] = types.ModuleType(name)


_stub_if_missing("cv2")
_stub_if_missing("numpy")

for _n in ["unitree_sdk2py", "unitree_sdk2py.core", "unitree_sdk2py.g1", "unitree_sdk2py.g1.loco", "unitree_sdk2py.idl",
           "unitree_sdk2py.idl.unitree_hg", "unitree_sdk2py.idl.unitree_hg.msg", "unitree_sdk2py.idl.unitree_go",
           "unitree_sdk2py.idl.unitree_go.msg", "unitree_sdk2py.utils"]:
    _m = types.ModuleType(_n)
    _m.__path__ = []
    sys.modules[_n] = _m

L = threading.Lock()
SIM = {}
RUN = {"id": 0}                  # bumped per scenario so the previous scenario's physics threads stop


def reset():
    SIM.clear()
    SIM.update(q=0.0, yaw=0.0, rate=0.0, w=0.0, qc=0.0, arm_t=0.0, x=0.0, y=0.0, vxb=0.0, vyb=0.0, ox=0.0,
               cmdq=collections.deque(), cmd=(0.0, 0.0, 0.0), cmd_until=0.0, blocked=0, cmd_log=[], marching=False)


def arm_engaged(now):
    return SIM["w"] > 1e-6 and now - SIM["arm_t"] < 0.2


class _MotorCmd:
    def __init__(self):
        self.q = self.dq = self.tau = self.kp = self.kd = 0.0


class _LowCmd:
    def __init__(self):
        self.motor_cmd = [_MotorCmd() for _ in range(35)]
        self.crc = 0


class _Publisher:
    def __init__(self, *_a):
        pass

    def Init(self):
        pass

    def Write(self, c):
        with L:
            SIM["w"], SIM["qc"], SIM["arm_t"] = c.motor_cmd[29].q, c.motor_cmd[12].q, time.time()


class _MotorState:
    def __init__(self):
        self.q = self.dq = self.tau_est = 0.0


class _Imu:
    def __init__(self):
        self.rpy = [0.0, 0.0, 0.0]
        self.gyroscope = [0.0, 0.0, 0.0]


class _LowState:
    def __init__(self):
        self.motor_state = [_MotorState() for _ in range(35)]
        self.imu_state = _Imu()
        self.wireless_remote = [0] * 40


class _Odom:
    def __init__(self, x, y, yaw):
        self.position = [x, y, 0.73]
        self.imu_state = _Imu()
        self.imu_state.rpy[2] = yaw


def physics(now, dt):
    # waist: ours while arm_sdk is engaged, otherwise Unitree's controller pulls it back to 0
    if arm_engaged(now):
        SIM["q"] += (SIM["w"] * SIM["qc"] - SIM["q"]) * min(1, dt / 0.08)
    else:
        SIM["q"] += (0 - SIM["q"]) * min(1, dt / 0.15)
    # loco commands: 0.25 s transport delay, ignored while arm_sdk weight > 0
    while SIM["cmdq"] and SIM["cmdq"][0][0] <= now:
        _, c, dur = SIM["cmdq"].popleft()
        SIM["cmd"], SIM["cmd_until"] = c, now + dur
    vx, vy, vyaw = SIM["cmd"] if (now < SIM["cmd_until"] and not arm_engaged(now)) else (0.0, 0.0, 0.0)
    marching = abs(vyaw) < 0.05 and 0 < math.hypot(vx, vy) < 0.3      # small pure translation: marches, no motion
    if marching:
        vx = vy = 0.0
        SIM["ox"] += 0.03 * dt                                          # odometry drifts while marching
    eff = vyaw * (0.7 if abs(vyaw) >= 0.3 else 0.25)                    # sluggish small turn commands
    SIM["marching"] = marching or 0 < abs(vyaw) < 0.3
    SIM["rate"] += (eff - SIM["rate"]) * min(1, dt / 0.3)
    SIM["yaw"] += SIM["rate"] * dt
    drift = 0.06 * abs(SIM["rate"]) / 0.4                               # turning in place walks forward a bit
    SIM["vxb"] += (vx + drift - SIM["vxb"]) * min(1, dt / 0.3)
    SIM["vyb"] += (vy - SIM["vyb"]) * min(1, dt / 0.3)
    c, s = math.cos(SIM["yaw"]), math.sin(SIM["yaw"])
    SIM["x"] += (c * SIM["vxb"] - s * SIM["vyb"]) * dt
    SIM["y"] += (s * SIM["vxb"] + c * SIM["vyb"]) * dt


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class _Subscriber:
    def __init__(self, topic, _typ):
        self.topic = topic

    def Init(self, cb, _n):
        threading.Thread(target=self._run, args=(cb, RUN["id"]), daemon=True).start()

    def _run(self, cb, my_run):
        last = time.time()
        while RUN["id"] == my_run:
            now = time.time()
            if self.topic == "rt/lowstate":                             # 250 Hz is plenty for the logic
                dt, last = now - last, now
                with L:
                    physics(now, dt)
                    st = _LowState()
                    st.motor_state[12].q = SIM["q"]
                    st.imu_state.rpy[2] = _wrap(SIM["yaw"])
                    st.imu_state.gyroscope[2] = SIM["rate"]
                    for j in range(12):
                        st.motor_state[j].dq = abs(SIM["rate"]) * 5 + math.hypot(SIM["vxb"], SIM["vyb"]) * 10 + \
                            (2.0 if SIM["marching"] else 0.0)
                cb(st)
                time.sleep(0.004)
            else:                                                       # rt/lf/odommodestate, 20 Hz
                with L:
                    o = _Odom(SIM["x"] + SIM["ox"], SIM["y"], _wrap(SIM["yaw"]))
                cb(o)
                time.sleep(0.05)


class _LocoClient:
    def SetTimeout(self, _t):
        pass

    def Init(self):
        pass

    def _Call(self, _api, _p):
        return 0, "{\"data\":801}"                                      # walking mode


sys.modules["unitree_sdk2py.core.channel"] = types.SimpleNamespace(
    ChannelFactoryInitialize=lambda *a: None, ChannelPublisher=_Publisher, ChannelSubscriber=_Subscriber)
sys.modules["unitree_sdk2py.g1.loco.g1_loco_api"] = types.SimpleNamespace(ROBOT_API_ID_LOCO_GET_FSM_ID=7001)
sys.modules["unitree_sdk2py.g1.loco.g1_loco_client"] = types.SimpleNamespace(LocoClient=_LocoClient)
sys.modules["unitree_sdk2py.idl.default"] = types.SimpleNamespace(unitree_hg_msg_dds__LowCmd_=_LowCmd)
sys.modules["unitree_sdk2py.idl.unitree_hg.msg.dds_"] = types.SimpleNamespace(LowCmd_=object, LowState_=object)
sys.modules["unitree_sdk2py.idl.unitree_go.msg.dds_"] = types.SimpleNamespace(SportModeState_=object)
sys.modules["unitree_sdk2py.utils.crc"] = types.SimpleNamespace(CRC=lambda: types.SimpleNamespace(Crc=lambda c: 0))


def load_tracker(path):
    if "red_tracker" in sys.modules:             # pre-loaded (e.g. bundled into a single file)
        return sys.modules["red_tracker"]
    spec = importlib.util.spec_from_file_location("red_tracker", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# ----------------------------------------------------------------------------- scenarios
F_PX = 320 / math.tan(math.radians(37.5))        # 640 px wide, 75 deg HFOV


def walk(points):
    """Person's world bearing (deg, + = left of the robot's start heading) as a piecewise-linear walk."""
    def f(t):
        for (t0, d0), (t1, d1) in zip(points, points[1:]):
            if t0 <= t < t1:
                return math.radians(d0 + (d1 - d0) * (t - t0) / (t1 - t0))
        return math.radians(points[-1][1])
    return f


def run_case(tr, name, scen, duration, mirrored=False, off_torso=False, show_status=False):
    RUN["id"] += 1
    time.sleep(0.1)
    reset()
    tr.STOP.clear()
    seen_err, logged = [], []

    class FakeLegs:
        proc = True                              # LegTurner.command/stop_now check `self.proc is None`

        def __init__(self, _enabled):
            self.failed = False
            self.sent = self.acks = self.fails = 0
            self.lat_ms = []
            self.active, self.cur_vyaw, self.last_sent = False, 0.0, 0.0

        def _send(self, vx, vy, vyaw, d):
            self.sent += 1
            self.acks += 1
            with L:
                now = time.time()
                if abs(vx) + abs(vy) + abs(vyaw) > 1e-6:
                    SIM["cmd_log"].append(now)
                    if arm_engaged(now):
                        SIM["blocked"] += 1
                SIM["cmdq"].append((now + 0.25, (vx, vy, vyaw), d))

        command = tr.LegTurner.command
        stop_now = tr.LegTurner.stop_now

        def close(self):
            self.stop_now()

    class FakeVision:
        def __init__(self):
            self.t0 = time.time()
            self.res, self.seen = None, 0.0
            self.width, self.f_px = 640, F_PX
            self.flow, self.prev = [], None

        def snapshot(self):
            now = time.time()
            with L:
                head = SIM["yaw"] + (0.0 if off_torso else SIM["q"])
                stepping = abs(SIM["rate"]) > 0.05
            if self.prev is None or now - self.prev[0] > 0.08:         # ~12 fps
                if self.prev is not None:
                    dx = (-1 if mirrored else 1) * F_PX * _wrap(head - self.prev[1]) + random.gauss(0, 0.1)
                    self.flow.append((self.prev[0], now, dx, 0.9))
                    th = _wrap(scen(now - self.t0) - head) + random.gauss(0, math.radians(1.0 if stepping else 0.3))
                    if abs(th) < math.radians(37.5):
                        self.res = dict(t=now, cx=0, cy=0, ex=0, theta=(th if mirrored else -th), area=0.05,
                                        bbox=(0, 0, 1, 1), edge=abs(th) > math.radians(34))
                        self.seen = now
                        seen_err.append(abs(th))
                self.prev = (now, head)
            return self.res, self.seen, 0, 0

        def flow_after(self, t):
            return [e for e in self.flow if e[1] > t]

        def preview_b64(self):
            return None

    args = argparse.Namespace(shadow=False, limit_deg=45.0, vmax_deg=60.0, deadband_deg=1.5, amax=4.0, kp=2.5,
                              no_body_turn=False, turn_on_deg=28.0, k_body=1.2, vyaw_max=0.6, body_limit_deg=170.0,
                              no_hold=False, cam_lat=0.06, duration=duration, invert=False, preview_every=0)
    print("=" * 30, name)
    real_log, real_legs = tr.log, tr.LegTurner

    def filtered_log(*a):
        s = " ".join(str(x) for x in a)
        logged.append(s)
        is_status = " w=" in s and s[:7].strip().rstrip("s").replace(".", "").isdigit()
        if show_status or not is_status:
            real_log(*a)

    tr.log, tr.LegTurner = filtered_log, FakeLegs
    t0 = time.time()
    try:
        tr.run_robot(args, FakeVision())
    finally:
        tr.log, tr.LegTurner = real_log, real_legs
        signal.signal(signal.SIGINT, signal.default_int_handler)  # run_robot ignores Ctrl+C at its end
    t_end = t0 + 1.5 + duration                                     # ramp-in + tracking
    e = sorted(seen_err)
    return dict(
        aborted=next((s for s in logged if s.startswith("ABORT:")), None),
        handoffs=sum("hand-off to legs" in s for s in logged),
        body=math.degrees(SIM["yaw"]),
        off_spot=100 * math.hypot(SIM["x"], SIM["y"]),
        median=math.degrees(e[len(e) // 2]) if e else float("nan"),
        leg_cmds=len(SIM["cmd_log"]),
        late_cmds=sum(1 for t in SIM["cmd_log"] if t_end - 4.0 < t < t_end),
        blocked=SIM["blocked"],
        final_weight=SIM["w"])


SCENARIOS = {
    # key: (description, person walk, duration s, kwargs, checks(result) -> list of failures)
    "walk": ("stands, walks left to +100, stands, walks right to -60",
             walk([(0, 10), (3, 10), (6.6, 100), (10.6, 100), (16, -60), (40, -60)]), 24.0, {},
             lambda r: [m for c, m in [(r["aborted"] is None, "aborted"),
                                       (abs(r["body"] - (-60)) < 15, "did not end facing the person"),
                                       (r["late_cmds"] == 0, "still stepping while the person stands")] if not c]),
    "small": ("only small moves (+-15 deg): waist only, legs never",
              walk([(0, 0), (2, 0), (4, 15), (6, -12), (8, 8), (10, 0), (40, 0)]), 12.0, {},
              lambda r: [m for c, m in [(r["aborted"] is None, "aborted"), (r["leg_cmds"] == 0, "used the legs"),
                                        (r["median"] < 4, "tracking error too large")] if not c]),
    "fastoff": ("walks off fast right at the start, later comes back across",
                walk([(0, 0), (1.0, 0), (3.3, 70), (12, 70), (15.5, -35), (40, -35)]), 20.0, {},
                lambda r: [m for c, m in [(r["aborted"] is None, "aborted"),
                                          (abs(r["body"] - (-35)) < 15, "did not end facing the person")] if not c]),
    "stop": ("walks left to +60, then stands still: must stop stepping and go back to the waist",
             walk([(0, 0), (2, 0), (4.5, 60), (40, 60)]), 18.0, {},
             lambda r: [m for c, m in [(r["aborted"] is None, "aborted"),
                                       (abs(r["body"] - 60) < 15, "did not end facing the person"),
                                       (r["late_cmds"] == 0, "still stepping while the person stands")] if not c]),
    "mirrored": ("mirrored camera: the sign/mount check must abort",
                 walk([(0, 0), (1.5, 0), (3.5, 40), (40, 40)]), 8.0, {"mirrored": True},
                 lambda r: [] if r["aborted"] and "sign/mount check FAILED" in r["aborted"] else ["did not abort"]),
    "offtorso": ("camera not on the torso: legs must stay off, no abort",
                 walk([(0, 0), (1.5, 0), (3.5, 40), (40, 40)]), 8.0, {"off_torso": True},
                 lambda r: [m for c, m in [(r["aborted"] is None, "aborted"),
                                           (r["leg_cmds"] == 0, "used the legs")] if not c]),
}


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("scenarios", nargs="*", choices=[[]] + list(SCENARIOS), default=[],
                   help="scenarios to run (default: all): " + ", ".join(SCENARIOS))
    p.add_argument("-v", "--verbose", action="store_true", help="also print the tracker's 2 Hz status lines")
    p.add_argument("--tracker", default=os.path.join(here, "..", "tracker", "red_tracker.py"))
    a = p.parse_args()
    tr = load_tracker(a.tracker)

    failed = []
    for key in (a.scenarios or list(SCENARIOS)):
        desc, scen, duration, kw, checks = SCENARIOS[key]
        r = run_case(tr, "%s: %s" % (key, desc), scen, duration, show_status=a.verbose, **kw)
        problems = checks(r) + (["leg command sent while arm_sdk engaged"] if r["blocked"] else []) + \
            (["arm_sdk not released"] if r["final_weight"] > 0 else [])
        print("RESULT %-8s %s | hand-offs %d, body %+.0f deg, off spot %.1f cm, target off centre median %.1f deg, "
              "leg cmds %d (last 4 s: %d)%s" % (
                  key, "PASS" if not problems else "FAIL: " + "; ".join(problems), r["handoffs"], r["body"],
                  r["off_spot"], r["median"], r["leg_cmds"], r["late_cmds"],
                  " | " + r["aborted"] if r["aborted"] else ""))
        if problems:
            failed.append(key)
    print("\n%s" % ("ALL PASSED" if not failed else "FAILED: " + ", ".join(failed)))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
