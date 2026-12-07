#!/usr/bin/env python3
"""Why are in-place turn commands ignored during tracking? Runs 4 short steps, ~25 s total.

  1  single SetVelocity(0,0,+0.3, 1.0)                     - known good (turned +7 deg in the first test)
  2  SetVelocity(0,0,-0.3, 0.6) refreshed at 5 Hz for 2 s  - what the tracker does
  3  single SetVelocity(0,0,+0.3, 3.0), stop at 2 s        - long command (like g1pilot), but bounded
  4  arm_sdk engaged (upper body held in place, weight 1) + the first pattern above that turned the robot
     (direction -), then arm_sdk released. Skipped if none of 1-3 moved the robot.

Directions alternate so the robot ends up near its start heading. For every step: FSM id/mode before,
yaw change, peak yaw rate, peak leg joint speed (stepping indicator), peak tilt.
Safety: tilt > 8 deg, stale lowstate or any remote button -> stop legs, release arm_sdk, exit.
Loco RPC runs in a separate process (same reason as in red_tracker.py); every command is time-bounded,
and the worker sends a stop on any exit.
"""
import math
import queue
import signal
import subprocess
import sys
import threading
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

WAIST_YAW, WAIST_ROLL, WAIST_PITCH, WEIGHT_IDX = 12, 13, 14, 29
UPPER = [12, 13, 14] + list(range(15, 29))
LEGS = list(range(12))
TILT_MAX = math.radians(8.0)

WORKER = r"""
import json, signal, sys, time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.g1.loco.g1_loco_api import ROBOT_API_ID_LOCO_GET_FSM_ID, ROBOT_API_ID_LOCO_GET_FSM_MODE
def _bye(*_):
    raise SystemExit(0)
for s in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
    signal.signal(s, _bye)
def say(m):
    try:
        print(m, flush=True)
    except Exception:
        pass
ChannelFactoryInitialize(0, "eth0")
c = LocoClient(); c.SetTimeout(1.0); c.Init(); time.sleep(0.3)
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
        if p[0] == "V":
            say("ACK %d" % c.SetVelocity(0.0, 0.0, float(p[1]), float(p[2])))
        elif p[0] == "F":
            out = []
            for api in (ROBOT_API_ID_LOCO_GET_FSM_ID, ROBOT_API_ID_LOCO_GET_FSM_MODE):
                code, data = c._Call(api, "{}")
                out.append(str(json.loads(data)["data"]) if code == 0 and data else "err%d" % code)
            say("FSM id=%s mode=%s" % tuple(out))
finally:
    for _ in range(3):
        try:
            if c.SetVelocity(0.0, 0.0, 0.0, 0.3) == 0:
                break
        except Exception:
            pass
    say("STOPPED")
"""


class Trip(Exception):
    pass


def log(*a):
    try:
        print(*a, flush=True)
    except Exception:
        pass


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _on_signal(signum, _frame):
    raise Trip("signal %d" % signum)


for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
    signal.signal(sig, _on_signal)

ChannelFactoryInitialize(0, "eth0")

proc = subprocess.Popen([sys.executable, "-u", "-c", WORKER], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT, text=True, bufsize=1)
lines = queue.Queue()
acks = {"ok": 0, "bad": 0}


def reader():
    for ln in proc.stdout:
        ln = ln.strip()
        if ln.startswith("ACK "):
            acks["ok" if ln == "ACK 0" else "bad"] += 1
        elif ln:
            lines.put(ln)


threading.Thread(target=reader, daemon=True).start()


def wait_line(prefix, timeout):
    t_end = time.time() + timeout
    while time.time() < t_end:
        try:
            ln = lines.get(timeout=0.1)
        except queue.Empty:
            continue
        if ln.startswith(prefix):
            return ln
        log("[worker]", ln)
    return None


def wsend(s):
    try:
        proc.stdin.write(s + "\n")
        proc.stdin.flush()
    except Exception:
        pass


if not wait_line("READY", 8.0):
    log("ABORT: worker not ready")
    proc.kill()
    sys.exit(1)

latest = {"m": None, "t": 0.0}


def on_state(m):
    latest["m"], latest["t"] = m, time.time()


sub = ChannelSubscriber("rt/lowstate", LowState_)
sub.Init(on_state, 10)
t_w = time.time()
while latest["m"] is None and time.time() - t_w < 3:
    time.sleep(0.05)
if latest["m"] is None:
    log("ABORT: no lowstate")
    wsend("Q")
    sys.exit(1)
m0 = latest["m"]
rpy0 = list(m0.imu_state.rpy)
wr0 = list(m0.wireless_remote)
keys0 = wr0[2] | (wr0[3] << 8)

# ---- arm_sdk holder (used only in step 4)
arm = {"on": False, "w": 0.0, "q": None, "run": True}
pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
pub.Init()
crc = CRC()


def arm_loop():
    cmd = unitree_hg_msg_dds__LowCmd_()
    while arm["run"]:
        if arm["on"] and arm["q"] is not None:
            for j in UPPER:
                mc = cmd.motor_cmd[j]
                mc.q, mc.dq, mc.tau = arm["q"][j], 0.0, 0.0
                mc.kp, mc.kd = (240.0, 6.0) if j in (WAIST_YAW, WAIST_ROLL, WAIST_PITCH) else (60.0, 1.5)
            cmd.motor_cmd[WEIGHT_IDX].q = max(0.0, min(1.0, arm["w"]))
            cmd.crc = crc.Crc(cmd)
            pub.Write(cmd)
        time.sleep(0.02)


threading.Thread(target=arm_loop, daemon=True).start()


def observe(duration, schedule):
    """Run for `duration` s, firing schedule(t) each tick; returns (yaw change, peak yaw rate, peak leg dq, peak tilt)."""
    t0 = time.time()
    y0 = latest["m"].imu_state.rpy[2]
    pk_rate = pk_dq = pk_tilt = 0.0
    while time.time() - t0 < duration:
        t = time.time() - t0
        schedule(t)
        m, tm = latest["m"], latest["t"]
        if time.time() - tm > 0.2:
            raise Trip("stale lowstate")
        rpy = m.imu_state.rpy
        tilt = max(abs(wrap(rpy[0] - rpy0[0])), abs(wrap(rpy[1] - rpy0[1])))
        if tilt > TILT_MAX:
            raise Trip("tilt %.1f deg" % math.degrees(tilt))
        keys = m.wireless_remote[2] | (m.wireless_remote[3] << 8)
        if keys != 0 and keys != keys0:
            raise Trip("remote button")
        pk_tilt = max(pk_tilt, tilt)
        pk_rate = max(pk_rate, abs(m.imu_state.gyroscope[2]))
        pk_dq = max(pk_dq, max(abs(m.motor_state[j].dq) for j in LEGS))
        time.sleep(0.01)
    return math.degrees(wrap(latest["m"].imu_state.rpy[2] - y0)), pk_rate, pk_dq, math.degrees(pk_tilt)


def once(at, cmd):
    fired = {"x": False}

    def f(t):
        if not fired["x"] and t >= at:
            wsend(cmd)
            fired["x"] = True
    return f


def single(v, dur):
    return once(0.0, "V %.2f %.2f" % (v, dur))


def refresh(v):
    st = {"next": 0.0}

    def f(t):
        if t < 2.0 and t >= st["next"]:
            wsend("V %.2f 0.60" % v)
            st["next"] += 0.2
        elif t >= 2.0 and st["next"] < 99:
            wsend("V 0.00 0.30")
            st["next"] = 99
    return f


def long_then_stop(v):
    a, b = once(0.0, "V %.2f 3.00" % v), once(2.0, "V 0.00 0.30")
    return lambda t: (a(t), b(t))


def fsm():
    wsend("F")
    return wait_line("FSM", 4.0) or "FSM ?"


results = {}
patterns = {1: lambda s: single(0.3 * s, 1.0), 2: lambda s: refresh(0.3 * s), 3: lambda s: long_then_stop(0.3 * s)}
names = {1: "single 1.0 s", 2: "refresh 0.6 s @5 Hz", 3: "single 3.0 s + stop"}
try:
    for step, sign in ((1, +1), (2, -1), (3, +1)):
        f = fsm()
        ok0 = acks["ok"]
        dyaw, rate, dq, tilt = observe(4.5, patterns[step](sign))
        moved = abs(dyaw) > 3.0 or dq > 1.0
        results[step] = moved
        log("step %d %-22s dir %+d | %s | yaw %+6.1f deg  peak rate %.2f rad/s  peak leg dq %.2f rad/s  tilt %.1f deg"
            " | acks +%d | %s" % (step, names[step], sign, f, dyaw, rate, dq, tilt, acks["ok"] - ok0,
                                  "MOVED" if moved else "no motion"))
        time.sleep(1.5)

    working = [s for s in (1, 2, 3) if results.get(s)]
    if not working:
        log("step 4 skipped: none of the patterns moved the robot even without arm_sdk")
    else:
        step = working[0]
        f = fsm()
        m = latest["m"]
        arm["q"] = {j: m.motor_state[j].q for j in UPPER}
        arm["on"] = True
        for k in range(1, 76):                       # 1.5 s ramp in
            arm["w"] = k / 75
            time.sleep(0.02)
        ok0 = acks["ok"]
        dyaw, rate, dq, tilt = observe(4.5, patterns[step](-1))
        moved = abs(dyaw) > 3.0 or dq > 1.0
        log("step 4 arm_sdk ON + %-15s dir -1 | %s | yaw %+6.1f deg  peak rate %.2f rad/s  peak leg dq %.2f rad/s"
            "  tilt %.1f deg | acks +%d | %s" % (names[step], f, dyaw, rate, dq, tilt, acks["ok"] - ok0,
                                                 "MOVED" if moved else "no motion"))
        for k in range(1, 76):                       # 1.5 s ramp out
            arm["w"] = 1 - k / 75
            time.sleep(0.02)
        arm["w"] = 0.0
        time.sleep(0.2)
except BaseException as e:  # noqa: BLE001
    log("TRIP:", repr(e), "-> stopping legs, releasing arm_sdk")
    wsend("V 0.00 0.30")
    if arm["on"]:
        w0 = arm["w"]
        for k in range(1, 26):
            arm["w"] = w0 * (1 - k / 25)
            time.sleep(0.02)
        arm["w"] = 0.0
        time.sleep(0.2)
finally:
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, signal.SIG_IGN)
    arm["run"] = False
    wsend("Q")
    try:
        proc.stdin.close()
        proc.wait(timeout=3)
    except Exception:
        proc.kill()
    log("done | loco acks ok %d, failed %d | final %s" % (
        acks["ok"], acks["bad"], "arm_sdk released" if arm["on"] else "arm_sdk never engaged"))
