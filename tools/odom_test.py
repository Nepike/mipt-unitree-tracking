#!/usr/bin/env python3
"""Odometry frame check (~12 s): how do rt/lf/odommodestate position axes relate to the robot heading?

  A  stand 2 s                       -> odometry drift while standing
  B  forward 0.1 m/s for 1.5 s, settle 2 s
  C  back    0.1 m/s for 1.5 s, settle 2 s
For B/C: displacement (dx, dy) in the odometry frame, its direction vs the heading from the odometry message
(imu_state.rpy[2]) and from rt/lowstate IMU, and the odometry velocity field. arm_sdk is never touched.
Safety: tilt > 8 deg, stale state, any remote button, > 0.4 m from start -> stop.
"""
import math
import queue
import signal
import subprocess
import sys
import threading
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

WORKER = r"""
import signal, sys, time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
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
            say("ACK %d" % c.SetVelocity(float(p[1]), float(p[2]), float(p[3]), float(p[4])))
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


def _sig(signum, _f):
    raise Trip("signal %d" % signum)


for s in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
    signal.signal(s, _sig)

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


def wsend(s):
    try:
        proc.stdin.write(s + "\n")
        proc.stdin.flush()
    except Exception:
        pass


t_w = time.time()
while True:
    try:
        if lines.get(timeout=0.2) == "READY":
            break
    except queue.Empty:
        pass
    if time.time() - t_w > 8:
        log("ABORT: worker not ready")
        proc.kill()
        sys.exit(1)

S = {"low": None, "low_t": 0.0, "odom": None}


def on_low(m):
    S["low"], S["low_t"] = m, time.time()


def on_odom(m):
    S["odom"] = (m.position[0], m.position[1], m.imu_state.rpy[2], m.velocity[0], m.velocity[1])


ChannelSubscriber("rt/lowstate", LowState_).Init(on_low, 10)
ChannelSubscriber("rt/lf/odommodestate", SportModeState_).Init(on_odom, 10)
t_w = time.time()
while (S["low"] is None or S["odom"] is None) and time.time() - t_w < 3:
    time.sleep(0.05)
if S["low"] is None or S["odom"] is None:
    log("ABORT: no state")
    wsend("Q")
    sys.exit(1)
rpy0 = list(S["low"].imu_state.rpy)
keys0 = S["low"].wireless_remote[2] | (S["low"].wireless_remote[3] << 8)
home = S["odom"][:2]


def run(name, vx, move_s, total_s):
    o0, y_imu0 = S["odom"], S["low"].imu_state.rpy[2]
    t0, nxt, stopped, vmax = time.time(), 0.0, move_s <= 0, [0.0, 0.0]
    while time.time() - t0 < total_s:
        t = time.time() - t0
        m = S["low"]
        if time.time() - S["low_t"] > 0.2:
            raise Trip("stale lowstate")
        tilt = max(abs(wrap(m.imu_state.rpy[0] - rpy0[0])), abs(wrap(m.imu_state.rpy[1] - rpy0[1])))
        if tilt > math.radians(8):
            raise Trip("tilt")
        if (m.wireless_remote[2] | (m.wireless_remote[3] << 8)) not in (0, keys0):
            raise Trip("remote button")
        o = S["odom"]
        if math.hypot(o[0] - home[0], o[1] - home[1]) > 0.4:
            raise Trip("> 0.4 m from start")
        if abs(o[3]) > abs(vmax[0]):
            vmax[0] = o[3]
        if abs(o[4]) > abs(vmax[1]):
            vmax[1] = o[4]
        if t < move_s and t >= nxt:
            wsend("V %.2f 0 0 0.6" % vx)
            nxt += 0.2
        elif t >= move_s and not stopped:
            wsend("V 0 0 0 0.3")
            stopped = True
        time.sleep(0.01)
    o1, y_imu1 = S["odom"], S["low"].imu_state.rpy[2]
    dx, dy = o1[0] - o0[0], o1[1] - o0[1]
    d = math.hypot(dx, dy)
    ang = math.degrees(math.atan2(dy, dx)) if d > 0.01 else float("nan")
    log("%-26s | odom d=(%+.3f, %+.3f) m |d|=%.3f dir %+7.1f deg | odom yaw %+6.1f deg, lowstate yaw %+6.1f deg | "
        "dir-odomyaw %+7.1f, dir-imuyaw %+7.1f | peak odom vel (%+.2f, %+.2f)" % (
            name, dx, dy, d, ang, math.degrees(o0[2]), math.degrees(y_imu0),
            math.degrees(wrap(math.radians(ang) - o0[2])) if d > 0.01 else float("nan"),
            math.degrees(wrap(math.radians(ang) - y_imu0)) if d > 0.01 else float("nan"), vmax[0], vmax[1]))


try:
    run("A stand still 2 s", 0.0, 0.0, 2.0)
    run("B forward 0.1 m/s 1.5 s", 0.1, 1.5, 3.5)
    run("C back 0.1 m/s 1.5 s", -0.1, 1.5, 3.5)
except BaseException as e:  # noqa: BLE001
    log("TRIP:", repr(e), "-> stop")
    wsend("V 0 0 0 0.3")
finally:
    for s in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(s, signal.SIG_IGN)
    wsend("Q")
    try:
        proc.stdin.close()
        proc.wait(timeout=3)
    except Exception:
        proc.kill()
    o = S["odom"]
    log("done | acks ok %d failed %d | net displacement %.1f cm" % (
        acks["ok"], acks["bad"], 100 * math.hypot(o[0] - home[0], o[1] - home[1])))
