#!/usr/bin/env python3
"""Diagnostic 2 (~45 s): (A) at which rt/arm_sdk weight does the loco controller still execute turn commands,
(B) can the waist be held at an angle WHILE the legs turn, (C) forward drift of in-place turns with/without
an odometry position hold.

A  arm_sdk holds the CURRENT pose (so weight changes move nothing). For weight 1.0, 0.5, 0.25, 0.1, 0.0
   (still publishing) and arm_sdk silent: in-place turn 0.3 rad/s for 1.5 s (5 Hz refresh), directions alternate.
B  only if some weight w* in (0,1) allowed turning: at w*, waist -> +10 deg (measure the real angle), then turn
   the legs right 0.3 rad/s for 1.5 s while the waist holds; then waist back to 0 and fade out.
C  arm_sdk silent: turn +0.4 rad/s for 2.5 s without hold, then -0.4 rad/s for 2.5 s with odometry hold
   (vx/vy = 1.0 * position error in body frame, |v| <= 0.15 m/s). Report forward/lateral displacement.

Logs per step: yaw change, peak leg joint speed (stepping), waist angle, odometry displacement, tilt.
Safety: tilt > 8 deg, stale state, any remote button, displacement > 0.5 m -> stop legs, release arm_sdk, exit.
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
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

WAIST_YAW, WAIST_ROLL, WAIST_PITCH, WEIGHT_IDX = 12, 13, 14, 29
UPPER = [12, 13, 14] + list(range(15, 29))
LEGS = list(range(12))
TILT_MAX = math.radians(8.0)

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
        if p[0] == "V":   # V vx vy vyaw duration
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


def wsend(s):
    try:
        proc.stdin.write(s + "\n")
        proc.stdin.flush()
    except Exception:
        pass


t_w = time.time()
ready = False
while time.time() - t_w < 8:
    try:
        if lines.get(timeout=0.1) == "READY":
            ready = True
            break
    except queue.Empty:
        pass
if not ready:
    log("ABORT: worker not ready")
    proc.kill()
    sys.exit(1)

latest = {"m": None, "t": 0.0, "odom": None}


def on_state(m):
    latest["m"], latest["t"] = m, time.time()


def on_odom(m):
    latest["odom"] = (list(m.position), m.imu_state.rpy[2])


sub = ChannelSubscriber("rt/lowstate", LowState_)
sub.Init(on_state, 10)
sub2 = ChannelSubscriber("rt/lf/odommodestate", SportModeState_)
sub2.Init(on_odom, 10)
t_w = time.time()
while (latest["m"] is None or latest["odom"] is None) and time.time() - t_w < 3:
    time.sleep(0.05)
if latest["m"] is None or latest["odom"] is None:
    log("ABORT: no lowstate/odometry")
    wsend("Q")
    sys.exit(1)
m0 = latest["m"]
rpy0 = list(m0.imu_state.rpy)
keys0 = m0.wireless_remote[2] | (m0.wireless_remote[3] << 8)
home = latest["odom"][0][:2]

arm = {"on": False, "w": 0.0, "q": None, "waist": None, "run": True}
pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
pub.Init()
crc = CRC()


def arm_loop():
    cmd = unitree_hg_msg_dds__LowCmd_()
    while arm["run"]:
        if arm["on"] and arm["q"] is not None:
            for j in UPPER:
                mc = cmd.motor_cmd[j]
                mc.q = arm["waist"] if (j == WAIST_YAW and arm["waist"] is not None) else arm["q"][j]
                mc.dq, mc.tau = 0.0, 0.0
                mc.kp, mc.kd = (240.0, 6.0) if j in (WAIST_YAW, WAIST_ROLL, WAIST_PITCH) else (60.0, 1.5)
            cmd.motor_cmd[WEIGHT_IDX].q = max(0.0, min(1.0, arm["w"]))
            cmd.crc = crc.Crc(cmd)
            pub.Write(cmd)
        time.sleep(0.02)


threading.Thread(target=arm_loop, daemon=True).start()


def ramp_weight(target, dur):
    w0, n = arm["w"], max(1, int(dur / 0.02))
    for k in range(1, n + 1):
        arm["w"] = w0 + (target - w0) * k / n
        time.sleep(0.02)


def ramp_waist(target, dur):
    q0, n = arm["waist"], max(1, int(dur / 0.02))
    for k in range(1, n + 1):
        arm["waist"] = q0 + (target - q0) * (1 - math.cos(math.pi * k / n)) / 2
        time.sleep(0.02)


def body_disp(p_start, yaw_start, p):
    dx, dy = p[0] - p_start[0], p[1] - p_start[1]
    return (math.cos(yaw_start) * dx + math.sin(yaw_start) * dy, -math.sin(yaw_start) * dx + math.cos(yaw_start) * dy)


def observe(duration, vyaw, turn_s, hold=False):
    """In-place turn vyaw for turn_s (5 Hz refresh), observe `duration`. Returns stats dict."""
    t0 = time.time()
    y0 = latest["m"].imu_state.rpy[2]
    p0, oy0 = latest["odom"]
    pk_dq = pk_tilt = pk_disp = 0.0
    next_cmd, stopped = 0.0, False
    q_w = []
    while time.time() - t0 < duration:
        t = time.time() - t0
        m, tm = latest["m"], latest["t"]
        if time.time() - tm > 0.2:
            raise Trip("stale lowstate")
        rpy = m.imu_state.rpy
        tilt = max(abs(wrap(rpy[0] - rpy0[0])), abs(wrap(rpy[1] - rpy0[1])))
        if tilt > TILT_MAX:
            raise Trip("tilt %.1f deg" % math.degrees(tilt))
        if (m.wireless_remote[2] | (m.wireless_remote[3] << 8)) not in (0, keys0):
            raise Trip("remote button")
        p, oy = latest["odom"]
        fwd, lat = body_disp(p0, oy0, p)
        pk_disp = max(pk_disp, math.hypot(fwd, lat))
        if math.hypot(p[0] - home[0], p[1] - home[1]) > 0.5:
            raise Trip("moved > 0.5 m from start")
        pk_tilt = max(pk_tilt, tilt)
        pk_dq = max(pk_dq, max(abs(m.motor_state[j].dq) for j in LEGS))
        q_w.append(m.motor_state[WAIST_YAW].q)
        if t < turn_s and t >= next_cmd:
            vx = vy = 0.0
            if hold:   # position error in the CURRENT body frame
                ex, ey = p0[0] - p[0], p0[1] - p[1]
                bx = math.cos(oy) * ex + math.sin(oy) * ey
                by = -math.sin(oy) * ex + math.cos(oy) * ey
                vx, vy = max(-0.15, min(0.15, 1.0 * bx)), max(-0.15, min(0.15, 1.0 * by))
            wsend("V %.3f %.3f %.3f 0.6" % (vx, vy, vyaw))
            next_cmd += 0.2
        elif t >= turn_s and not stopped:
            wsend("V 0 0 0 0.3")
            stopped = True
        time.sleep(0.01)
    p, oy = latest["odom"]
    fwd, lat = body_disp(p0, oy0, p)
    return dict(dyaw=math.degrees(wrap(latest["m"].imu_state.rpy[2] - y0)), dq=pk_dq, tilt=math.degrees(pk_tilt),
                fwd=fwd * 100, lat=lat * 100, pk=pk_disp * 100,
                waist=(math.degrees(min(q_w)), math.degrees(max(q_w))))


def report(name, r):
    moved = abs(r["dyaw"]) > 3.0 or r["dq"] > 1.0
    log("%-34s | yaw %+6.1f deg | leg dq %.2f | waist %+.1f..%+.1f deg | odom fwd %+5.1f cm lat %+5.1f cm (peak %.1f)"
        " | tilt %.1f | %s" % (name, r["dyaw"], r["dq"], r["waist"][0], r["waist"][1], r["fwd"], r["lat"], r["pk"],
                               r["tilt"], "TURNED" if moved else "no motion"))
    return moved


res = {}
try:
    # ---- A: gating vs weight (pose held, so weight changes move nothing)
    m = latest["m"]
    arm["q"] = {j: m.motor_state[j].q for j in UPPER}
    arm["waist"] = m.motor_state[WAIST_YAW].q
    arm["on"] = True
    ramp_weight(1.0, 1.0)
    sign = 1
    for w in (1.0, 0.5, 0.25, 0.1, 0.0):
        ramp_weight(w, 0.3)
        res[w] = report("A weight %.2f (publishing)" % w, observe(3.5, 0.3 * sign, 1.5))
        sign = -sign
    arm["on"] = False                     # silent
    time.sleep(0.3)
    res["silent"] = report("A arm_sdk silent", observe(3.5, 0.3 * sign, 1.5))
    sign = -sign

    # ---- B: waist held at an angle while legs turn, at the highest partial weight that allowed turning
    partial = [w for w in (0.5, 0.25, 0.1) if res.get(w)]
    if partial:
        w_star = partial[0]
        m = latest["m"]
        arm["q"] = {j: m.motor_state[j].q for j in UPPER}
        arm["waist"] = m.motor_state[WAIST_YAW].q
        arm["w"] = 0.0
        arm["on"] = True
        ramp_weight(w_star, 0.4)
        ramp_waist(min(math.radians(10.0) / w_star, math.radians(25.0)), 1.0)   # linear-blend guess, capped at 25 deg
        time.sleep(0.6)
        q_real = math.degrees(latest["m"].motor_state[WAIST_YAW].q)
        log("B weight %.2f: waist command %.1f deg -> real waist %.1f deg (blend gain %.2f)" % (
            w_star, math.degrees(arm["waist"]), q_real, q_real / max(1e-6, math.degrees(arm["waist"]))))
        report("B weight %.2f + waist held + legs" % w_star, observe(3.5, -0.3, 1.5))
        ramp_waist(0.0, 1.0)
        ramp_weight(0.0, 0.4)
        arm["on"] = False
        time.sleep(0.3)
    else:
        log("B skipped: no partial weight allowed turning")

    # ---- C: drift of in-place turns (arm_sdk silent)
    report("C turn +0.4 rad/s, NO position hold", observe(4.0, 0.4, 2.5, hold=False))
    report("C turn -0.4 rad/s, WITH odometry hold", observe(4.0, -0.4, 2.5, hold=True))
except BaseException as e:  # noqa: BLE001
    log("TRIP:", repr(e), "-> stopping legs, releasing arm_sdk")
    wsend("V 0 0 0 0.3")
    if arm["on"]:
        w0 = arm["w"]
        for k in range(1, 26):
            arm["w"] = w0 * (1 - k / 25)
            time.sleep(0.02)
        time.sleep(0.2)
finally:
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, signal.SIG_IGN)
    if arm["on"] and arm["w"] > 0:
        ramp_weight(0.0, 0.5)
    arm["run"] = False
    wsend("Q")
    try:
        proc.stdin.close()
        proc.wait(timeout=3)
    except Exception:
        proc.kill()
    p = latest["odom"][0]
    log("done | loco acks ok %d, failed %d | total displacement from start %.1f cm" % (
        acks["ok"], acks["bad"], 100 * math.hypot(p[0] - home[0], p[1] - home[1])))
