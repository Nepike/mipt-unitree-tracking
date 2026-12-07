#!/usr/bin/env python3
"""G1 waist-yaw test via rt/arm_sdk: ramp weight in, waist 0 -> +10 -> -10 -> 0 deg, ramp out.
Arms and waist roll/pitch are held at their start positions. Aborts (smooth weight ramp-out) on:
stale lowstate, IMU roll/pitch change > 8 deg, waist tracking error > 20 deg, arm drift > 20 deg."""
import json
import math
import signal
import sys
import threading
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.g1.loco.g1_loco_api import ROBOT_API_ID_LOCO_GET_FSM_ID
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

DT = 0.02
WAIST_YAW, WAIST_ROLL, WAIST_PITCH, WEIGHT_IDX = 12, 13, 14, 29
ARMS = list(range(15, 29))
UPPER = [WAIST_YAW, WAIST_ROLL, WAIST_PITCH] + ARMS
KP_ARM, KD_ARM = 60.0, 1.5          # official arm_sdk example
KP_WAIST, KD_WAIST = 240.0, 6.0     # official ROS2 example (kp*4, kd*4 for waist)
AMP = math.radians(10.0)

ABORT_TILT = math.radians(8.0)
ABORT_WAIST_ERR = math.radians(20.0)
ABORT_ARM_DRIFT = math.radians(20.0)
STALE_S = 0.1


class Stop(Exception):
    pass


def on_signal(signum, _frame):
    raise Stop(f"signal {signum}")


signal.signal(signal.SIGTERM, on_signal)
signal.signal(signal.SIGHUP, on_signal)


def cos_interp(a, b, s):
    s = min(max(s, 0.0), 1.0)
    return a + (b - a) * (1 - math.cos(math.pi * s)) / 2


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


ChannelFactoryInitialize(0, "eth0")

# 1) Mode check BEFORE the 500 Hz subscriber exists (RPC is flaky next to it).
loco = LocoClient()
loco.SetTimeout(2.0)
loco.Init()
time.sleep(0.5)
fsm = None
for i in range(3):
    code, data = loco._Call(ROBOT_API_ID_LOCO_GET_FSM_ID, "{}")
    print(f"FSM check try {i}: code={code} data={data}")
    if code == 0:
        fsm = json.loads(data)["data"]
        break
    time.sleep(0.5)
if fsm != 801:
    print(f"ABORT before sending anything: fsm={fsm} (need 801)")
    sys.exit(1)

# 2) State subscriber.
latest = {"msg": None, "t": 0.0}
lock = threading.Lock()


def on_state(msg):
    with lock:
        latest["msg"] = msg
        latest["t"] = time.time()


sub = ChannelSubscriber("rt/lowstate", LowState_)
sub.Init(on_state, 10)
t_wait = time.time()
while latest["msg"] is None and time.time() - t_wait < 3.0:
    time.sleep(0.05)
if latest["msg"] is None:
    print("ABORT before sending anything: no lowstate")
    sys.exit(1)
time.sleep(0.2)

with lock:
    s0 = latest["msg"]
q0 = {j: s0.motor_state[j].q for j in UPPER}
rpy0 = list(s0.imu_state.rpy)
print("start waist yaw %.1f deg, roll %.1f pitch %.1f yaw %.1f" % (
    math.degrees(q0[WAIST_YAW]), *[math.degrees(x) for x in rpy0]))

pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
pub.Init()
crc = CRC()
cmd = unitree_hg_msg_dds__LowCmd_()

# Phases: (name, duration, weight(s), waist_target(s)) with s in [0,1] phase progress.
yc = q0[WAIST_YAW]
PHASES = [
    ("ramp_in", 1.5, lambda s: s, lambda s: yc),
    ("hold0", 0.5, lambda s: 1.0, lambda s: yc),
    ("to_+10", 2.0, lambda s: 1.0, lambda s: cos_interp(yc, yc + AMP, s)),
    ("hold+10", 1.0, lambda s: 1.0, lambda s: yc + AMP),
    ("to_-10", 3.0, lambda s: 1.0, lambda s: cos_interp(yc + AMP, yc - AMP, s)),
    ("hold-10", 1.0, lambda s: 1.0, lambda s: yc - AMP),
    ("to_0", 2.0, lambda s: 1.0, lambda s: cos_interp(yc - AMP, yc, s)),
    ("hold_end", 0.5, lambda s: 1.0, lambda s: yc),
    ("ramp_out", 1.5, lambda s: 1.0 - s, lambda s: yc),
]


def send(weight, waist_target):
    for j in UPPER:
        mc = cmd.motor_cmd[j]
        mc.q = waist_target if j == WAIST_YAW else q0[j]
        mc.dq = 0.0
        mc.tau = 0.0
        if j in (WAIST_YAW, WAIST_ROLL, WAIST_PITCH):
            mc.kp, mc.kd = KP_WAIST, KD_WAIST
        else:
            mc.kp, mc.kd = KP_ARM, KD_ARM
    cmd.motor_cmd[WEIGHT_IDX].q = min(max(weight, 0.0), 1.0)
    cmd.crc = crc.Crc(cmd)
    pub.Write(cmd)


log = []
weight = 0.0
waist_target = yc
abort_reason = None
t_start = time.perf_counter()
next_tick = t_start
try:
    for name, dur, wfn, yfn in PHASES:
        ph_start = time.perf_counter()
        while True:
            now = time.perf_counter()
            s = (now - ph_start) / dur
            if s > 1.0:
                break
            weight, waist_target = wfn(s), yfn(s)

            with lock:
                st, t_st = latest["msg"], latest["t"]
            if time.time() - t_st > STALE_S:
                raise Stop("stale lowstate")
            rpy = st.imu_state.rpy
            d_roll, d_pitch = abs(wrap(rpy[0] - rpy0[0])), abs(wrap(rpy[1] - rpy0[1]))
            q_w = st.motor_state[WAIST_YAW].q
            arm_drift = max(abs(st.motor_state[j].q - q0[j]) for j in ARMS)
            log.append((now - t_start, name, weight, waist_target, q_w,
                        st.motor_state[WAIST_YAW].tau_est, d_roll, d_pitch,
                        wrap(rpy[2] - rpy0[2]), arm_drift))
            if max(d_roll, d_pitch) > ABORT_TILT:
                raise Stop("tilt %.1f deg" % math.degrees(max(d_roll, d_pitch)))
            if weight > 0.5 and abs(q_w - waist_target) > ABORT_WAIST_ERR:
                raise Stop("waist error %.1f deg" % math.degrees(q_w - waist_target))
            if arm_drift > ABORT_ARM_DRIFT:
                raise Stop("arm drift %.1f deg" % math.degrees(arm_drift))

            send(weight, waist_target)
            next_tick += DT
            time.sleep(max(0.0, next_tick - time.perf_counter()))
except (Stop, KeyboardInterrupt, Exception) as e:  # noqa: BLE001
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, signal.SIG_IGN)  # never interrupt the release ramp
    abort_reason = repr(e)
    print("ABORT:", abort_reason, "-> ramping weight out over 0.5 s")
    w0 = weight
    for k in range(1, 26):
        send(w0 * (1 - k / 25), waist_target)
        time.sleep(DT)
finally:
    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, signal.SIG_IGN)
    for _ in range(10):
        send(0.0, waist_target)
        time.sleep(DT)
    print("arm_sdk released (weight=0)")

# 3) Report.
print("ticks logged:", len(log), "| aborted:", abort_reason)
print("   t  phase      w   target  actual   err   tau_w  dRoll dPitch bodyYaw armDrift")
last_phase, last_print = None, -1.0
for r in log:
    t, name, w, tgt, q, tau, dr, dp, dy, ad = r
    if name != last_phase or t - last_print >= 0.5:
        print("%5.2f %-9s %.2f %+6.1f %+7.1f %+5.1f %+6.1f %5.1f %5.1f %+6.1f %6.1f" % (
            t, name, w, math.degrees(tgt), math.degrees(q), math.degrees(q - tgt), tau,
            math.degrees(dr), math.degrees(dp), math.degrees(dy), math.degrees(ad)))
        last_phase, last_print = name, t
full = [r for r in log if r[2] > 0.99]
if full:
    print("weight=1 summary: max |waist err| %.1f deg, max waist reached %+.1f / %+.1f deg (rel. start), "
          "max arm drift %.1f deg, max tilt %.1f deg, body yaw range %+.1f..%+.1f deg" % (
              max(math.degrees(abs(r[4] - r[3])) for r in full),
              math.degrees(max(r[4] for r in full) - yc), math.degrees(min(r[4] for r in full) - yc),
              max(math.degrees(r[9]) for r in full),
              max(math.degrees(max(r[6], r[7])) for r in full),
              math.degrees(min(r[8] for r in full)), math.degrees(max(r[8] for r in full))))
with lock:
    st = latest["msg"]
print("after release: waist %.1f deg" % math.degrees(st.motor_state[WAIST_YAW].q))
