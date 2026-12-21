"""Robot I/O through unitree_sdk2py for the robot process: rt/lowstate, rt/lf/odommodestate, rt/arm_sdk and the
loco process. No rclpy here: rclpy and unitree_sdk2py both use Cyclone DDS and are kept in separate processes.
"""
import os
import subprocess
import sys
import threading
import time

from .core.g1 import ARM_SDK_WEIGHT, KD_ARM, KD_WAIST, KP_ARM, KP_WAIST, UPPER, WAIST_PITCH, WAIST_ROLL, WAIST_YAW
from .core.interfaces import Odom, RobotState

OWN_MARK = 0x4C54524B           # "LTRK" in LowCmd.reserve[0]: marks our own rt/arm_sdk messages
FOREIGN_WINDOW_S = 0.3          # another node counts as publishing to rt/arm_sdk this long after its last message
OWN_ECHO_S = 0.1                # without the mark: our own echo can arrive this long after our last message


class LocoProcess:
    """The loco worker subprocess (loco_worker.py): SetVelocity calls and FSM readings."""

    def __init__(self, iface, log, python=None, restart_s=5.0, shadow=False):
        self.shadow = shadow
        self.iface, self.log, self.restart_s = iface, log, restart_s
        self.python = python or sys.executable
        self.script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "loco_worker.py")
        self.fsm = None                 # (id, time read)
        self.sent = self.acks = self.fails = 0
        self.proc = None
        self.ready = threading.Event()
        self._next_start = 0.0
        self._lock = threading.Lock()
        self.start()

    def start(self):
        self.ready.clear()
        args = [self.python, "-u", self.script, "--iface", self.iface]
        if self.shadow:
            args.append("--shadow")
        self.proc = subprocess.Popen(args,
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, bufsize=1)
        threading.Thread(target=self._reader, args=(self.proc,), daemon=True).start()

    def _reader(self, proc):
        try:
            for line in proc.stdout:
                p = line.split()
                if not p:
                    continue
                if p[0] == "READY":
                    self.ready.set()
                elif p[0] == "ACK" and len(p) >= 2:
                    if p[1] == "0":
                        self.acks += 1
                    else:
                        self.fails += 1
                elif p[0] == "FSM" and len(p) >= 2:
                    self.fsm = (int(p[1]), time.time())
                elif p[0] == "FSM?":
                    pass                # stale FSM is caught by the tracker (fsm_max_age)
                else:
                    self.log("[loco] " + line.rstrip())
        except Exception as e:          # noqa: BLE001
            self.log("[loco] reader stopped: %r" % e)

    def alive(self):
        return self.proc is not None and self.proc.poll() is None

    def check(self, now):
        """Restart the loco process if it died (at most every restart_s)."""
        if not self.alive() and now >= self._next_start:
            self.log("[loco] process exited (code %s), restarting" % (self.proc.returncode if self.proc else None))
            self._next_start = now + self.restart_s
            self.start()

    def send(self, vx, vy, vyaw, duration):
        if not self.alive():
            return
        try:
            with self._lock:
                self.proc.stdin.write("V %.3f %.3f %.3f %.2f\n" % (vx, vy, vyaw, duration))
                self.proc.stdin.flush()
            self.sent += 1
        except Exception:               # noqa: BLE001
            pass

    def close(self):
        if self.proc is None:
            return
        if not self.shadow:
            self.send(0.0, 0.0, 0.0, 0.3)
        try:
            self.proc.stdin.write("Q\n")
            self.proc.stdin.flush()
            self.proc.stdin.close()
        except Exception:               # noqa: BLE001
            pass
        try:
            self.proc.wait(timeout=3.0)
        except Exception:               # noqa: BLE001
            self.proc.kill()
        self.proc = None


class SdkIO:
    """Latest robot state in, rt/arm_sdk and leg commands out. shadow: read everything, send nothing."""

    def __init__(self, iface="eth0", shadow=False, log=print, loco_python=None):
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.utils.crc import CRC

        self.shadow, self.log = shadow, log
        self._Publisher, self._LowCmd_ = ChannelPublisher, LowCmd_
        ChannelFactoryInitialize(0, iface)
        # loco process first: it checks the FSM before the 500 Hz subscriber exists in this process
        self.loco = LocoProcess(iface, log, python=loco_python, shadow=shadow)
        if not self.loco.ready.wait(8.0):
            log("loco process not ready after 8 s: FSM unknown, tracking cannot start")

        self._lock = threading.Lock()
        self._low, self._low_t = None, 0.0
        self._odom = None
        self._foreign_w, self._foreign_w_t = 0.0, -1e9     # last foreign weight > 0 and when
        self._foreign_t = -1e9                              # last foreign message (any weight)
        self._last_pub = -1e9
        self.subs = []
        for topic, typ, cb in (("rt/lowstate", LowState_, self._on_low),
                               ("rt/lf/odommodestate", SportModeState_, self._on_odom),
                               ("rt/arm_sdk", LowCmd_, self._on_arm)):
            sub = ChannelSubscriber(topic, typ)
            sub.Init(cb, 10)
            self.subs.append(sub)
        self.pub = None                                     # created on the first arm command (never in shadow)
        self.cmd = unitree_hg_msg_dds__LowCmd_()
        self.crc = CRC()
        self.marked = hasattr(self.cmd, "reserve")
        if not self.marked:
            log("LowCmd has no `reserve` field: own rt/arm_sdk messages recognised by time only")

    # ---------------------------------------------------------------------------------------- callbacks
    def _on_low(self, msg):
        with self._lock:
            self._low, self._low_t = msg, time.time()

    def _on_odom(self, msg):
        with self._lock:
            self._odom = (msg.position[0], msg.position[1], msg.imu_state.rpy[2])

    def _on_arm(self, msg):
        now = time.time()
        if self.marked:
            mine = msg.reserve[0] == OWN_MARK
        else:
            mine = now - self._last_pub < OWN_ECHO_S
        if mine:
            return
        w = msg.motor_cmd[ARM_SDK_WEIGHT].q
        with self._lock:
            self._foreign_t = now
            if w > 1e-3:
                self._foreign_w, self._foreign_w_t = w, now

    # ---------------------------------------------------------------------------------------- in / out
    def latest(self, now):
        """(RobotState or None, Odom or None, fsm (id, t) or None, foreign arm_sdk weight, foreign publisher)."""
        with self._lock:
            msg, t, odom = self._low, self._low_t, self._odom
            fw, fwt, ft = self._foreign_w, self._foreign_w_t, self._foreign_t
        st = None
        if msg is not None:
            ms = msg.motor_state
            wr = msg.wireless_remote
            st = RobotState(t=t, rpy=tuple(msg.imu_state.rpy[:3]), gyro_z=msg.imu_state.gyroscope[2],
                            q=[ms[j].q for j in range(29)], dq=[ms[j].dq for j in range(29)],
                            keys=wr[2] | (wr[3] << 8))
        self.loco.check(now)
        return (st, Odom(*odom) if odom is not None else None, self.loco.fsm,
                fw if now - fwt < FOREIGN_WINDOW_S else 0.0, now - ft < FOREIGN_WINDOW_S)

    def send_arm(self, arm):
        if self.shadow:
            return
        if self.pub is None:
            self.pub = self._Publisher("rt/arm_sdk", self._LowCmd_)
            self.pub.Init()
        cmd = self.cmd
        for j in UPPER:
            mc = cmd.motor_cmd[j]
            mc.q = arm.waist_q if j == WAIST_YAW else arm.hold[j]
            mc.dq, mc.tau = 0.0, 0.0
            if j in (WAIST_YAW, WAIST_ROLL, WAIST_PITCH):
                mc.kp, mc.kd = KP_WAIST, KD_WAIST
            else:
                mc.kp, mc.kd = KP_ARM, KD_ARM
        cmd.motor_cmd[ARM_SDK_WEIGHT].q = min(1.0, max(0.0, arm.weight))
        if self.marked:
            cmd.reserve[0] = OWN_MARK
        cmd.crc = self.crc.Crc(cmd)
        self._last_pub = time.time()
        self.pub.Write(cmd)

    def send_legs(self, cmd):
        if not self.shadow:
            self.loco.send(*cmd)

    def close(self):
        self.loco.close()
        for sub in self.subs:
            try:
                sub.Close()
            except Exception:           # noqa: BLE001
                pass
