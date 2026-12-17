"""Runs the frozen v1 tracker (tracker/red_tracker.py, function run_robot) unchanged in the virtual world.

The Unitree SDK, the loco worker process, the camera thread and the module's clock are replaced by fakes
driven by sim/world.py: time.sleep() advances the virtual world and delivers rt/lowstate / odometry callbacks.
v1 stamps camera frames on arrival and subtracts --cam-lat; the fake camera does the same.
"""
import importlib.util
import json
import signal
import sys
import types

from world import F_PX, wrap

WORLD = {"w": None}      # the world of the current run


def _stub_if_missing(name):
    try:
        __import__(name)
    except ImportError:              # the simulation never touches the real camera/image code
        sys.modules[name] = types.ModuleType(name)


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
        WORLD["w"].send_arm(c.motor_cmd[29].q, c.motor_cmd[12].q)


class _MotorState:
    def __init__(self):
        self.q = self.dq = self.tau_est = 0.0


class _Imu:
    def __init__(self):
        self.rpy = [0.0, 0.0, 0.0]
        self.gyroscope = [0.0, 0.0, 0.0]


class _LowState:
    def __init__(self, w):
        self.motor_state = [_MotorState() for _ in range(35)]
        self.imu_state = _Imu()
        self.wireless_remote = [0] * 40
        self.motor_state[12].q = w.q
        self.imu_state.rpy[2] = wrap(w.yaw)
        self.imu_state.gyroscope[2] = w.rate
        dq = w.legs_dq()
        for j in range(12):
            self.motor_state[j].dq = dq


class _Odom:
    def __init__(self, x, y, yaw):
        self.position = [x, y, 0.73]
        self.imu_state = _Imu()
        self.imu_state.rpy[2] = yaw


CALLBACKS = {}


class _Subscriber:
    def __init__(self, topic, _typ):
        self.topic = topic

    def Init(self, cb, _n):
        CALLBACKS[self.topic] = cb


class _LocoClient:
    def SetTimeout(self, _t):
        pass

    def Init(self):
        pass

    def _Call(self, _api, _p):
        return 0, json.dumps({"data": 801})            # walking mode


class Clock:
    """Stands in for the `time` module inside red_tracker: sleeping advances the virtual world."""

    def __init__(self, world):
        self.w = world
        self.odom_t = None

    def time(self):
        return self.w.t

    perf_counter = monotonic = time

    def sleep(self, dt):
        if dt > 0:
            self.w.advance(dt)
        cb = CALLBACKS.get("rt/lowstate")
        if cb:
            cb(_LowState(self.w))
        cb = CALLBACKS.get("rt/lf/odommodestate")
        if cb and self.w.odom_t != self.odom_t:
            self.odom_t = self.w.odom_t
            cb(_Odom(*self.w.odom))


class Vision:
    """v1's Vision thread: latest detection (stamped on arrival) and the background-shift samples."""

    def __init__(self, world, cam_lat):
        self.w, self.cam_lat = world, cam_lat
        self.res, self.seen, self.frames, self.dets = None, 0.0, 0, 0
        self.flow = []
        self.width, self.f_px = 640, F_PX

    def _pull(self):
        for f in self.w.delivered():
            self.frames += 1
            if f["flow"]:
                t1, t2, dx, resp = f["flow"]
                self.flow.append((t1 + self.cam_lat, t2 + self.cam_lat, dx, resp))
            d = f["det"]
            if d:
                t = f["t_arr"]
                self.res = dict(t=t, cx=0, cy=0, ex=0, theta=-d["th_img"], area=0.05, bbox=(0, 0, 1, 1), edge=d["edge"])
                self.seen = t
                self.dets += 1

    def snapshot(self):
        self._pull()
        return self.res, self.seen, self.frames, self.dets

    def flow_after(self, t):
        self._pull()
        return [e for e in self.flow if e[1] > t]

    def preview_b64(self):
        return None


def load(path):
    _stub_if_missing("cv2")
    _stub_if_missing("numpy")
    for n in ["unitree_sdk2py", "unitree_sdk2py.core", "unitree_sdk2py.g1", "unitree_sdk2py.g1.loco",
              "unitree_sdk2py.idl", "unitree_sdk2py.idl.unitree_hg", "unitree_sdk2py.idl.unitree_hg.msg",
              "unitree_sdk2py.idl.unitree_go", "unitree_sdk2py.idl.unitree_go.msg", "unitree_sdk2py.utils"]:
        m = types.ModuleType(n)
        m.__path__ = []
        sys.modules[n] = m
    sys.modules["unitree_sdk2py.core.channel"] = types.SimpleNamespace(
        ChannelFactoryInitialize=lambda *a: None, ChannelPublisher=_Publisher, ChannelSubscriber=_Subscriber)
    sys.modules["unitree_sdk2py.g1.loco.g1_loco_api"] = types.SimpleNamespace(ROBOT_API_ID_LOCO_GET_FSM_ID=7001)
    sys.modules["unitree_sdk2py.g1.loco.g1_loco_client"] = types.SimpleNamespace(LocoClient=_LocoClient)
    sys.modules["unitree_sdk2py.idl.default"] = types.SimpleNamespace(unitree_hg_msg_dds__LowCmd_=_LowCmd)
    sys.modules["unitree_sdk2py.idl.unitree_hg.msg.dds_"] = types.SimpleNamespace(LowCmd_=object, LowState_=object)
    sys.modules["unitree_sdk2py.idl.unitree_go.msg.dds_"] = types.SimpleNamespace(SportModeState_=object)
    sys.modules["unitree_sdk2py.utils.crc"] = types.SimpleNamespace(CRC=lambda: types.SimpleNamespace(Crc=lambda c: 0))
    spec = importlib.util.spec_from_file_location("red_tracker", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def run(tr, world, args, log):
    """tr.run_robot(args) in the virtual world. log receives every line the tracker prints."""
    WORLD["w"] = world
    CALLBACKS.clear()

    class FakeLegs:
        def __init__(self, enabled):
            self.proc = True if enabled else None    # LegTurner.command/stop_now check `self.proc is None`
            self.failed = False
            self.sent = self.acks = self.fails = 0
            self.lat_ms = []
            self.active, self.cur_vyaw, self.last_sent = False, 0.0, 0.0

        def _send(self, vx, vy, vyaw, d):
            self.sent += 1
            self.acks += 1
            world.send_legs(vx, vy, vyaw, d)

        command = tr.LegTurner.command
        stop_now = tr.LegTurner.stop_now

        def close(self):
            self.stop_now()

    tr.STOP.clear()
    saved = tr.log, tr.LegTurner, tr.time
    tr.log, tr.LegTurner, tr.time = log, FakeLegs, Clock(world)
    try:
        tr.run_robot(args, Vision(world, args.cam_lat))
    finally:
        tr.log, tr.LegTurner, tr.time = saved
        for sig in tr.STOP_SIGNALS:                    # run_robot ignores the stop signals at its end
            signal.signal(sig, signal.default_int_handler if sig == signal.SIGINT else signal.SIG_DFL)
