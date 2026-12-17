import copy
import threading
import time

from .. import read, record
from ..idl.unitree_go.msg.dds_ import SportModeState_
from ..idl.unitree_hg.msg.dds_ import LowCmd_, LowState_

_SUBS = {}
_LOCK = threading.Lock()
_STARTED = []


def _deliver(topic, msg):
    with _LOCK:
        cbs = list(_SUBS.get(topic, []))
    for cb in cbs:
        cb(msg)


def _world():
    """rt/lowstate 200 Hz, rt/lf/odommodestate 20 Hz, another node on rt/arm_sdk 50 Hz (if configured)."""
    k, foreign, keys = 0, "", 0
    while True:
        if k % 20 == 0:
            foreign, keys = read("foreign"), int(read("keys", "0"))
        low = LowState_()
        low.wireless_remote[2], low.wireless_remote[3] = keys & 0xFF, keys >> 8
        _deliver("rt/lowstate", low)
        if k % 10 == 0:
            _deliver("rt/lf/odommodestate", SportModeState_())
        if k % 4 == 0 and foreign:
            cmd = LowCmd_()
            cmd.motor_cmd[29].q = float(foreign)
            _deliver("rt/arm_sdk", cmd)
        k += 1
        time.sleep(0.005)


def ChannelFactoryInitialize(domain=0, iface=None):
    record("INIT %s" % iface)


class ChannelSubscriber:
    def __init__(self, topic, typ):
        self.topic = topic

    def Init(self, handler, queue_len=0):
        with _LOCK:
            _SUBS.setdefault(self.topic, []).append(handler)
            if not _STARTED:
                _STARTED.append(threading.Thread(target=_world, daemon=True))
                _STARTED[0].start()

    def Close(self):
        pass


class ChannelPublisher:
    def __init__(self, topic, typ):
        self.topic = topic

    def Init(self):
        pass

    def Write(self, msg, timeout=None):
        if self.topic == "rt/arm_sdk":
            record("ARM %.3f %.4f %d" % (msg.motor_cmd[29].q, msg.motor_cmd[12].q, msg.reserve[0]))
        _deliver(self.topic, copy.deepcopy(msg))        # DDS delivers our own messages to our own readers
        return True
