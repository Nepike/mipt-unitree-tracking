"""What the core reads from the robot and what it asks the robot to do. Plain Python, no SDK types."""
import math
from collections import namedtuple
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple


@dataclass
class RobotState:
    """One rt/lowstate sample, reduced to what the core reads."""
    t: float                    # receive time, same clock as `now` in Tracker.step
    rpy: Sequence[float]        # pelvis IMU roll, pitch, yaw, rad
    gyro_z: float               # pelvis yaw rate, rad/s
    q: Sequence[float]          # joint positions by G1 motor index (0..28), rad
    dq: Sequence[float]         # joint velocities, rad/s
    keys: int = 0               # remote buttons: wireless_remote[2] | wireless_remote[3] << 8


Odom = namedtuple("Odom", "x y yaw")    # rt/lf/odommodestate: position (m) and heading (rad)

LegCommand = Tuple[float, float, float, float]   # LocoClient.SetVelocity(vx, vy, vyaw, duration)


@dataclass
class ArmCommand:
    """One rt/arm_sdk message: SDK weight, waist yaw target, hold targets of the other upper-body joints."""
    weight: float
    waist_q: float
    hold: Dict[int, float]


@dataclass
class Output:
    """What to send to the robot after one control tick."""
    arm: Optional[ArmCommand] = None                        # None: publish nothing to rt/arm_sdk
    legs: List[LegCommand] = field(default_factory=list)    # SetVelocity calls to make now, in order
    events: List[Tuple[str, str]] = field(default_factory=list)   # (code, text) for loco/error
    done: bool = False                                      # session ended this tick: legs stopped, arm_sdk released


class HardAbort(Exception):
    """Safety trip: stop the legs and release arm_sdk at once. `code` is the loco/error code."""

    def __init__(self, code, text):
        super().__init__("%s: %s" % (code, text))
        self.code, self.text = code, text


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))
