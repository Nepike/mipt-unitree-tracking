"""Fake unitree_sdk2py for tests of the LocoTracker robot and loco processes - no robot, no DDS.

Controlled through files in $FAKE_SDK_DIR (all optional):
  fsm       FSM id the loco service reports (default 801)
  foreign   weight another node publishes to rt/arm_sdk at 50 Hz (missing/empty: nobody publishes)
  keys      remote buttons held (integer)
Everything the processes send is appended to $FAKE_SDK_DIR/log:
  INIT iface | ARM t weight waist_q mark | VEL t vx vy vyaw duration
The robot stands still: commands are recorded, they do not move it.
"""
import os
import time

DIR = os.environ.get("FAKE_SDK_DIR", "/tmp/fake_sdk")


def read(name, default=""):
    try:
        with open(os.path.join(DIR, name)) as f:
            return f.read().strip() or default
    except OSError:
        return default


def record(line):
    os.makedirs(DIR, exist_ok=True)
    with open(os.path.join(DIR, "log"), "a") as f:
        f.write("%s %.3f %s\n" % (line.split()[0], time.time(), " ".join(line.split()[1:])))
