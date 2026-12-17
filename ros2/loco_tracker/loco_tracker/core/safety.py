"""Safety trips checked every control tick."""
import math

from .g1 import ARMS, WAIST_YAW
from .interfaces import HardAbort, wrap


def check_safety(p, now, st, rpy0, keys0, q_hold, engaged, q_target):
    """Raise HardAbort if the robot must be released at once.

    engaged: arm_sdk currently holds the upper body (weight > 0.5, not shadow), so the waist must follow
    q_target and the arms must stay at q_hold.
    """
    if now - st.t > p.stale_state_s:
        raise HardAbort("NO_LOWSTATE", "stale lowstate (%.0f ms)" % ((now - st.t) * 1000))
    tilt = max(abs(wrap(st.rpy[0] - rpy0[0])), abs(wrap(st.rpy[1] - rpy0[1])))
    if tilt > math.radians(p.abort_tilt_deg):
        raise HardAbort("TILT", "tilt %.1f deg" % math.degrees(tilt))
    if engaged:
        err = st.q[WAIST_YAW] - q_target
        if abs(err) > math.radians(p.abort_waist_err_deg):
            raise HardAbort("WAIST_ERROR", "waist tracking error %.1f deg" % math.degrees(err))
        drift = max(abs(st.q[j] - q_hold[j]) for j in ARMS)
        if drift > math.radians(p.abort_arm_drift_deg):
            raise HardAbort("WAIST_ERROR", "arm drift %.1f deg" % math.degrees(drift))
    if st.keys != 0 and st.keys != keys0:
        raise HardAbort("REMOTE_BUTTON", "remote button pressed (keys=0x%04x)" % st.keys)
