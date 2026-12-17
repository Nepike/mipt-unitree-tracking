import json

from ... import read, record


class LocoClient:
    def SetTimeout(self, t):
        pass

    def Init(self):
        pass

    def SetVelocity(self, vx, vy, omega, duration=1.0):
        record("VEL %.3f %.3f %.3f %.2f" % (vx, vy, omega, duration))
        return 0

    def _Call(self, api_id, parameter):
        if api_id == 7001:
            return 0, json.dumps({"data": int(read("fsm", "801"))})
        return 3104, None
