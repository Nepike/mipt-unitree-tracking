#!/usr/bin/env python3
"""LocoTracker loco process: the only place that calls LocoClient (SetVelocity, GetFsmId).

Runs in its own process: next to the 500 Hz rt/lowstate callback of the robot process the RPC times out (3104).
Started by the robot process (sdk_io.LocoProcess); talks over stdin/stdout, one line per message:

  in   V vx vy vyaw duration      SetVelocity (every command expires after `duration` by itself)
       Q                          stop the legs and exit
  out  READY                      LocoClient initialised
       ACK code ms                result of a SetVelocity call (code 0 = ok) and its duration
       FSM id                     current FSM id, read every --fsm-period seconds
       FSM? code                  FSM read failed
       STOPPED                    legs stopped, exiting

On any exit (Q, end of stdin, signal) the legs get a stop command.
"""
import argparse
import json
import queue
import signal
import sys
import threading
import time


def say(msg):
    try:
        print(msg, flush=True)
    except Exception:       # noqa: BLE001 - the robot process is gone; the finally block still stops the legs
        pass


def _bye(*_):
    raise SystemExit(0)


def main(argv=None):
    ap = argparse.ArgumentParser(description="LocoTracker loco process (started by the robot process)")
    ap.add_argument("--iface", default="eth0", help="robot network interface for DDS")
    ap.add_argument("--fsm-period", type=float, default=1.0, help="seconds between FSM readings")
    ap.add_argument("--shadow", action="store_true", help="read FSM without sending velocity commands")
    a = ap.parse_args(argv)
    for s in (signal.SIGTERM, signal.SIGINT, getattr(signal, "SIGHUP", signal.SIGTERM)):
        signal.signal(s, _bye)

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.loco.g1_loco_api import ROBOT_API_ID_LOCO_GET_FSM_ID
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

    ChannelFactoryInitialize(0, a.iface)
    client = LocoClient()
    client.SetTimeout(0.5)
    client.Init()
    time.sleep(0.3)

    lines = queue.Queue()

    def reader():
        for line in sys.stdin:
            lines.put(line)
        lines.put(None)

    threading.Thread(target=reader, daemon=True).start()
    say("READY")
    next_fsm = 0.0
    try:
        while True:
            now = time.time()
            if now >= next_fsm:
                next_fsm = now + a.fsm_period
                try:
                    code, data = client._Call(ROBOT_API_ID_LOCO_GET_FSM_ID, "{}")
                    say("FSM %d" % json.loads(data)["data"] if code == 0 else "FSM? %d" % code)
                except Exception as e:      # noqa: BLE001
                    say("FSM? -1 %s" % e)
            try:
                line = lines.get(timeout=max(0.0, next_fsm - time.time()))
            except queue.Empty:
                continue
            if line is None:
                break
            p = line.split()
            if not p:
                continue
            if p[0] == "Q":
                break
            if not a.shadow and p[0] == "V" and len(p) == 5:
                t = time.time()
                try:
                    code = client.SetVelocity(float(p[1]), float(p[2]), float(p[3]), float(p[4]))
                except Exception:           # noqa: BLE001
                    code = -1
                say("ACK %d %.0f" % (code, (time.time() - t) * 1000))
    finally:
        for _ in range(0 if a.shadow else 3):
            try:
                if client.SetVelocity(0.0, 0.0, 0.0, 0.3) == 0:
                    break
            except Exception:               # noqa: BLE001
                pass
        say("STOPPED")


if __name__ == "__main__":
    main()
