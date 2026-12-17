#!/usr/bin/env python3
"""LocoTracker robot process: the 50 Hz control loop between the ROS node and the robot.

Started by the ROS node (python3 -u -m loco_tracker.robot_worker ...). Owns unitree_sdk2py (sdk_io.SdkIO) and the
control core (core.Tracker); has no rclpy. Talks to the node over stdin/stdout, one JSON object per line:

  in  {"op": "target", "t": capture time (s), "bearing": rad (+ = left, base_link), "distance": m or null}
      {"op": "enable", "id": n}           {"op": "disable", "id": n}
      {"op": "use_waist", "on": bool, "id": n}                {"op": "home", "id": n}
      {"op": "ping"}                      heartbeat; the node sends one every 0.1 s
  out {"op": "ready", ...}                started; settings
      {"op": "reply", "id": n, "ok": bool, "message": str}
          enable answers at once; disable answers when the legs stopped and rt/arm_sdk is released;
          use_waist false answers when rt/arm_sdk is released
      {"op": "status", ...}               10 Hz, on every change of state/enabled/use_waist/arm_sdk_owned and
                                          always before the reply it explains (see core.Tracker.status)
      {"op": "event", "code": str, "text": str}               for loco/error
      {"op": "log", "text": str}

Safety: nothing from the node for --heartbeat seconds while tracking -> tracking is switched off (legs stop,
waist back, arm_sdk released). End of stdin or SIGTERM/SIGINT/SIGHUP -> the same, then exit.

For tests without a robot: --io FILE loads make_io(config, shadow, log) from FILE instead of SdkIO.
"""
import argparse
import importlib.util
import json
import math
import os
import queue
import signal
import sys
import threading
import time

if __package__ in (None, ""):                       # run as a plain script
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from loco_tracker.core import Params, Tracker       # noqa: E402

STATUS_PERIOD = 0.1
REPLY_TIMEOUT = 5.0
STOP_TIMEOUT = 8.0


class Writer:
    """JSON lines to stdout, from any thread. If the node is gone, `broken` is set."""

    def __init__(self):
        self.lock = threading.Lock()
        self.broken = threading.Event()

    def __call__(self, **obj):
        line = json.dumps(obj)
        with self.lock:
            try:
                sys.stdout.write(line + "\n")
                sys.stdout.flush()
            except Exception:       # noqa: BLE001
                self.broken.set()


def load_io(path, config, shadow, log):
    spec = importlib.util.spec_from_file_location("loco_tracker_test_io", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.make_io(config, shadow, log)


def params_from(text, shadow):
    raw = json.loads(text) if text else {}
    names = {f for f in Params.__dataclass_fields__}
    unknown = sorted(set(raw) - names)
    p = Params(**{k: v for k, v in raw.items() if k in names})
    if shadow:
        p = p.replace(shadow=True)
    return p, unknown


def main(argv=None):
    ap = argparse.ArgumentParser(description="LocoTracker robot process (started by the ROS node)")
    ap.add_argument("--iface", default="eth0", help="robot network interface for DDS")
    ap.add_argument("--shadow", action="store_true", help="read the robot, run all logic, send nothing")
    ap.add_argument("--params", default="", help="JSON object with core.Params overrides")
    ap.add_argument("--heartbeat", type=float, default=1.0, help="s without messages from the node -> stop tracking")
    ap.add_argument("--io", default="", help="tests: file with make_io(config, shadow, log) instead of the SDK")
    ap.add_argument("--io-config", default="{}", help="tests: JSON config for --io")
    a = ap.parse_args(argv)

    out = Writer()
    log = lambda *x: out(op="log", text=" ".join(str(v) for v in x))      # noqa: E731
    params, unknown = params_from(a.params, a.shadow)
    if unknown:
        log("unknown params ignored: %s" % ", ".join(unknown))

    stop = threading.Event()
    for s in (signal.SIGTERM, signal.SIGINT, getattr(signal, "SIGHUP", signal.SIGTERM)):
        signal.signal(s, lambda *_: stop.set())

    io = load_io(a.io, json.loads(a.io_config), params.shadow, log) if a.io else \
        __import__("loco_tracker.sdk_io", fromlist=["SdkIO"]).SdkIO(a.iface, params.shadow, log)
    tracker = Tracker(params, log=log)

    inbox = queue.Queue()

    def reader():
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                inbox.put(json.loads(line))
            except ValueError:
                log("bad input line: %r" % line[:200])
        inbox.put(None)

    threading.Thread(target=reader, daemon=True).start()
    out(op="ready", shadow=params.shadow, use_waist=params.use_waist, legs_enabled=params.legs_enabled,
        pid=os.getpid())

    sent = {"key": None, "next": 0.0}

    def send_status(now, force=False):
        st = tracker.status()
        key = (st["state"], st["enabled"], st["use_waist"], st["arm_sdk_owned"])
        if force or key != sent["key"] or now >= sent["next"]:
            out(op="status", t=now, **st)
            sent["key"], sent["next"] = key, now + STATUS_PERIOD

    def reply(rid, ok, msg):
        send_status(time.time(), force=True)        # the node gets the status that goes with the reply first
        out(op="reply", id=rid, ok=ok, message=msg)

    pending = []                    # (id, done(), deadline, message)
    last_rx = time.time()
    eof = False
    stop_t = None
    next_tick = time.perf_counter()
    try:
        while True:
            now = time.time()
            # ---- messages from the node
            while True:
                try:
                    m = inbox.get_nowait()
                except queue.Empty:
                    break
                if m is None:
                    eof = True
                    break
                last_rx = now
                op = m.get("op")
                if op == "target":
                    if all(isinstance(m.get(k), (int, float)) and math.isfinite(m[k]) for k in ("t", "bearing")):
                        tracker.observe(float(m["t"]), float(m["bearing"]), False, m.get("distance"))
                elif op == "enable":
                    ok, msg = tracker.enable()
                    reply(m.get("id"), ok, msg)
                elif op == "disable":
                    ok, msg = tracker.disable()
                    pending.append((m.get("id"), lambda: not tracker.active, now + REPLY_TIMEOUT, msg))
                elif op == "use_waist":
                    ok, msg = tracker.set_use_waist(bool(m.get("on")))
                    if ok and not m.get("on"):
                        pending.append((m.get("id"), lambda: not tracker.arm_owned, now + REPLY_TIMEOUT, msg))
                    else:
                        reply(m.get("id"), ok, msg)
                elif op == "home":
                    ok, msg = tracker.set_home()
                    reply(m.get("id"), ok, msg)
                elif op != "ping":
                    log("unknown op %r" % op)

            # ---- node gone, silent, or a signal: switch tracking off, exit once the robot is released
            if (eof or stop.is_set() or out.broken.is_set()) and stop_t is None:
                stop_t = now
                log("stopping: %s" % ("node closed the pipe" if eof or out.broken.is_set() else "signal"))
                tracker.disable()
            elif tracker.active and now - last_rx > a.heartbeat and stop_t is None and not tracker.stop_requested:
                log("no message from the node for %.1f s: tracking off" % (now - last_rx))
                out(op="event", code="NODE_LOST", text="no heartbeat from the ROS node: tracking switched off")
                tracker.disable()
            if stop_t is not None and (not tracker.active or now - stop_t > STOP_TIMEOUT):
                break

            # ---- control tick
            st, odom, fsm, arm_ext, arm_busy = io.latest(now)
            o = tracker.step(now, st, odom, fsm=fsm, arm_ext=arm_ext, arm_busy=arm_busy)
            if o.arm is not None:
                io.send_arm(o.arm)
            for c in o.legs:
                io.send_legs(c)
            for code, text in o.events:
                out(op="event", code=code, text=text)

            for item in list(pending):
                rid, done, deadline, msg = item
                if done():
                    reply(rid, True, msg + ": done")
                    pending.remove(item)
                elif now > deadline:
                    reply(rid, False, "TIMEOUT: " + msg + " did not finish in time")
                    pending.remove(item)
            send_status(now)

            next_tick += params.dt
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.perf_counter()
    finally:
        for s in (signal.SIGTERM, signal.SIGINT):
            signal.signal(s, signal.SIG_IGN)
        deadline = time.time() + 1.5    # loop left early (exception): abort ramp and release without state
        while tracker.active and time.time() < deadline:
            o = tracker.step(time.time(), None)
            if o.arm is not None:
                io.send_arm(o.arm)
            for c in o.legs:
                io.send_legs(c)
            time.sleep(params.dt)
        io.close()
        out(op="log", text="robot process finished")


if __name__ == "__main__":
    main()
