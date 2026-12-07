#!/usr/bin/env python3
"""Checks of the camera-side code on synthetic images - no robot, no camera.

  python tests/test_vision.py        # needs opencv-python (or -headless) and numpy

Covers: red detector (position, area, hue wrap-around, skin rejection, minimum area), global background shift
(sign convention and accuracy, with motion blur), the Vision thread end to end (bearing sign, edge flag,
preview), the camera-latency estimator. Exit code 0 = all passed.
"""
import base64
import math
import os
import sys
import time
import importlib.util

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("red_tracker", os.path.join(HERE, "..", "tracker", "red_tracker.py"))
rt = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rt)

W, H = 640, 480
FAILED = []


def check(name, cond, detail=""):
    print("%-58s %s %s" % (name, "ok  " if cond else "FAIL", detail))
    if not cond:
        FAILED.append(name)


def background(seed=0):
    rng = np.random.default_rng(seed)
    img = rng.integers(60, 140, (H, W, 3), dtype=np.uint8)       # grey-ish texture, low saturation
    return cv2.GaussianBlur(img, (7, 7), 0)


def det():
    return rt.RedDetector(h_lo=8, h_hi=170, s_min=140, v_min=70, min_area=0.01)


# ----------------------------------------------------------------------------- red detector
img = background()
cv2.rectangle(img, (400, 150), (500, 350), (30, 30, 200), -1)       # red "hoodie", centre (450, 250)
d, mask = det().detect(img)
check("detector: finds the red blob", d is not None)
if d:
    check("detector: centre within 2 px", abs(d["cx"] - 450) < 2 and abs(d["cy"] - 250) < 2,
          "(%.1f, %.1f)" % (d["cx"], d["cy"]))
    check("detector: area fraction", abs(d["area"] - 100 * 200 / (W * H)) < 0.01, "%.3f" % d["area"])

wrap_bgr = (60, 15, 200)                                             # crimson: OpenCV hue just below 180
wrap_h = int(cv2.cvtColor(np.uint8([[wrap_bgr]]), cv2.COLOR_BGR2HSV)[0, 0, 0])
img = background(1)
cv2.rectangle(img, (100, 100), (220, 300), wrap_bgr, -1)
d, _ = det().detect(img)
check("detector: red across the hue wrap (h > 170)", wrap_h > 170 and d is not None and abs(d["cx"] - 160) < 3,
      "test colour hue %d" % wrap_h)

img = background(2)
cv2.rectangle(img, (200, 120), (380, 400), (140, 170, 215), -1)     # skin tone: low saturation
d, _ = det().detect(img)
check("detector: ignores skin tone", d is None)

img = background(3)
cv2.rectangle(img, (300, 200), (320, 220), (30, 30, 200), -1)       # 0.13 % of the frame
d, _ = det().detect(img)
check("detector: ignores blobs below min area", d is None)

img = background(4)
cv2.rectangle(img, (50, 100), (150, 300), (30, 30, 200), -1)        # big
cv2.rectangle(img, (500, 100), (540, 160), (30, 30, 200), -1)       # small
d, _ = det().detect(img)
check("detector: picks the largest blob", d is not None and d["cx"] < 200)

# ----------------------------------------------------------------------------- global shift
v = rt.Vision(None, None, 75.0, 0.5)
base = background(5)


def shifted(src, s, blur=0):
    out = cv2.warpAffine(src, np.float32([[1, 0, s], [0, 1, 0]]), (W, H), borderMode=cv2.BORDER_REPLICATE)
    if blur > 1:
        out = cv2.filter2D(out, -1, np.full((1, blur), 1.0 / blur, np.float32))
    return out


for s, blur in [(12, 0), (-30, 0), (30, 25), (-60, 40)]:
    v2 = rt.Vision(None, None, 75.0, 0.5)
    b0 = cv2.filter2D(base, -1, np.full((1, blur), 1.0 / blur, np.float32)) if blur > 1 else base
    v2._global_shift(b0, 0.0, W)
    e = v2._global_shift(shifted(base, s, blur), 0.1, W)
    check("global shift: content moved %+d px (blur %d) -> +dx" % (s, blur), abs(e[2] - s) < 3 and e[3] > 0.05,
          "measured %+.1f, response %.2f" % (e[2], e[3]))

# ----------------------------------------------------------------------------- Vision thread end to end
class FakeCam:
    def __init__(self, frames):
        self.frames, self.i, self.t = frames, 0, time.time()

    def latest(self):
        k = min(int((time.time() - self.t) / 0.05), len(self.frames) - 1)
        return self.frames[k], self.t + k * 0.05, k + 1


def frame_with_blob(x0):
    f = background(6)
    cv2.rectangle(f, (x0, 150), (x0 + 100, 350), (30, 30, 200), -1)
    return f


cam = FakeCam([frame_with_blob(500), frame_with_blob(505), frame_with_blob(510)])
vis = rt.Vision(cam, det(), 75.0, 1.0)
vis.start()
time.sleep(0.4)
res, last_seen, frames, dets = vis.snapshot()
vis.stop()
check("vision: processed frames and detected", frames >= 3 and dets >= 3, "frames %d, detections %d" % (frames, dets))
if res:
    expect = math.degrees(math.atan(((560 - 320) / 320) * math.tan(math.radians(37.5))))
    check("vision: blob right of centre -> positive theta", abs(math.degrees(res["theta"]) - expect) < 1.0,
          "theta %.1f deg (expected %.1f)" % (math.degrees(res["theta"]), expect))
    check("vision: no edge flag for a blob inside the frame", res["edge"] is False)
    check("vision: focal length from HFOV", abs(vis.f_px - 320 / math.tan(math.radians(37.5))) < 0.1,
          "%.1f px" % vis.f_px)
    flow = vis.flow_after(0)
    check("vision: background shift samples recorded", len(flow) >= 2, "%d samples" % len(flow))
b64 = vis.preview_b64()
ok = False
if b64:
    jpg = cv2.imdecode(np.frombuffer(base64.b64decode(b64), np.uint8), cv2.IMREAD_COLOR)
    ok = jpg is not None and jpg.shape[1] == 480
check("vision: preview JPEG encodes and decodes", ok)

cam = FakeCam([frame_with_blob(560)])                                # touches the right border
vis = rt.Vision(cam, det(), 75.0, 1.0)
vis.start()
time.sleep(0.2)
res = vis.snapshot()[0]
vis.stop()
check("vision: blob cut by the frame border -> edge = True", res is not None and res["edge"] is True)

# ----------------------------------------------------------------------------- camera latency estimate
f_px = 417.0
head_log = [(t / 50.0, 0.4 * math.sin(2 * math.pi * 0.5 * t / 50.0)) for t in range(0, 1000)]   # 20 s, 50 Hz
lag = 0.08
samples = []
for k in range(1, 240):
    t1, t2 = k * 0.08, (k + 1) * 0.08
    h1 = 0.4 * math.sin(2 * math.pi * 0.5 * (t1 - lag))
    h2 = 0.4 * math.sin(2 * math.pi * 0.5 * (t2 - lag))
    samples.append((t1, t2, f_px * (h2 - h1), 0.9))
est = rt.estimate_cam_latency(samples, head_log, f_px)
check("latency estimator: recovers an 80 ms lag", est is not None and abs(est[0] - 80) <= 10,
      "%s ms" % (est[0] if est else None))

print("\n%s" % ("ALL PASSED" if not FAILED else "FAILED: %d check(s)" % len(FAILED)))
sys.exit(1 if FAILED else 0)
