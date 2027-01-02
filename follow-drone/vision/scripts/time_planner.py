"""How long does the planner (followdrone/planner.py) take on this computer? Sends nothing, opens no camera and no serial port.

    python3 scripts/time_planner.py [--seconds 60]

It runs the real controller 30 times a second on a made-up person who walks and runs up and down, and prints the times.
Run it beside the follow program, with the camera and YOLO busy: that is what it has to keep up with."""
import argparse
import math
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import numpy as np  # noqa: E402

from followdrone.camera import Intrinsics  # noqa: E402
from followdrone.config import load_config  # noqa: E402
from followdrone.controller import FollowController  # noqa: E402
from followdrone.tracker import Track  # noqa: E402

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--seconds", type=float, default=60.0)
p.add_argument("--config", default=str(pathlib.Path(__file__).resolve().parents[1] / "config/pi5_backyard_plan_medium.yaml"))
a = p.parse_args()
cfg = load_config(a.config)
late_ms = cfg.follow.planner.late_ms
cfg.follow.planner.late_ms = 1e9                # never give up here: every plan is to be timed
lens, c, dt = Intrinsics.from_config(cfg.camera), FollowController(cfg.follow, cfg.camera), 1 / 30
W, H = cfg.camera.width, cfg.camera.height
plans, steps, gap, v = [], [], 8.0, 0.0
start = time.perf_counter()
for i in range(int(a.seconds * 30)):
    time.sleep(max(start + i * dt - time.perf_counter(), 0.0))
    t = i * dt
    person = (3.0 if t % 24 > 12 else 1.4) * (1 if t % 12 < 6 else -1)
    gap = min(max(gap + (person - v) * dt, 4.5), 20.0)
    top, bottom = (lens.cy + lens.fy * math.tan(math.atan2(d, gap) - math.radians(cfg.camera.tilt_down_deg)) for d in (1.8, 3.5))
    track = Track(lens.cx, (top + bottom) / 2, 0, 0, 20, bottom - top, lens.fy * 1.7 / (bottom - top), False, 1, label="person")
    tic = time.perf_counter()
    vx = c.step(track, W, H, dt, intr=lens, velocity=(v, 0.0, 0.0), alt_m=3.5, age_s=0.08).vx
    steps.append((time.perf_counter() - tic) * 1000)
    if c.plan_ms is not None:
        plans.append(c.plan_ms)
    v += (vx - v) * dt / 0.34
if len(plans) < 0.9 * len(steps):
    sys.exit(f"the planner ran for only {len(plans)} of {len(steps)} pictures: these times mean nothing")
for name, x in (("plan", plans), ("whole controller step", steps)):
    x = np.array(x[30:])
    print(f"{name:22s} median {np.median(x):5.2f}  95% {np.percentile(x, 95):5.2f}  99% {np.percentile(x, 99):5.2f}  most {x.max():6.2f} ms")
late = np.array(plans[30:]) > late_ms
count = worst = 0.0
for l in late:                                  # the same count as in FollowController._plan
    count = count + 1 if l else max(count - 0.25, 0.0)
    worst = max(worst, count)
print(f"late (over {late_ms:g} ms): {late.sum()} of {len(late)}, worst count {worst:g}; in flight the planner is switched off at "
      f"{cfg.follow.planner.late_times}")
