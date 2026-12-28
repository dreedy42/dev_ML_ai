"""Time each detector on the synthetic scene and check it against the known target position.

    python scripts/benchmark.py            # 300 frames per detector
    python scripts/benchmark.py --frames 100 --width 1280 --height 720

Run it on the PC now and on the Pi 5 later: the two columns of numbers are the
low-power vision benchmark.
"""
import argparse
import pathlib
import sys
import time

import cv2

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from followdrone.camera import Intrinsics, SyntheticSource      # noqa: E402
from followdrone.config import Config                           # noqa: E402
from followdrone.detector import make_detector                  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--frames", type=int, default=300)
p.add_argument("--width", type=int, default=640)
p.add_argument("--height", type=int, default=480)
args = p.parse_args()

print(f"{'detector':10s} {'ms/frame':>9s} {'fps':>7s} {'found':>7s} {'error px':>9s}")
for name, target in (("aruco", "aruco"), ("color", "ball"), ("person", "ball")):
    if name == "person" and not hasattr(cv2, "HOGDescriptor"):
        print(f"{name:10s} not in OpenCV {cv2.__version__}")
        continue
    cfg = Config()
    cfg.camera.width, cfg.camera.height = args.width, args.height
    cfg.camera.synthetic_target = target
    cfg.detector.type = name
    source = SyntheticSource(cfg.camera)
    intr = Intrinsics.from_fov(args.width, args.height, cfg.camera.hfov_deg)
    detector = make_detector(cfg.detector, intr)
    n = args.frames if name != "person" else max(args.frames // 10, 5)     # the person detector is slow
    found, err, spent = 0, 0.0, 0.0
    for _ in range(n):
        frame, _t = source.read()
        tic = time.perf_counter()
        det = detector.detect(frame)
        spent += time.perf_counter() - tic
        if det is not None:
            found += 1
            cx, cy, _size = source.truth
            err += ((det.cx - cx) ** 2 + (det.cy - cy) ** 2) ** 0.5
    ms = 1000 * spent / n
    note = "" if name != "person" else "   (no person in this scene: speed only)"
    err_text = f"{err / found:9.2f}" if found else f"{'-':>9s}"
    print(f"{name:10s} {ms:9.2f} {1000 / ms:7.1f} {100 * found / n:6.0f}% {err_text}{note}")
