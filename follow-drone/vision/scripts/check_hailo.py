"""Check the AI HAT+ 2 and each model in a config, on the Pi, before running the follow loop.

    python3 scripts/check_hailo.py --config config/pi5_hailo.yaml
    python3 scripts/check_hailo.py --config config/pi5_hailo.yaml --image me.jpg   # a photo with a person in it

For each model it prints what the .hef expects and returns, and how long one run takes:

    YOLO   input and output shapes, the people found in the picture, ms per frame
    CLIP   the length of the fingerprint vector, ms per crop, and how alike two crops are
    VLM    one question about the picture, the reply, and how long it took

Nothing here moves the drone or talks to the flight controller.
"""
import argparse
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

import cv2                                          # noqa: E402
import numpy as np                                  # noqa: E402

from followdrone.camera import Intrinsics          # noqa: E402
from followdrone.config import load_config         # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--config", default="config/pi5_hailo.yaml")
p.add_argument("--image", help="a photo to test with (default: a grey picture with a drawn figure)")
p.add_argument("--runs", type=int, default=50, help="timed runs for YOLO and CLIP")
p.add_argument("--skip-vlm", action="store_true", help="do not load the VLM (it takes a while)")
args = p.parse_args()
cfg = load_config(args.config)


def timed(fn, n):
    fn()                                            # the first run includes loading
    t0 = time.perf_counter()
    for _ in range(n):
        out = fn()
    return out, (time.perf_counter() - t0) * 1000.0 / n


if args.image:
    frame = cv2.imread(args.image)
    if frame is None:
        sys.exit(f"could not read {args.image}")
    frame = cv2.resize(frame, (cfg.camera.width, cfg.camera.height))
else:
    frame = np.full((cfg.camera.height, cfg.camera.width, 3), 128, np.uint8)
    cv2.rectangle(frame, (290, 150), (350, 400), (40, 40, 200), -1)
    cv2.circle(frame, (320, 125), 25, (120, 150, 200), -1)

print("1. The chip")
from followdrone.hailo import shared_vdevice      # noqa: E402
try:
    shared_vdevice()
    print("   opened OK")
except Exception as e:
    sys.exit(f"   could not open the AI HAT+ 2: {e}\n   Try: hailortcli fw-control identify")

print("2. YOLO")
if cfg.detector.type == "hailo_yolo":
    from followdrone.detector import make_detector  # noqa: E402
    det = make_detector(cfg.detector, Intrinsics.from_config(cfg.camera))
    print(f"   {cfg.detector.yolo.model}: {det.net.describe()}")
    found, ms = timed(lambda: det.detect_all(frame), args.runs)
    print(f"   {ms:.1f} ms per frame; found {len(found)} people")
    for d in found[:5]:
        print(f"     at ({d.cx:.0f}, {d.cy:.0f}) size {d.w:.0f} x {d.h:.0f} score {d.confidence:.2f}")
else:
    print(f"   skipped: detector.type is {cfg.detector.type}")

print("3. CLIP")
if cfg.selector.appearance == "clip":
    from followdrone.hailo import ClipEncoder      # noqa: E402
    enc = ClipEncoder(cfg.hailo.clip_model, cfg.hailo.timeout_ms, cfg.hailo.clip_projection or None)
    print(f"   {cfg.hailo.clip_model}: {enc.net.describe()}")
    crop = frame[100:420, 260:380]
    vec, ms = timed(lambda: enc.encode(crop), args.runs)
    other = enc.encode(np.ascontiguousarray(frame[0:100, 0:120]))
    cos = lambda a, b: float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-9))  # noqa: E731
    print(f"   {ms:.1f} ms per crop; vector of {vec.size} numbers")
    print(f"   same crop twice: {cos(vec, enc.encode(crop)):.3f} (should be 1.000); "
          f"person vs background: {cos(vec, other):.3f} (should be clearly lower)")
else:
    print(f"   skipped: selector.appearance is {cfg.selector.appearance}")

print("4. VLM")
if cfg.selector.judge == "vlm" and not args.skip_vlm:
    from followdrone.hailo import HailoVlm         # noqa: E402
    t0 = time.perf_counter()
    vlm = HailoVlm(cfg.hailo.vlm_model, max_tokens=40)
    print(f"   loaded in {time.perf_counter() - t0:.1f} s; input {vlm.size}")
    t0 = time.perf_counter()
    reply = vlm.generate(np.ascontiguousarray(frame[:, :, ::-1]), "Is there a person in this picture? Answer yes or no.")
    print(f"   reply in {time.perf_counter() - t0:.1f} s: {reply!r}")
    vlm.release()
else:
    print("   skipped")
print("Done. Paste these numbers into your notes: they are the budget the follow loop has to fit in.")
