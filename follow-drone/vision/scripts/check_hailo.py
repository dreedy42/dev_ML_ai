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

from followdrone.appearance import CallableEmbedding  # noqa: E402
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

failures = []


def section(title, wanted, why_skipped, body):
    """Run one check. A failure is reported and the next check still runs."""
    print(title)
    if not wanted:
        print(f"   skipped: {why_skipped}")
        return
    try:
        body()
    except Exception as e:                      # report it and carry on with the other models
        failures.append(title)
        print(f"   FAILED: {type(e).__name__}: {e}")


def check_yolo():
    from followdrone.detector import make_detector
    det = make_detector(cfg.detector, Intrinsics.from_config(cfg.camera))
    print(f"   {cfg.detector.yolo.model}: {det.net.describe()}")
    found, ms = timed(lambda: det.detect_all(frame), args.runs)
    print(f"   {ms:.1f} ms per frame; found {len(found)} people"
          + ("" if args.image else " (the drawn test picture has no real person: use --image for a real check)"))
    for d in found[:5]:
        print(f"     at ({d.cx:.0f}, {d.cy:.0f}) size {d.w:.0f} x {d.h:.0f} score {d.confidence:.2f}")


def check_clip():
    from followdrone.hailo import ClipEncoder
    enc = ClipEncoder(cfg.hailo.clip_model, cfg.hailo.timeout_ms, cfg.hailo.clip_projection or None)
    print(f"   {cfg.hailo.clip_model}: {enc.net.describe()}")
    crop = np.ascontiguousarray(frame[100:420, 260:380])
    vec, ms = timed(lambda: enc.encode(crop), args.runs)
    other = enc.encode(np.ascontiguousarray(frame[0:100, 0:120]))
    unit = lambda v: v / (np.linalg.norm(v) + 1e-9)     # noqa: E731
    like = lambda a, b: CallableEmbedding(enc.encode).similarity(unit(a), unit(b))  # noqa: E731
    print(f"   {ms:.1f} ms per crop; vector of {vec.size} numbers")
    print(f"   same crop twice: {like(vec, enc.encode(crop)):.3f} (should be 1.000); "
          f"middle vs top-left corner: {like(vec, other):.3f} (should be clearly lower)")


def check_vlm():
    from followdrone.hailo import HailoVlm
    t0 = time.perf_counter()
    vlm = HailoVlm(cfg.hailo.vlm_model, max_tokens=40)
    print(f"   loaded in {time.perf_counter() - t0:.1f} s; input {vlm.size}")
    t0 = time.perf_counter()
    reply = vlm.generate(np.ascontiguousarray(frame[:, :, ::-1]), "Is there a person in this picture? Answer yes or no.")
    print(f"   reply in {time.perf_counter() - t0:.1f} s: {reply!r}")


section("2. YOLO", cfg.detector.type == "hailo_yolo", f"detector.type is {cfg.detector.type}", check_yolo)
section("3. CLIP", cfg.selector.appearance == "clip", f"selector.appearance is {cfg.selector.appearance}", check_clip)
section("4. VLM", bool(cfg.hailo.vlm_model) and not args.skip_vlm,
        "--skip-vlm" if args.skip_vlm else "hailo.vlm_model is empty", check_vlm)

from followdrone.hailo import release_vdevice      # noqa: E402
release_vdevice()                                   # close every model, then the chip, in that order
if failures:
    print(f"Finished with {len(failures)} failed: {', '.join(failures)}. The rest are above.")
else:
    print("Done. Paste these numbers into your notes: they are the budget the follow loop has to fit in.")
