"""Calibrate the camera from pictures of a chessboard. See followdrone/calibration.py for why.

    python scripts/calibrate_camera.py --print-board                      # writes chessboard.png to print
    python scripts/calibrate_camera.py --images "calib/*.jpg"             # pictures you took already
    python scripts/calibrate_camera.py --live --config config/pi5.yaml    # take them with the camera

With --live it saves a picture each time the board is found somewhere new (it works without a
screen, so it runs on the drone's computer), and calibrates once it has --count pictures.
Measure one printed square with a ruler and pass it as --square-mm.
"""
import argparse
import glob
import pathlib
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from followdrone.calibration import board_image, calibrate, find_corners     # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--print-board", action="store_true", help="write chessboard.png and stop")
p.add_argument("--images", help="glob of pictures, e.g. calib/*.jpg")
p.add_argument("--live", action="store_true", help="take the pictures with the configured camera")
p.add_argument("--config", default="config/default.yaml")
p.add_argument("--cols", type=int, default=9, help="inner corners across")
p.add_argument("--rows", type=int, default=6, help="inner corners down")
p.add_argument("--square-mm", type=float, default=25.0, help="measured size of one printed square")
p.add_argument("--count", type=int, default=20, help="pictures to collect with --live")
p.add_argument("--out", default="calib", help="folder for pictures taken with --live")
args = p.parse_args()
inner = (args.cols, args.rows)

if args.print_board:
    cv2.imwrite("chessboard.png", board_image(inner))
    print(f"wrote chessboard.png ({inner[0]} x {inner[1]} inner corners). Print it at 100 % and measure a square.")
    raise SystemExit(0)

corner_sets, size = [], None
if args.images:
    for path in sorted(glob.glob(args.images)):
        img = cv2.imread(path)
        if img is None:
            continue
        size = (img.shape[1], img.shape[0])
        found = find_corners(img, inner)
        print(f"{'found' if found is not None else 'no board'}  {path}")
        if found is not None:
            corner_sets.append(found)
elif args.live:
    from followdrone.camera import open_source
    from followdrone.config import load_config
    cfg = load_config(args.config if pathlib.Path(args.config).exists() else None)
    source = open_source(cfg.camera)
    out = pathlib.Path(args.out)
    out.mkdir(exist_ok=True)
    last_centre, t_last = None, time.monotonic()
    try:
        while len(corner_sets) < args.count:
            frame, _t = source.read()
            if frame is None:                              # a live camera may miss one, above all the first
                if not getattr(source, "live", False) or time.monotonic() - t_last > cfg.camera.start_timeout_s:
                    break
                time.sleep(0.005)
                continue
            t_last = time.monotonic()
            size = (frame.shape[1], frame.shape[0])
            found = find_corners(frame, inner)
            if found is None:
                continue
            centre = found.reshape(-1, 2).mean(axis=0)
            if last_centre is not None and np.linalg.norm(centre - last_centre) < 0.08 * size[0]:
                continue                                   # move the board before the next picture
            last_centre = centre
            cv2.imwrite(str(out / f"view_{len(corner_sets):02d}.png"), frame)
            corner_sets.append(found)
            print(f"picture {len(corner_sets)} of {args.count}")
            time.sleep(0.5)
    finally:
        source.release()
else:
    p.error("give --images, --live or --print-board")

result = calibrate(corner_sets, size, inner, args.square_mm / 1000.0)
print()
print(result.yaml())
if result.rms_px > 1.0:
    print("The error is high (above 1 px): retake blurred pictures and spread the board over the whole frame.")
