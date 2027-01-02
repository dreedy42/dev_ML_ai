"""What the depth network on the AI HAT sees, in metres, next to what a tape measure says.

    python3 scripts/check_depth.py --config config/pi5_backyard_follow_obstacles.yaml --height 1.5 --pitch 0

Put the drone, propellers off, on something steady outdoors with level ground in front. --height is the camera's height
above that ground, --pitch how far the drone's nose points up (degrees). Stand it 3, 5 and 8 m from a wall, then from a
tree, and write down both numbers. Ctrl+C stops. --image FILE uses a 640 x 480 photo from the drone's camera instead.
"""
import argparse
import math
import pathlib
import sys
import time

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from followdrone.camera import Intrinsics, open_source           # noqa: E402
from followdrone.config import load_config                       # noqa: E402
from followdrone.geometry import Attitude                        # noqa: E402
from followdrone.obstacles import Sight, make_depth              # noqa: E402

WAYS = (-40, -20, 0, 20, 40)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default="config/pi5_backyard_follow_obstacles.yaml")
    p.add_argument("--height", type=float, required=True, help="camera above the ground, metres (1 or more)")
    p.add_argument("--pitch", type=float, default=0.0, help="nose up, degrees")
    p.add_argument("--image", help="a picture file instead of the camera")
    args = p.parse_args()
    cfg = load_config(args.config)
    net = make_depth(cfg.obstacles, cfg.hailo)
    source = None
    if args.image:
        import cv2
        frame = cv2.imread(args.image)
        if frame is None:
            print(f"cannot read {args.image}", file=sys.stderr)
            return 2
    else:
        source = open_source(cfg.camera)
    print("metres to the nearest thing at the drone's height, by direction")
    print("   ".join(f"{abs(w)} {'left' if w < 0 else 'right'}" if w else "ahead" for w in WAYS) + "   ground fit   ms")
    sight = None
    try:
        while True:
            if source is not None:
                frame, _ = source.read()
                if frame is None:
                    continue
            h, w = frame.shape[:2]
            sight = sight or Sight(cfg.obstacles, Intrinsics.from_config(cfg.camera, w, h), w, h, cfg.camera.tilt_down_deg)
            start = time.perf_counter()
            net.start(frame)
            answer = None
            while answer is None:
                time.sleep(0.0005)
                answer = net.ready()
            took = (time.perf_counter() - start) * 1000.0
            found = sight.look(answer, Attitude(pitch=math.radians(args.pitch)), args.height)
            if found is None:
                print("not measured: no ground in the picture to take the scale from")
            else:
                way, far = np.degrees(found[0]), found[1]
                near = [min(far[np.abs(way - a) < 6], default=math.inf) for a in WAYS]
                fit = "-" if sight.error is None else f"{sight.error:.3f}"
                print("   ".join("  none" if n > cfg.obstacles.range_m else f"{n:6.1f}" for n in near) + f"   {fit:>10}   {took:.1f}")
            if source is None:
                return 0
            time.sleep(0.5)
    except KeyboardInterrupt:
        return 0
    finally:
        net.close()
        if source is not None:
            source.release()


if __name__ == "__main__":
    raise SystemExit(main())
