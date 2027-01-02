"""What the depth network on the AI HAT sees, in metres, next to what a tape measure says. Sends nothing to the drone.

    python3 scripts/check_depth.py --tape --height 1.5      # asks what stands there and how far, and says PASS or FAIL
    python3 scripts/check_depth.py --height 1.5             # only prints what it sees, until Ctrl+C

PROPELLERS OFF. Put the drone outdoors on something steady, at the very edge so that the table itself is not in the picture,
level, with level ground in front. --height is the camera's height above that ground, at least 1 m and best about 1.5,
--pitch how far the nose points up (degrees). Measure from the camera along the ground. Point it straight at a wall at 8 m, then 5,
then 3: farthest first, because close to a wall it needs the scale it learned from farther away. Then a tree, a pole and a parked car.
--image FILE uses a 640 x 480 photo from the drone's camera instead.
"""
import argparse
import math
import pathlib
import sys
import time

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from followdrone.app import claim_camera                         # noqa: E402
from followdrone.camera import Intrinsics, open_source           # noqa: E402
from followdrone.config import load_config                       # noqa: E402
from followdrone.geometry import Attitude                        # noqa: E402
from followdrone.obstacles import Sight, make_depth              # noqa: E402

WAYS = (-40, -20, 0, 20, 40)
LOOKS = 9                   # for one distance: the middle one counts
STALE = 6                   # pictures the camera may still hold from before the drone was moved
NEAR_M = 6.0                # up to here a reading has to be right; farther away it is only written down
TOO_FAR = 1.25


def judge(tape_m, read_m):
    """(passed, what to say). passed is None when the distance is only written down."""
    seen = math.isfinite(read_m)
    says = f"reads {read_m:.1f} m, tape {tape_m:.1f} m" if seen else f"saw nothing, tape {tape_m:.1f} m"
    if tape_m > NEAR_M:
        return None, f"{says}: only written down, {NEAR_M:g} m and nearer is what counts"
    if not seen:
        return False, f"FAIL  {says}: it would fly into this"
    if read_m > TOO_FAR * tape_m:
        return False, f"FAIL  {says}: {100 * (read_m / tape_m - 1):.0f} % too far, it would brake too late"
    if read_m < tape_m / 1.5:
        return True, f"PASS  {says}: much too near, so it would stop early"
    return True, f"PASS  {says}"


def better_gain(gain, power, pairs):
    """The obstacles.squash_gain with which the middle one of these (tape, reading) pairs would have been right."""
    ratio = [read / tape for tape, read in pairs if math.isfinite(read)]
    return gain * float(np.median(ratio)) ** power if ratio else None


def tape_check(look, cfg, height_m, folder, ask=input):
    """Ask for a thing and its distance, look at it, and say whether the two agree. True when everything near passed."""
    import csv
    import cv2
    rows, pairs = [], []
    print("Propellers off. Farthest first: 8 m, then 5, then 3. An empty line ends.")
    try:
        while True:
            thing = ask("What is straight ahead (wall, tree, pole, car)? ").strip()
            if not thing:
                break
            try:
                tape = float(ask("How far by the tape, in metres? ").strip().replace(",", "."))
            except ValueError:
                print("that is not a number, once more")
                continue
            if not tape > 0:
                continue
            reads, frame, answer = [], None, None
            for n in range(STALE + LOOKS):
                found, frame, answer = look()
                if n >= STALE and found is not None:
                    reads.append(ahead(found, cfg.obstacles.range_m))
            if len(reads) <= LOOKS // 2:
                print("not measured: no ground in the picture to take the scale from. Is the table in the way? Is the height right?")
                continue
            read = float(np.median(reads))
            passed, text = judge(tape, read)
            print("  " + text)
            folder.mkdir(parents=True, exist_ok=True)
            name = f"{len(rows) + 1:02d}"
            cv2.imwrite(str(folder / f"{name}.png"), frame)
            np.save(folder / f"{name}.npy", answer)
            rows.append([name, thing, tape, height_m, f"{read:.2f}", " ".join(f"{r:.2f}" for r in reads), {True: "pass", False: "fail", None: ""}[passed]])
            if passed is not None:
                pairs.append((tape, read))
            with (folder / "tape.csv").open("w", newline="") as f:      # after each one, so that nothing is lost
                csv.writer(f).writerows([["picture", "thing", "tape_m", "height_m", "read_m", "looks_m", "result"], *rows])
    except (KeyboardInterrupt, EOFError):
        print()
    if not pairs:
        print(f"nothing measured at {NEAR_M:g} m or nearer, so this says nothing yet")
        return False
    failed = [r for r in rows if r[-1] == "fail"]
    print(f"{len(pairs) - len(failed)} of {len(pairs)} passed. Pictures and numbers are in {folder}")
    if failed:
        gain = better_gain(cfg.obstacles.squash_gain, cfg.obstacles.squash_power, pairs)
        print("Do NOT fly with obstacle stopping yet." + ("" if gain is None or gain <= cfg.obstacles.squash_gain else
              f" obstacles.squash_gain {gain:.2f} instead of {cfg.obstacles.squash_gain:g} would put the middle one of these right; then measure again."))
    return not failed


def ahead(found, range_m):
    """The nearest thing within 6 degrees of straight ahead, inf when there is none in range."""
    near = min(found[1][np.abs(np.degrees(found[0])) < 6], default=math.inf)
    return float(near) if near <= range_m else math.inf


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default="config/pi5_backyard_follow_obstacles.yaml")
    p.add_argument("--height", type=float, required=True, help="camera above the ground, metres (1 or more)")
    p.add_argument("--pitch", type=float, default=0.0, help="nose up, degrees")
    p.add_argument("--tape", action="store_true", help="ask for the tape measure's distances and judge the readings")
    p.add_argument("--image", help="a picture file instead of the camera")
    args = p.parse_args()
    if args.height < 1.0:
        p.error("--height must be 1 m or more: lower down the ground cannot give the scale")
    if args.tape and args.image:
        p.error("--tape looks through the camera, not at --image")
    cfg = load_config(args.config)
    source = claim = None
    if args.image:
        import cv2
        picture = cv2.imread(args.image)
        if picture is None:
            print(f"cannot read {args.image}", file=sys.stderr)
            return 2
    net = make_depth(cfg.obstacles, cfg.hailo)
    sight, took = None, 0.0

    def look():
        """(what it found or None, the picture, the network's answer)"""
        nonlocal sight, took
        frame = picture if source is None else None
        until = time.monotonic() + cfg.camera.start_timeout_s
        while frame is None:
            frame, _ = source.read()
            if frame is None and time.monotonic() > until:
                raise RuntimeError("no picture from the camera")
        h, w = frame.shape[:2]
        sight = sight or Sight(cfg.obstacles, Intrinsics.from_config(cfg.camera, w, h), w, h, cfg.camera.tilt_down_deg)
        start = time.perf_counter()
        net.start(frame)
        answer = None
        while answer is None:
            time.sleep(0.0005)
            answer = net.ready()
        took = (time.perf_counter() - start) * 1000.0
        return sight.look(answer, Attitude(pitch=math.radians(args.pitch)), args.height), frame, answer

    try:
        if not args.image:
            claim = None if cfg.camera.source == "synthetic" else claim_camera()       # the live page lets go of it
            source = open_source(cfg.camera)
        if args.tape:
            folder = pathlib.Path(cfg.log.dir) / time.strftime("tape_%Y%m%d_%H%M%S")
            return 0 if tape_check(look, cfg, args.height, folder) else 1
        print("metres to the nearest thing at the drone's height, by direction")
        print("   ".join(f"{abs(w)} {'left' if w < 0 else 'right'}" if w else "ahead" for w in WAYS) + "   ground fit   ms")
        while True:
            found, _, _ = look()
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
    except RuntimeError as e:
        print(e, file=sys.stderr)
        return 2
    finally:
        net.close()
        if source is not None:
            source.release()
        if claim is not None:
            claim.close()


if __name__ == "__main__":
    raise SystemExit(main())
