"""Can the Pi look for walls and trees beside YOLO and still keep up? Times the real follow loop without and with it.

    python3 scripts/bench_depth.py                      # about 2.5 minutes; stop the follow program first
    python3 scripts/bench_depth.py --every 6,8,10       # which pace the Pi can keep up with; half a minute more for each

Nothing is sent: the flight controller is not even connected. Camera and chip are the real ones, and the loop runs
without the network, with it, and both once more. 3 ms of work are added to every picture, about what steering after a person in view costs.
The network's answer is swapped for level ground with a wall, so that the Pi has its full share of work wherever the camera points. So this
says nothing about distances: scripts/check_depth.py is for that.
"""
import argparse
import csv
import faulthandler
import json
import pathlib
import subprocess
import sys
import tempfile
import time

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

HEIGHT_M, WALL_M = 3.5, 6.0


def floor_and_wall(cfg):
    """A network's answer over level ground with a wall across the way."""
    from followdrone.camera import Intrinsics
    from followdrone.geometry import body_from_camera
    from followdrone.obstacles import COLS, ROWS
    w, h = cfg.camera.width, cfg.camera.height
    intr = Intrinsics.from_config(cfg.camera, w, h)
    rays = np.array([[*intr.normalize((c + 0.5) * w / COLS, (r + 0.5) * h / ROWS), 1.0]
                     for r in range(ROWS) for c in range(COLS)])
    d = rays @ body_from_camera(cfg.camera.tilt_down_deg).T
    return (np.maximum(np.maximum(d[:, 2] / HEIGHT_M, d[:, 0] / WALL_M), 0.002) / 0.09).reshape(ROWS, COLS)


class Timed:
    """The depth network, timed. An answer that is ready is swapped for floor_and_wall."""

    def __init__(self, net, answer):
        self.net, self.answer = net, answer
        self.took, self.failed, self.began = [], 0, None
        begin = net.net.begin

        def timed_begin(image, done):
            t = time.perf_counter()

            def finished(answers, error):
                self.took.append((time.perf_counter() - t) * 1000.0)
                self.failed += error is not None
                done(answers, error)
            begin(image, finished)
        net.net.begin = timed_begin
        self.start, self.close = net.start, net.close

    def ready(self):
        return None if self.net.ready() is None else self.answer.copy()


def child(config, folder, frames, every, load_ms):
    limit = 30 + frames / 15                        # after this long it says where it hangs, and ends
    faulthandler.dump_traceback_later(limit, exit=True)
    from followdrone import app, obstacles
    from followdrone.camera import open_source
    from followdrone.config import load_config
    from followdrone.mavlink_io import DryRunVehicle
    cfg = load_config(config)
    cfg.mavlink.live, cfg.obstacles.enabled = False, every > 0
    cfg.obstacles.every_n = every or cfg.obstacles.every_n
    cfg.log.dir, cfg.log.csv, cfg.log.video = folder, True, False
    nets = []
    app.make_depth = lambda o, h: nets.append(Timed(obstacles.make_depth(o, h), floor_and_wall(cfg))) or nets[0]

    def work(*_):                                   # what steering after a person would cost
        end = time.perf_counter() + load_ms / 1000.0
        while time.perf_counter() < end:
            pass
    vehicle = DryRunVehicle()
    vehicle.alt_m = HEIGHT_M
    app.run(cfg, connect=False, display=False, max_frames=frames, source=open_source(cfg.camera), vehicle=vehicle,
            on_frame=work)
    print(f"{time.strftime('%T')} the loop has ended, closing the chip", flush=True)
    if every:
        pathlib.Path(folder, "depth.json").write_text(json.dumps({"took": nets[0].took, "failed": nets[0].failed}))


def one_run(config, folder, frames, every, load_ms):
    """Numbers of one run in a process of its own, leaving out the first two seconds."""
    job = json.dumps([config, folder, frames, every, load_ms])
    said = pathlib.Path(folder, "said.txt")
    with said.open("w") as f:                       # a file, so that nothing is lost when it hangs
        code = subprocess.run([sys.executable, "-u", __file__, "--child", job], stdout=f, stderr=f, cwd=ROOT).returncode
    if code:
        sys.exit(f"the follow loop hung or stopped with an error:\n{said.read_text()[-6000:]}")
    with next(pathlib.Path(folder).glob("run_*.csv")).open() as f:
        rows = list(csv.DictReader(f))
    if len(rows) < frames:
        sys.exit(f"only {len(rows)} of {frames} pictures: the camera stopped part-way")
    rows = rows[60:]
    t, work = (np.array([float(x[k]) for x in rows]) for k in ("t", "work_ms"))
    gap = np.diff(t) * 1000.0
    out = {"rate": 1000.0 / gap.mean(), "missed": 100.0 * float((gap > 50.0).mean()), "longest": gap.max(),
           "work": np.percentile(work, [50, 95, 99])}
    if every:
        depth = json.loads(pathlib.Path(folder, "depth.json").read_text())
        late = int(rows[-1]["depth_failed"] or 0)
        out.update(depth=np.percentile(depth["took"][3:], [50, 95, 100]), answers=len(depth["took"]),
                   failed=max(late, depth["failed"]), room=sum(bool(x["room_ahead_m"]) for x in rows) / len(rows))
    return out


def heat():
    try:
        return " ".join(subprocess.run(["vcgencmd", c], capture_output=True, text=True, timeout=5).stdout.strip()
                        for c in ("measure_temp", "get_throttled"))
    except OSError:
        return "no vcgencmd"


def main():
    from followdrone.config import load_config
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default="config/pi5_backyard_follow_obstacles.yaml")
    p.add_argument("--frames", type=int, default=900, help="pictures in each run")
    p.add_argument("--every", help="paces to try, such as 5,6,8 (default: the one in the settings)")
    p.add_argument("--load-ms", type=float, default=3.0, help="extra work per picture, as with a person in view")
    p.add_argument("--child", help=argparse.SUPPRESS)
    args = p.parse_args()
    if args.child:
        child(*json.loads(args.child))
        return 0
    every = [int(x) for x in args.every.split(",")] if args.every else [load_config(args.config).obstacles.every_n]
    runs = {n: [] for n in [0] + every}
    print(f"before: {heat()}")
    with tempfile.TemporaryDirectory() as tmp:
        for i, n in enumerate(list(runs) * (2 if len(every) == 1 else 1)):
            folder = pathlib.Path(tmp, str(i))
            folder.mkdir()
            r = one_run(args.config, str(folder), args.frames, n, args.load_ms)
            runs[n].append(r)
            print(f"{f'every {n}' if n else 'without'}  {r['rate']:.2f} pictures a second, {r['missed']:.1f} % came more than 50 ms "
                  f"after the last, longest {r['longest']:.0f} ms; work per picture ms: "
                  + " / ".join(f"{x:.1f}" for x in r["work"]) + " (half / 95 % / 99 % are below)", flush=True)
            if n:
                print("         depth network ms: " + " / ".join(f"{x:.1f}" for x in r["depth"]) + " (half / 95 % / longest), "
                      f"{r['answers']} answers, {r['failed']} failed, room measured in {100 * r['room']:.0f} % of pictures", flush=True)
    print(f"after: {heat()}")
    mean = {n: {k: np.mean([r[k] for r in rs]) for k in ("rate", "missed")} for n, rs in runs.items()}
    off, fine = mean[0], True
    for n in every:
        on, rs = mean[n], runs[n]
        fine &= verdict(n, [
            (on["rate"] >= off["rate"] - 0.3, f"{on['rate']:.2f} pictures a second, {off['rate']:.2f} without (at most 0.3 fewer)"),
            (on["missed"] <= off["missed"] + 1.0, f"{on['missed']:.1f} % late, {off['missed']:.1f} % without (at most 1 point more)"),
            (all(r["depth"][1] < 100.0 for r in rs), "the network answers within 100 ms (95 % of the time)"),
            (not any(r["failed"] for r in rs), "no failed answers"),
            (all(r["room"] > 0.95 for r in rs), "room measured in over 95 % of the pictures"),
        ])
    return 0 if fine else 1


def verdict(n, checks):
    print(f"looking at every {n}. picture:")
    for ok, what in checks:
        print("  PASS" if ok else "  FAIL", what)
    return all(ok for ok, _ in checks)


if __name__ == "__main__":
    raise SystemExit(main())
