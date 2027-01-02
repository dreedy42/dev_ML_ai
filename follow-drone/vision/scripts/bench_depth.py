"""Can the Pi look for walls and trees beside YOLO and still keep up? Times the real follow loop without and with it.

    python3 scripts/bench_depth.py                      # about 2.5 minutes; stop the follow program first

Nothing is sent: the flight controller is not even connected. Camera and chip are the real ones, and the loop runs
four times: without, with, without, with. The network looks at every third picture, as in flight. Its answer is then
swapped for level ground with a wall, so that the Pi has its full share of work wherever the camera points. So this
says nothing about distances: scripts/check_depth.py is for that.
"""
import argparse
import csv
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


def child(config, folder, frames, on):
    from followdrone import app, obstacles
    from followdrone.camera import open_source
    from followdrone.config import load_config
    from followdrone.mavlink_io import DryRunVehicle
    cfg = load_config(config)
    cfg.mavlink.live, cfg.obstacles.enabled = False, on
    cfg.log.dir, cfg.log.csv, cfg.log.video = folder, True, False
    nets = []
    app.make_depth = lambda o, h: nets.append(Timed(obstacles.make_depth(o, h), floor_and_wall(cfg))) or nets[0]
    vehicle = DryRunVehicle()
    vehicle.alt_m = HEIGHT_M
    app.run(cfg, connect=False, display=False, max_frames=frames, source=open_source(cfg.camera), vehicle=vehicle)
    if on:
        pathlib.Path(folder, "depth.json").write_text(json.dumps({"took": nets[0].took, "failed": nets[0].failed}))


def one_run(config, folder, frames, on):
    """Numbers of one run in a process of its own, leaving out the first two seconds."""
    job = json.dumps([config, folder, frames, on])
    r = subprocess.run([sys.executable, __file__, "--child", job], capture_output=True, text=True,
                       timeout=60 + frames / 10, cwd=ROOT)
    if r.returncode:
        sys.exit(f"the follow loop stopped with an error:\n{(r.stdout + r.stderr)[-2500:]}")
    with next(pathlib.Path(folder).glob("run_*.csv")).open() as f:
        rows = list(csv.DictReader(f))
    if len(rows) < frames:
        sys.exit(f"only {len(rows)} of {frames} pictures: the camera stopped part-way")
    rows = rows[60:]
    t, work = (np.array([float(x[k]) for x in rows]) for k in ("t", "work_ms"))
    gap = np.diff(t) * 1000.0
    out = {"rate": 1000.0 / gap.mean(), "missed": 100.0 * float((gap > 50.0).mean()), "longest": gap.max(),
           "work": np.percentile(work, [50, 95, 99])}
    if on:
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
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default="config/pi5_backyard_follow_obstacles.yaml")
    p.add_argument("--frames", type=int, default=900, help="pictures in each run")
    p.add_argument("--child", help=argparse.SUPPRESS)
    args = p.parse_args()
    if args.child:
        child(*json.loads(args.child))
        return 0
    runs = {False: [], True: []}
    print(f"before: {heat()}")
    with tempfile.TemporaryDirectory() as tmp:
        for i, on in enumerate((False, True, False, True)):
            folder = pathlib.Path(tmp, str(i))
            folder.mkdir()
            n = one_run(args.config, str(folder), args.frames, on)
            runs[on].append(n)
            print(f"{'with   ' if on else 'without'}  {n['rate']:.2f} pictures a second, {n['missed']:.1f} % came more than 50 ms "
                  f"after the last, longest {n['longest']:.0f} ms; work per picture ms: "
                  + " / ".join(f"{x:.1f}" for x in n["work"]) + " (half / 95 % / 99 % are below)", flush=True)
            if on:
                print("         depth network ms: " + " / ".join(f"{x:.1f}" for x in n["depth"]) + " (half / 95 % / longest), "
                      f"{n['answers']} answers, {n['failed']} failed, room measured in {100 * n['room']:.0f} % of pictures", flush=True)
    print(f"after: {heat()}")
    off, on = ({k: np.mean([r[k] for r in runs[b]]) for k in ("rate", "missed")} for b in (False, True))
    checks = [
        (on["rate"] >= off["rate"] - 0.3, f"pictures a second: {off['rate']:.2f} without, {on['rate']:.2f} with (at most 0.3 fewer)"),
        (on["missed"] <= off["missed"] + 1.0, f"late pictures: {off['missed']:.1f} % without, {on['missed']:.1f} % with (at most 1 point more)"),
        (all(r["depth"][1] < 100.0 for r in runs[True]), "the network answers within 100 ms (95 % of the time)"),
        (not any(r["failed"] for r in runs[True]), "no failed answers"),
        (all(r["room"] > 0.95 for r in runs[True]), "room measured in over 95 % of the pictures"),
    ]
    for ok, what in checks:
        print("PASS" if ok else "FAIL", what)
    return 0 if all(ok for ok, _ in checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
