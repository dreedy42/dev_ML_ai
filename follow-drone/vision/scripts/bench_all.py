"""Do re-ID, planning ahead and the look for walls all fit beside YOLO? Times the real follow loop with each of them and together.

    python3 scripts/bench_all.py            # about 5 minutes; stop the follow program first. PROPS OFF

Nothing is sent: the flight controller is not even connected. Camera and chip are the real ones. YOLO works on every real
picture, and then its answer is swapped for a made-up walker, so that the whole program works as it does in flight: the lock,
the colours, the planner, and re-ID at its busiest (10 looks a second). The depth network's answer is swapped for level
ground with a wall. So this says nothing about how well they see.

A flight has more to do than this, above all reading the flight controller. Following a real person took 31.0 ms per picture
on January 2 (95 % of them under 31.9; --work-ms), so the first run finds out how much is missing, and that is added to every picture in the others.
"""
import argparse
import csv
import json
import math
import pathlib
import statistics
import subprocess
import sys
import tempfile
import time

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from bench_depth import HEIGHT_M, ROOT, Timed, floor_and_wall, heat      # noqa: E402

SMALL = "models/yolov8s_h10.hef"           # the one in config/pi5_yolo_small.yaml
CASES = {                       # what each run has on: re-ID, planner, depth, and what else is different
    "follow": ("follow alone", False, False, False, {}),
    "reid": ("+ re-ID", True, False, False, {}),
    "plan": ("+ planner", False, True, False, {}),
    "both": ("+ re-ID + planner", True, True, False, {}),
    "all": ("all three", True, True, True, {}),
    "all25": ("all three, 25 pictures/s", True, True, True, {"fps": 25}),          # as in the settings file
    "all20": ("all three, depth every 20th", True, True, True, {"every_n": 20}),
    "small": ("all three, YOLOv8s", True, True, True, {"model": SMALL}),
}


class Walker:
    """Somebody who walks to and fro in front of the drone, painted into the picture so that the colours stay the same."""

    def __init__(self, source, cfg):
        from followdrone.camera import Intrinsics
        self._source, self.cfg, self.lens = source, cfg, Intrinsics.from_config(cfg.camera)
        self.gap, self.start, self.last, self.box = 8.0, None, None, None
        self.vehicle = None
        self.live = getattr(source, "live", False)

    def read(self):
        frame, t = self._source.read()
        if frame is None:
            return frame, t
        self.start = self.start or t
        s, dt = t - self.start, 0.0 if self.last is None else t - self.last
        self.last = t
        self.gap = min(max(self.gap + (1.3 * (1 if s % 14 < 7 else -1) - self.vehicle.speed) * dt, 5.0), 14.0)
        top, bottom = (self.lens.cy + self.lens.fy * math.tan(math.atan2(d, self.gap) - math.radians(self.cfg.camera.tilt_down_deg))
                       for d in (HEIGHT_M - 1.7, HEIGHT_M))
        h = bottom - top
        x, w = self.lens.cx + 40 * math.sin(0.5 * s), 0.35 * h
        self.box = (x, (top + bottom) / 2, w, h)
        frame = frame.copy()
        x0, x1, y0, y1 = (max(int(v), 0) for v in (x - w / 2, x + w / 2, top, bottom))
        mid = (y0 + y1) // 2
        frame[y0:mid, x0:x1] = (60, 70, 190)
        frame[mid:y1, x0:x1] = (150, 110, 70)
        return frame, t

    def release(self):
        self._source.release()


def spin(ms):
    end = time.perf_counter() + ms / 1000.0
    while time.perf_counter() < end:
        pass


def child(config, folder, seconds, case, load_ms):
    import faulthandler
    faulthandler.dump_traceback_later(60 + 2 * seconds, exit=True)
    from followdrone import app, obstacles
    from followdrone.camera import open_source
    from followdrone.config import load_config
    from followdrone.detector import Detection
    from followdrone.mavlink_io import DryRunVehicle
    _, reid, plan, depth, other = CASES[case]
    cfg = load_config(config)
    cfg.mavlink.live = False
    cfg.selector.reid = "hailo" if reid else "none"
    cfg.selector.reid_learn_s = cfg.selector.reid_doubt_s       # as often as it looks when it is in doubt
    cfg.follow.planner.enabled, cfg.obstacles.enabled = plan, depth
    cfg.camera.fps = cfg.mavlink.rate_hz = other.get("fps", 30)
    cfg.obstacles.every_n = other.get("every_n", cfg.obstacles.every_n)
    cfg.detector.yolo.model = other.get("model", cfg.detector.yolo.model)
    cfg.log.dir, cfg.log.csv, cfg.log.video = folder, True, False
    nets, reids = [], []
    app.make_depth = lambda o, h: nets.append(Timed(obstacles.make_depth(o, h), floor_and_wall(cfg))) or nets[0]
    make_reid = app.make_reid
    app.make_reid = lambda *a: reids.append(make_reid(*a)) or reids[0]       # as app.py would, but a failure shows below
    walker = Walker(open_source(cfg.camera), cfg)
    make = app.make_detector

    def detector(*a):
        d = make(*a)
        real = d.detect_all
        d.detect_all = lambda frame: (real(frame), [Detection(*walker.box, confidence=0.9, label="person",
                                       range_m=walker.lens.fy * cfg.detector.person.person_height_m / walker.box[3])])[1]
        return d
    app.make_detector = detector

    class Vehicle(DryRunVehicle):
        alt, speed = HEIGHT_M, 0.0

        def send(self, cmd):
            self.speed += (cmd.vx - self.speed) / (0.34 * cfg.camera.fps)
            self.velocity = (self.speed, 0.0, 0.0)
            spin(load_ms)                                       # inside the time the log counts as work
            return super().send(cmd)
    walker.vehicle = vehicle = Vehicle()
    vehicle.alt_m, vehicle.velocity = HEIGHT_M, (0.0, 0.0, 0.0)
    claim = None if cfg.camera.source == "synthetic" else app.claim_camera()       # from the live page, for this run
    app.run(cfg, connect=False, display=False, max_frames=round(seconds * cfg.camera.fps), source=walker, vehicle=vehicle)
    if claim is not None:
        claim.close()
    w = reids[0].worker if reids and reids[0] else None
    pathlib.Path(folder, "extra.json").write_text(json.dumps({
        "fps": cfg.camera.fps, "depth": nets[0].took[3:] if nets else [], "depth_failed": nets[0].failed if nets else 0,
        "reid": list(w.ms) if w else [], "reid_failed": w.failed if w else 0, "reid_error": w.last_error if w else ""}))


def one_run(args, case, load_ms, seconds):
    with tempfile.TemporaryDirectory() as folder:
        said = pathlib.Path(folder, "said.txt")
        with said.open("w") as f:
            code = subprocess.run([sys.executable, "-u", __file__, "--child", json.dumps([args.config, folder, seconds, case, load_ms])],
                                  stdout=f, stderr=f, cwd=ROOT).returncode
        if code or not pathlib.Path(folder, "extra.json").exists():
            print(f"{CASES[case][0]}: this run failed. The end of it:\n{said.read_text()[-3000:]}", flush=True)
            return None
        with next(pathlib.Path(folder).glob("run_*.csv")).open() as f:
            rows = list(csv.DictReader(f))[60:]
        extra = json.loads(pathlib.Path(folder, "extra.json").read_text())
    t = np.array([float(r["t"]) for r in rows])
    gap = np.diff(t) * 1000.0
    period = 1000.0 / extra["fps"]
    col = {k: [float(r[k]) for r in rows if r.get(k)] for k in ("work_ms", "detect_ms", "plan_ms", "depth_failed")}
    return dict(extra, rate=1000.0 / gap.mean(), late=100.0 * float((gap > 1.5 * period).mean()), period=period, col=col,
                locked=sum(r["lock"] == "locked" for r in rows) / len(rows), planned=len(col["plan_ms"]) / len(rows),
                longest=gap.max())


def mid(ms):
    return f"{statistics.median(ms):.1f}/{np.percentile(ms, 95):.1f}" if ms else "-"


def problems(case, r, base):
    """Why this run is a FAIL; nothing means PASS."""
    _, reid, plan, depth, _ = CASES[case]
    out = []
    want = base["rate"] * r["fps"] / base["fps"] - 0.3
    if r["rate"] < want:
        out.append(f"{r['rate']:.2f} pictures a second, needs {want:.2f}")
    if r["late"] > base["late"] + 1.0:
        out.append(f"{r['late']:.1f} % late, at most {base['late'] + 1.0:.1f}")
    if r["locked"] < 0.95:
        out.append(f"the walker was locked in only {100 * r['locked']:.0f} %, so this timed too little")
    if plan and r["planned"] < 0.95:
        out.append(f"the planner ran in only {100 * r['planned']:.0f} % of the pictures")
    if reid and (not r["reid"] or r["reid_failed"]):
        out.append(f"re-ID: {len(r['reid'])} answers, {r['reid_failed']} failed {r['reid_error']}")
    if depth and (not r["depth"] or r["depth_failed"] or max(r["col"]["depth_failed"], default=0)):
        out.append(f"depth network: {len(r['depth'])} answers, some failed")
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default="config/pi5_backyard_all_watch.yaml")
    p.add_argument("--seconds", type=float, default=30.0, help="length of each run")
    p.add_argument("--only", default=",".join(CASES), help="which runs, out of: " + ",".join(CASES))
    p.add_argument("--work-ms", type=float, default=31.0, help="work per picture that follow alone is brought up to")
    p.add_argument("--child", help=argparse.SUPPRESS)
    args = p.parse_args()
    if args.child:
        child(*json.loads(args.child))
        return 0
    cases = args.only.split(",")
    if set(cases) - set(CASES):
        p.error("--only takes " + ",".join(CASES))
    print(f"props off, nothing is sent. before: {heat()}")
    first = one_run(args, "follow", 0.0, max(args.seconds / 2, 4.0))
    if first is None:
        return 2
    here = statistics.median(first["col"]["work_ms"])
    load = max(args.work_ms - here, 0.0)
    print(f"follow alone takes {here:.1f} ms here; {load:.1f} ms are added to make it {args.work_ms:g}", flush=True)
    print(f"\n{'ms: middle/95 %':26s}{'pict/s':>7}{'late':>7}{'longest':>9}   {'work':11s}{'YOLO':11s}{'plan':9s}{'re-ID':10s}{'depth':10s}")
    base, fine = None, True
    for case in ["follow"] + [c for c in cases if c != "follow"]:
        r = one_run(args, case, load, args.seconds)
        if r is None:
            fine = False
            if base is None:
                return 2
            continue
        base = base or r
        c, why = r["col"], problems(case, r, base)
        fine &= not why
        print(f"{CASES[case][0]:26s}{r['rate']:7.2f}{r['late']:6.1f}%{r['longest']:9.0f}   {mid(c['work_ms']):11s}{mid(c['detect_ms']):11s}"
              f"{mid(c['plan_ms']):9s}{mid(r['reid']):10s}{mid(r['depth']):10s}{'FAIL: ' + '; '.join(why) if why else 'PASS'}", flush=True)
    print(f"after: {heat()}")
    return 0 if fine else 1


if __name__ == "__main__":
    raise SystemExit(main())
