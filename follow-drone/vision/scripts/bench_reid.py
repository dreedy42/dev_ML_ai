"""Does re-ID slow YOLO down? Run ON THE PI, PROPS OFF. It connects to no flight controller, so nothing can move.

    python3 scripts/bench_reid.py models/repvgg_a0_person_reid_512.hef models/osnet_x1_0.hef
    python3 scripts/bench_reid.py --pretend x.hef          # on a laptop: no chip, no camera, only to try the script

The whole follow loop runs with the real camera: first YOLO alone, then with re-ID crops handed over in the
background at several rates, then YOLO alone again, in case the Pi has become slower from the heat. Each run
is a process of its own, as in flight. What to look for:

    YOLO      the last columns should hardly grow. There are 33.3 ms per picture, and about 2 to spare.
    other     the rest of the work on a picture. It grows when the re-ID thread keeps Python's lock.
    pictures  per second, and how many came more than half a picture late.

The first lines say whether the two networks let go of Python's lock while the chip works. If either holds it
("longest silence" near the time of a whole run), do not fly with re-ID: it needs a process of its own.
"""
import argparse
import csv
import json
import pathlib
import statistics
import subprocess
import sys
import tempfile
import threading
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("models", nargs="+", help="re-identification .hef files")
p.add_argument("--config", default="config/pi5_yolo.yaml", help="settings with YOLOv8m")
p.add_argument("--rates", default="1,5,10,30", help="re-ID crops a second; 30 is one with every picture")
p.add_argument("--seconds", type=float, default=30.0, help="length of each run")
p.add_argument("--no-priority", action="store_true", help="do not let YOLO go first, to see whether that helps")
p.add_argument("--pretend", action="store_true", help="no chip and no camera: waits in their place")
p.add_argument("--child", help=argparse.SUPPRESS)
args = p.parse_args()


def pretend():
    """Stand-ins with guessed times: YOLO 28 ms, re-ID 3 ms, one at a time on the chip."""
    import numpy as np
    from followdrone import hailo
    chip = threading.Lock()

    class Network:
        def __init__(self, path, timeout_ms=0, setting="", priority=None):
            self.yolo = "yolo" in path
            self.input_shape = (640, 640, 3) if self.yolo else (256, 128, 3)

        def run(self, image):
            with chip:
                time.sleep(0.028 if self.yolo else 0.003)
            return {"out": [np.zeros((0, 5), np.float32)] if self.yolo else np.ones(512, np.float32)}

    class Camera:
        live, due = True, time.monotonic()

        def read(self):
            self.due = max(self.due + 1 / 30, time.monotonic() - 1 / 30)
            time.sleep(max(self.due - time.monotonic(), 0.0))
            return np.zeros((480, 640, 3), np.uint8), time.monotonic()

        def release(self):
            pass
    hailo.HailoNetwork = Network
    return Camera()


def silence(run, n=50):
    """The longest time another thread got no turn while run() was called n times, and the median run, in ms."""
    gaps, stop = [], threading.Event()

    def tick():
        last = time.perf_counter()
        while not stop.is_set():
            time.sleep(0.0005)
            now = time.perf_counter()
            gaps.append((now - last) * 1000.0)
            last = now
    run()                                                   # the first one is slow
    thread = threading.Thread(target=tick)
    thread.start()
    took = []
    for _ in range(n):
        tic = time.perf_counter()
        run()
        took.append((time.perf_counter() - tic) * 1000.0)
    stop.set()
    thread.join()
    return max(gaps), statistics.median(took)


def child(job):
    import numpy as np
    from followdrone import app, hailo
    from followdrone.config import load_config
    from followdrone.detector import make_detector
    from followdrone.camera import Intrinsics
    from followdrone.reid import Worker
    camera = pretend() if args.pretend else None
    cfg = load_config(args.config, {"log": {"dir": job["folder"], "csv": True, "video": False}})
    cfg.mavlink.live = False
    if cfg.detector.type != "hailo_yolo":
        sys.exit(f"{args.config} does not run YOLO on the chip")
    if args.no_priority:
        hailo.ReidEncoder.PRIORITY = None
    rng = np.random.default_rng(0)
    crop = rng.integers(0, 256, (150, 60, 3), np.uint8)     # the chip takes as long for any picture

    if job["what"] == "lock":
        detector = make_detector(cfg.detector, Intrinsics.from_config(cfg.camera), cfg.hailo.timeout_ms)
        image = np.zeros(detector.net.input_shape, np.uint8)
        print("RESULT " + json.dumps({"YOLO": silence(lambda: detector.net.run(image)), **{
            pathlib.Path(m).stem: silence(lambda: encoder.encode(crop))
            for m in args.models for encoder in [hailo.ReidEncoder(m, cfg.hailo.timeout_ms)]}}))
        return

    worker, due, skipped = None, [0.0], [0]
    if job["rate"]:
        encoder = hailo.ReidEncoder(job["model"], cfg.hailo.timeout_ms)
        encoder.encode(crop)
        worker = Worker(encoder.encode)

    def hand_over(*_):
        """After the command, when the chip has nothing to do until the next picture."""
        if worker is None:
            return
        worker.answer()
        now = time.monotonic()
        if now >= due[0] - 0.005:
            due[0] = max(due[0] + 1.0 / job["rate"], now)
            if worker.ready():
                worker.ask(crop.copy(), None)
            else:
                skipped[0] += 1
    claim = None if args.pretend else app.claim_camera()
    try:
        stats = app.run(cfg, connect=False, display=False, max_frames=round(args.seconds * cfg.camera.fps),
                        on_frame=hand_over, source=camera)
    finally:
        if claim is not None:
            claim.close()
        if worker is not None:
            worker.close()
    print(stats.summary())
    print("RESULT " + json.dumps({
        "reid_ms": list(worker.ms) if worker else [], "failed": worker.failed if worker else 0,
        "error": worker.last_error if worker else "", "skipped": skipped[0], "chip_missed": stats.chip_missed,
        "dropped": stats.dropped}))


if args.child:
    child(json.loads(args.child))
    sys.exit(0)


def start(**job):
    """One run in its own process: its result and the rows of its log, or None."""
    with tempfile.TemporaryDirectory() as folder:
        flags = ["--config", args.config, "--seconds", str(args.seconds)]
        flags += ["--pretend"] * args.pretend + ["--no-priority"] * args.no_priority
        r = subprocess.run([sys.executable, __file__, *args.models, *flags, "--child", json.dumps(dict(job, folder=folder))],
                           capture_output=True, text=True, cwd=ROOT)
        result = [line for line in r.stdout.splitlines() if line.startswith("RESULT ")]
        if r.returncode or not result:
            print("  this run failed. The end of it:")
            for line in (r.stdout + r.stderr).strip().splitlines()[-6:]:
                print("    " + line)
            return None
        rows = []
        for path in pathlib.Path(folder).glob("run_*.csv"):
            with path.open() as f:
                rows = list(csv.DictReader(f))
        return json.loads(result[0][7:]), rows[30:]              # without the first second


def spread(ms):
    """Median, 95 %, 99 % and longest."""
    if not ms:
        return f"{'-':>6}" * 4
    s = sorted(ms)
    return "".join(f"{s[min(int(q * len(s)), len(s) - 1)]:6.1f}" for q in (0.5, 0.95, 0.99, 1.0))


def measure(label, rate, model=""):
    done = start(what="loop", rate=rate, model=model)
    if done is None:
        return
    extra, rows = done
    t = [float(r["t"]) for r in rows]
    if len(t) < 2:
        print(f"{label:<34} the run was too short")
        return
    gaps = [b - a for a, b in zip(t, t[1:])]
    usual = statistics.median(gaps)
    print(f"{label:<34}{spread([float(r['detect_ms']) for r in rows])}  |"
          f"{spread([float(r['poll_ms']) + float(r['steer_ms']) for r in rows])}  |{spread(extra['reid_ms'])}  |"
          f"{len(gaps) / (t[-1] - t[0]):6.2f}{sum(g > 1.5 * usual for g in gaps):5d}", flush=True)
    notes = [f"{extra[k]} {text}" for k, text in (
        ("failed", f"re-ID crops failed ({extra['error']})"), ("skipped", "crops not handed over, the last was still running"),
        ("chip_missed", "pictures without an answer from YOLO"), ("dropped", "times the camera had no picture")) if extra[k]]
    for note in notes:
        print("    " + note)


print("Props off. Nothing here talks to the flight controller." + (" PRETENDING: these times mean nothing." if args.pretend else ""))
lock = start(what="lock")
if lock is not None:
    for name, (gap, run) in lock[0].items():
        print(f"  {name}: one run {run:.1f} ms, longest silence of another thread {gap:.1f} ms")
print(f"\n{'all in ms: middle, 95 %, 99 %, max':<34}{'YOLO':^24}  |{'other work':^24}  |{'re-ID':^24}  |{'pict/s':>6}{'late':>5}")
measure("YOLO alone", 0)
for m in args.models:
    for rate in (float(r) for r in args.rates.split(",")):
        measure(f"{pathlib.Path(m).stem[:22]} {rate:g}/s", rate, m)
measure("YOLO alone, again", 0)
