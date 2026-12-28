"""The whole Pi bench test in one command: camera, AI HAT, person detection, speed, distance, camera failure.

    python3 scripts/pi_bench.py                  # everything, about 10 minutes, with prompts
    python3 scripts/pi_bench.py --unattended     # only the parts that need nobody in the picture
    python3 scripts/pi_bench.py --only walk,distance

It needs the Pi, the camera and the AI HAT+ 2, and no flight controller. It never connects to one, so
nothing can move. Each run of the follow code gets its own process, as it will on the drone. The report
is printed and saved with the logs, and the walk is recorded and can be watched live in a browser.
"""
import argparse
import csv
import json
import pathlib
import re
import shutil
import statistics
import subprocess
import sys
import threading
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

STEPS = ["system", "camera", "chip", "models", "speed", "stop", "walk", "distance"]
NEEDS_PEOPLE = {"walk", "distance"}
DISTANCES_M = (4, 6, 8)

p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
p.add_argument("--medium", default="config/pi5_yolo.yaml", help="settings with YOLOv8m")
p.add_argument("--small", default="config/pi5_yolo_small.yaml", help="settings with YOLOv8s")
p.add_argument("--only", help="comma-separated steps: " + ", ".join(STEPS))
p.add_argument("--unattended", action="store_true", help="skip the steps that need a person in the picture")
p.add_argument("--port", type=int, default=8080, help="port of the live view during the walk")
p.add_argument("--child", help=argparse.SUPPRESS)
args = p.parse_args()


def child(job):
    """One run of the follow code with nothing connected, in its own process."""
    import cv2
    from followdrone.app import run
    from followdrone.camera import open_source
    from followdrone.config import load_config
    cfg = load_config(job["config"], job.get("overrides"))
    cfg.mavlink.live = False
    if "photo" in job:
        source = open_source(cfg.camera)
        frame = None
        for _ in range(30):                              # let the exposure settle
            got, _t = source.read()
            frame = got if got is not None else frame
        source.release()
        if frame is None:
            sys.exit("the camera gave no picture")
        cv2.imwrite(job["photo"], frame)
        return
    view = None
    if job.get("port"):
        from followdrone.stream import LiveView
        view = LiveView(job["port"], fps=cfg.camera.fps)
        cfg.camera.view_size = cfg.camera.view_size or cfg.camera.sensor_size
    source = open_source(cfg.camera)
    stopped = []
    if job.get("stop_after_s"):
        def stop():
            stopped.append(time.monotonic())
            source.cam.capture_request_ = lambda: (False, None)      # as if the ribbon came loose
        threading.Timer(job["stop_after_s"], stop).start()
    try:
        stats = run(cfg, connect=False, display=False, max_frames=job["frames"], source=source, live_view=view)
        if stopped:
            print(f"ENDED_AFTER {time.monotonic() - stopped[0]:.2f}")
        print(stats.summary())
    finally:
        if view is not None:
            view.close()


if args.child:
    child(json.loads(args.child))
    sys.exit(0)

steps = args.only.split(",") if args.only else [s for s in STEPS if not (args.unattended and s in NEEDS_PEOPLE)]
if set(steps) - set(STEPS):
    p.error("unknown step: " + ", ".join(sorted(set(steps) - set(STEPS))))
OUT = ROOT / "logs" / time.strftime("bench_%Y%m%d_%H%M%S")
OUT.mkdir(parents=True)
report, verdicts = [], []


def say(text=""):
    print(text, flush=True)
    report.append(text)


def verdict(ok, what):
    """ok is True, False, or None for a step that could not be done."""
    mark = {True: "PASS", False: "FAIL", None: "SKIP"}[ok]
    verdicts.append((mark, what))
    say(f"  {mark}  {what}")


def shell(command, timeout=120):
    """Output of a command, or None when it is missing, fails or hangs."""
    try:
        r = subprocess.run(command, capture_output=True, text=True, timeout=timeout, cwd=ROOT)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return r.stdout + r.stderr if r.returncode == 0 else None


def follow(name, config, frames, overrides=None, timeout=240, **job):
    """Run the follow code. Returns its output and the rows of its log."""
    folder = OUT / name
    overrides = dict(overrides or {})
    overrides["log"] = {"dir": str(folder), "csv": True, "video": bool(job.pop("video", False))}
    job.update(config=config, frames=frames, overrides=overrides)
    try:
        r = subprocess.run([sys.executable, __file__, "--child", json.dumps(job)], capture_output=True, text=True,
                           timeout=timeout, cwd=ROOT)
        text, code = r.stdout + r.stderr, r.returncode
    except subprocess.TimeoutExpired:
        text, code = f"did not finish in {timeout} s", 1
    (OUT / f"{name}.txt").write_text(text)
    rows = []
    for path in folder.glob("run_*.csv"):
        with path.open() as f:
            rows = list(csv.DictReader(f))
    if code:
        say(f"  {name} stopped with an error. The end of it:")
        for line in text.strip().splitlines()[-6:]:
            say("    " + line)
    for line in text.splitlines():
        if "WARNING" in line:
            say("  " + line)
    whole = code == 0 and len(rows) >= frames            # frames is 0 for the run that is meant to end early
    if code == 0 and not whole:
        say(f"  {name}: only {len(rows)} of {frames} pictures, so the camera stopped part-way")
    return text, rows, whole


def numbers(rows, column):
    return [float(r[column]) for r in rows if r.get(column)]


def median(values):
    return statistics.median(values) if values else None


def show(value, unit="", places=1):
    return "none" if value is None else f"{value:.{places}f}{unit}"


def frame_rate(rows):
    t = numbers(rows, "t")
    return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else None


def timing(rows):
    """Frame rate, work per picture and age of the picture, leaving out the first second."""
    rows = rows[30:]
    return frame_rate(rows), median(numbers(rows, "work_ms")), median(numbers(rows, "age_ms"))


def pause(text):
    input(f"\n>>> {text} Then press Enter. ")


def step_system():
    commit = shell(["git", "log", "-1", "--format=%h %s"])
    say(f"  code: {(commit or 'unknown').strip()}")
    for line in (shell(["grep", "-E", "^(dtoverlay|dtparam|camera_auto_detect)", "/boot/firmware/config.txt"]) or "").splitlines():
        say(f"  config.txt: {line}")
    link = shell(["sudo", "-n", "lspci", "-vv"])
    lines = re.findall(r"LnkSta:.*", link or "")
    for line in lines or ["not readable; run: sudo lspci -vv | grep LnkSta"]:
        say(f"  PCIe link: {line}")
    power = shell(["vcgencmd", "get_throttled"])
    if power is None:
        verdict(None, "power supply: vcgencmd is not here")
    else:
        verdict(power.strip().endswith("=0x0"), f"no low voltage or overheating since start-up ({power.strip()})")


def step_camera():
    _, rows, ok = follow("camera", args.medium, 150, {"detector": {"type": "aruco"}})
    rate = frame_rate(rows[30:])
    verdict(bool(ok and rate and rate >= 28), f"camera alone gives {show(rate)} pictures a second (28 or more)")


def step_chip():
    if shutil.which("hailortcli") is None:
        verdict(None, "chip: hailortcli is not here")
        return
    from followdrone.config import load_config
    for name in (args.medium, args.small):
        model = load_config(name).detector.yolo.model
        if not (ROOT / model).exists():
            verdict(None, f"{model} is not here")
            continue
        text = shell(["hailortcli", "benchmark", str(ROOT / model)], timeout=180)
        lines = [line.strip() for line in (text or "").splitlines() if re.search(r"FPS|Latency|latency", line)]
        verdict(bool(lines), f"benchmark of {pathlib.Path(model).name}: " + ("; ".join(lines) or "gave no result"))
        # the benchmark counts several pictures on their way at once; this times one from start to end
        text = shell(["hailortcli", "run2", "--measure-overall-latency", "set-net", str(ROOT / model)], timeout=60)
        for line in (text or "").splitlines():
            if "latency" in line.lower():
                say(f"  one picture at a time: {line.strip()}")


def step_models():
    if not args.unattended:
        pause("Stand about 4 m in front of the camera, whole body in view, for one photo.")
    photo = OUT / "photo.jpg"
    job = {"config": args.medium, "photo": str(photo)}
    subprocess.run([sys.executable, __file__, "--child", json.dumps(job)], cwd=ROOT)
    if not photo.exists():
        verdict(False, "the camera gave no photo")
        return
    from followdrone.config import load_config
    for name in (args.medium, args.small):
        cfg = load_config(name)
        if cfg.detector.type != "hailo_yolo" or not (ROOT / cfg.detector.yolo.model).exists():
            verdict(None, f"{name}: no Hailo model to check")
            continue
        text = shell([sys.executable, "scripts/check_hailo.py", "--config", name, "--image", str(photo)], timeout=180) or ""
        for line in text.splitlines():
            if "ms per frame" in line or "score" in line or "FAILED" in line:
                say("  " + line.strip())
        found = re.search(r"([\d.]+) ms per frame; found (\d+) people", text)
        if args.unattended:
            verdict(bool(found), f"{pathlib.Path(name).name} runs on the chip")
        else:
            verdict(bool(found and int(found.group(2)) > 0), f"{pathlib.Path(name).name} finds a person in the photo")


def step_speed():
    runs = [("speed_medium", args.medium, {}, "YOLOv8m"),
            ("speed_small_8bit", args.small, {}, "YOLOv8s, 8-bit camera mode"),
            ("speed_small_auto", args.small, {"camera": {"sensor_bit_depth": 0}}, "YOLOv8s, automatic camera mode")]
    for name, config, overrides, label in runs:
        _, rows, ok = follow(name, config, 330, overrides)
        rate, work, age = timing(rows)
        verdict(bool(ok and rate and rate >= 25),
                f"{label}: {show(rate)} pictures a second (25 or more), {show(work, ' ms')} work, {show(age, ' ms')} old")
        if ok and not (age and 0 < age < 500):
            verdict(False, f"{label}: picture age should be between 0 and 500 ms, so the lean correction would be off")


def step_stop():
    from followdrone.config import load_config
    if load_config(args.medium).camera.source != "picamera2":
        verdict(None, "camera failure: only on the Pi camera")
        return
    text, _, ok = follow("stop", args.medium, 0, {"detector": {"type": "aruco"}}, timeout=40, stop_after_s=5.0)
    ended = re.search(r"ENDED_AFTER ([\d.]+)", text)
    took = float(ended.group(1)) if ended else None
    verdict(bool(ok and took and took < 2.0 and "no picture from the camera" in text),
            f"camera went quiet: the program said so and ended after {show(took, ' s')} (under 2)")


def step_walk():
    say(f"  Live view: http://dronepi.local:{args.port} (it opens a few seconds after you press Enter)")
    pause("Stand about 6 m away, whole body in view. For 40 s walk slowly left, then right. "
          "Halfway, a second person walks between you and the camera.")
    _, rows, ok = follow("walk", args.medium, 1200, video=True, port=args.port)
    locked = [r for r in rows if r["target_id"]]
    share = 100.0 * len(locked) / max(len(rows), 1)
    turning = [r for r in rows if r["azimuth_deg"] and abs(float(r["azimuth_deg"])) > 5 and float(r["yaw_rate"])]
    right = sum(float(r["azimuth_deg"]) * float(r["yaw_rate"]) > 0 for r in turning)
    verdict(bool(ok and share >= 90), f"locked on for {share:.0f} % of the walk (90 or more)")
    verdict(right >= 0.95 * len(turning) if turning else None,
            f"turned towards the person in {right} of {len(turning)} pictures off centre (95 % or more)")
    say(f"  target numbers used: {len({r['target_id'] for r in locked})} (1 is best; more means it lost the person or "
        "switched: check the video)")
    verdict(bool(rows) and not any(int(r["sent"]) for r in rows), "no command was sent")


def step_distance():
    height = input("\n>>> Height of the person who will stand at the marks, in metres (for example 1.80): ").strip()
    say(f"  person's height: {height} m; the code assumes 1.70 m")
    for d in DISTANCES_M:
        pause(f"Stand still {d} m from the camera by tape, whole body in view.")
        _, rows, _ = follow(f"distance_{d}m", args.medium, 120)
        say(f"  {d} m by tape: {show(median(numbers(rows, 'range_m')), ' m', 2)} by the code")
    say("  No pass mark: the code assumes a 1.70 m person, so a taller one reads nearer (tape distance x 1.70 / height). "
        "Leave the calibrated lens numbers (fx, fy) alone.")


for step in steps:
    say(f"\n{STEPS.index(step) + 1}. {step.upper()}")
    try:
        globals()[f"step_{step}"]()
    except (KeyboardInterrupt, EOFError):
        say("  stopped by the user")
        break
    except Exception as e:                               # report it and carry on with the next step
        verdict(False, f"{step}: {type(e).__name__}: {e}")

say("\nSUMMARY")
for mark, what in verdicts:
    say(f"  {mark}  {what}")
say("  Not covered: the flight controller link, so height and battery voltage arriving are still untested.")
(OUT / "report.txt").write_text("\n".join(report) + "\n")
print(f"\nSaved in {OUT}")
sys.exit(any(mark == "FAIL" for mark, _ in verdicts))
