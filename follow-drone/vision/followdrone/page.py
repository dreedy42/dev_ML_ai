"""The live page as a program of its own, started at power-on (scripts/live_page.sh).

    python -m followdrone.page --config config/pi5_backyard_follow.yaml --allow 192.168.1.0/24

It shows what the follow program leaves in shared memory (shelf.py; the follow program needs --share for that).
While no follow program has the camera, and somebody is watching, it looks through the camera itself: a second
process (look) shows the bare picture, and the follow program ends that one when it wants the camera.
With nobody watching, the camera is left alone.
Corrections and notes (say.py) go the other way through the same shared memory, from devices that have the code.
"""
from __future__ import annotations

import argparse
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

from .camera import Intrinsics, open_source
from .config import load_config
from .controller import Command
from .say import Code
from .shelf import FPS, CameraClaim, Shelf
from .stream import LiveView
from .telemetry import live_state

LINGER_S = 10.0                 # keep looking this long after the last viewer left: a reload should not restart the camera
AGAIN_S = 3.0                   # from one look ending to trying the next


def look(cfg) -> int:
    """Show the bare camera picture until nobody watches, or the follow program wants the camera."""
    def end(*_):
        raise SystemExit(0)
    signal.signal(signal.SIGTERM, end)
    if not CameraClaim().borrow():
        return 0
    shelf = Shelf()
    cfg.camera.fps, cfg.camera.view_size = min(cfg.camera.fps, FPS), None
    source = open_source(cfg.camera)
    nobody = SimpleNamespace(mode="DRY-RUN", state="WAITING", reason="", bearing=None, ground_range_m=None)
    try:
        t_frame = time.monotonic()
        while shelf.watched(LINGER_S) and time.monotonic() - t_frame < cfg.camera.start_timeout_s:
            frame, t = source.read()
            if frame is None:
                continue
            t_frame = time.monotonic()
            h, w = frame.shape[:2]
            if shelf.due():
                age = (t_frame - t) * 1000.0 if getattr(source, "live", False) else None
                shelf.put(frame, live_state(frame, Intrinsics.from_config(cfg.camera, w, h), [], [], None, Command(), nobody,
                                            nobody, "", nobody, None, False, 0.0, 0.0, age, cfg, {}))
            if not getattr(source, "live", False):
                time.sleep(1.0 / FPS)
    finally:
        source.release()
    return 0


def serve(view: LiveView, config: str, looking: bool = True, shelf: Shelf = None):
    """Hand every new picture to the viewers, until interrupted."""
    shelf, claim = shelf or Shelf(), CameraClaim()
    child, t_child = None, -1e9
    last = int(shelf.newest[0])
    try:
        while True:
            if child is not None and child.poll() is not None:
                child, t_child = None, time.monotonic()
            if not view.viewers:
                time.sleep(0.1)
                continue
            shelf.ask()
            new = shelf.get(last)
            if new is not None:
                last = new[0]
                view.show(new[1], new[2])
            elif looking and child is None and time.monotonic() - t_child > AGAIN_S and claim.free():
                child = subprocess.Popen([sys.executable, "-m", "followdrone.page", "--look", "--config", config])
            time.sleep(0.01)
    finally:
        if child is not None:
            child.terminate()
            try:
                child.wait(2.0)
            except subprocess.TimeoutExpired:
                child.kill()


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="The live page, beside the follow program.")
    p.add_argument("--config", required=True, help="settings file, for the camera")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--allow", metavar="NETWORK", action="append", help="only show it to this network, e.g. 192.168.1.0/24 "
                   "(default: any private address)")
    p.add_argument("--look", action="store_true", help=argparse.SUPPRESS)       # the second process
    args = p.parse_args(argv)
    if args.look:
        return look(load_config(args.config))

    def end(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, end)
    try:
        code = Code.kept()
    except OSError as e:
        print(f"no place to keep the code ({e}), so the page takes no corrections", flush=True)
        code = None
    shelf = Shelf()
    view = LiveView(args.port, fps=FPS, allow=args.allow, code=code, say=shelf.say)
    print(f"live page on port {view.port}", flush=True)
    try:
        serve(view, args.config, shelf=shelf)
    except KeyboardInterrupt:
        pass
    finally:
        view.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
