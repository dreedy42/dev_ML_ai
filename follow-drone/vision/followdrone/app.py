"""The follow loop: camera -> detector -> tracker -> controller -> flight controller.

Run it with:  python -m followdrone.app --help
"""
from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import cv2

from .camera import Intrinsics, open_source
from .config import Config, load_config
from .controller import Command, FollowController
from .detector import make_detector
from .mavlink_io import open_vehicle
from .telemetry import RunLog, draw_overlay
from .tracker import Tracker


@dataclass
class RunStats:
    frames: int = 0
    detected: int = 0
    tracked: int = 0
    sent: int = 0
    mean_loop_ms: float = 0.0

    def summary(self) -> str:
        n = max(self.frames, 1)
        return (f"{self.frames} frames, detected {100 * self.detected / n:.0f}%, "
                f"tracked {100 * self.tracked / n:.0f}%, {self.sent} commands sent, "
                f"{self.mean_loop_ms:.1f} ms per frame")


def run(cfg: Config, connect: bool = False, display: bool = True, max_frames: int = 0,
        on_frame=None) -> RunStats:
    """Run the loop until the source ends, max_frames is reached or the user presses q.

    on_frame, if given, is called with (source, detection, track, command) every frame;
    the tests use it to compare against the synthetic scene's ground truth.
    """
    source = open_source(cfg.camera)
    intr = Intrinsics.from_fov(cfg.camera.width, cfg.camera.height, cfg.camera.hfov_deg)
    detector = make_detector(cfg.detector, intr)
    tracker = Tracker(cfg.tracker)
    controller = FollowController(cfg.follow)
    vehicle = open_vehicle(cfg.mavlink, connect)
    log = RunLog(cfg.log.dir, cfg.log.csv)
    writer = None
    stats = RunStats()
    t_prev = None
    loop_total = 0.0
    fps = 0.0

    try:
        while True:
            tic = time.perf_counter()
            frame, t = source.read()
            if frame is None:
                break
            h, w = frame.shape[:2]
            dt = 0.0 if t_prev is None else max(t - t_prev, 1e-3)
            t_prev = t

            det = detector.detect(frame)
            track = tracker.update(det, t)
            cmd = controller.step(track, w, h, dt)

            vehicle.poll()
            sent = vehicle.send(cmd)

            loop_ms = (time.perf_counter() - tic) * 1000.0
            loop_total += loop_ms
            fps = 0.9 * fps + 0.1 * (1000.0 / max(loop_ms, 0.01)) if fps else 1000.0 / max(loop_ms, 0.01)
            stats.frames += 1
            stats.detected += det is not None
            stats.tracked += track is not None
            stats.sent += bool(sent)
            log.write(t, det, track, cmd, sent, vehicle.mode, loop_ms)
            if on_frame is not None:
                on_frame(source, det, track, cmd)

            if display or cfg.log.video:
                view = draw_overlay(frame, det, track, cmd, fps, vehicle.mode, sent)
                if cfg.log.video:
                    if writer is None and log.path is not None:
                        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                        writer = cv2.VideoWriter(str(log.path.with_suffix(".mp4")), fourcc,
                                                 cfg.camera.fps, (w, h))
                    if writer is not None:
                        writer.write(view)
                if display:
                    cv2.imshow("follow drone", view)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                        break
            if max_frames and stats.frames >= max_frames:
                break
    finally:
        vehicle.close()
        source.release()
        log.close()
        if writer is not None:
            writer.release()
        if display:
            cv2.destroyAllWindows()

    stats.mean_loop_ms = loop_total / max(stats.frames, 1)
    return stats


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Follow a target seen by the camera.")
    p.add_argument("--config", default="config/default.yaml", help="settings file")
    p.add_argument("--source", choices=["webcam", "file", "synthetic", "gstreamer"], help="camera source")
    p.add_argument("--path", help="video file for --source file")
    p.add_argument("--detector", choices=["aruco", "color", "person"], help="what to look for")
    p.add_argument("--mavlink", metavar="URL", help="connect to a flight controller or SITL, "
                   "e.g. udp:127.0.0.1:14550 or COM7")
    p.add_argument("--live", action="store_true", help="really send velocity commands "
                   "(only while the vehicle is in GUIDED mode)")
    p.add_argument("--no-display", action="store_true", help="run without a window")
    p.add_argument("--record", action="store_true", help="save the overlay video next to the log")
    p.add_argument("--max-frames", type=int, default=0, help="stop after this many frames")
    args = p.parse_args(argv)

    overrides = {"camera": {}, "detector": {}, "mavlink": {}, "log": {}}
    if args.source:
        overrides["camera"]["source"] = args.source
    if args.path:
        overrides["camera"]["path"] = args.path
    if args.detector:
        overrides["detector"]["type"] = args.detector
    if args.mavlink:
        overrides["mavlink"]["url"] = args.mavlink
    if args.live:
        overrides["mavlink"]["live"] = True
    if args.record:
        overrides["log"]["video"] = True
    config_path = args.config
    if config_path == p.get_default("config") and not Path(config_path).exists():
        config_path = None                      # run from another folder: fall back to the defaults
    cfg = load_config(config_path, overrides)

    if cfg.mavlink.live and not args.mavlink:
        print("--live needs --mavlink URL", file=sys.stderr)
        return 2
    if cfg.mavlink.live:
        print("LIVE: velocity commands will be sent whenever the vehicle is in GUIDED mode.")

    stats = run(cfg, connect=bool(args.mavlink), display=not args.no_display, max_frames=args.max_frames)
    print(stats.summary())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
