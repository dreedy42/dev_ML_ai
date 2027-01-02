"""The follow loop: camera -> detector -> tracker -> target lock -> controller -> flight controller.

Run it with:  python -m followdrone.app --help
"""
from __future__ import annotations

import argparse
import signal
import socket
import sys
import time
from dataclasses import dataclass
from functools import partial
from pathlib import Path

import cv2

from . import blackbox
from .appearance import make_appearance
from .behaviour import FOLLOW, HOLD, IDLE, Behaviour, VehicleState
from .blackbox import mark
from .camera import Intrinsics, open_source
from .config import Config, load_config
from .controller import Command, FollowController
from .detector import make_detector
from .geometry import GroundPlaces, pixel_after_turn, pixel_bearing, wrap
from .hailo import ChipError
from .height import HeightCheck
from .judge import make_judge
from .mavlink_io import open_vehicle
from .obstacles import Guard, make_depth
from .people import People
from .reid import make_reid
from .selector import TargetSelector
from .telemetry import RunLog, draw_overlay, live_state
from .tracker import MultiTracker


@dataclass
class RunStats:
    frames: int = 0
    detected: int = 0
    tracked: int = 0
    following: int = 0
    sent: int = 0
    dropped: int = 0             # times a live camera had no picture ready
    chip_missed: int = 0         # pictures the AI HAT gave no answer for
    mean_loop_ms: float = 0.0    # one time round the loop, waiting for the camera included
    mean_work_ms: float = 0.0    # the part after the picture has arrived: the detector and everything else
    mean_age_ms: float = 0.0     # from the picture being taken to its command; 0 when the source has no real clock

    def summary(self) -> str:
        n = max(self.frames, 1)
        return (f"{self.frames} frames, detected {100 * self.detected / n:.0f}%, "
                f"target locked {100 * self.tracked / n:.0f}%, following {100 * self.following / n:.0f}%, "
                f"{self.sent} commands sent, {self.mean_loop_ms:.1f} ms per frame "
                f"({self.mean_work_ms:.1f} ms of it work)"
                + (f", commands {self.mean_age_ms:.0f} ms behind the picture" if self.mean_age_ms else "")
                + (f", camera missed {self.dropped} pictures" if self.dropped else "")
                + (f", AI HAT missed {self.chip_missed} pictures" if self.chip_missed else ""))


def warn(text: str):
    """Print a warning. A terminal that has gone away must not end a flight."""
    try:
        print(f"WARNING: {text}", file=sys.stderr, flush=True)
    except (OSError, ValueError):
        pass


def claim_camera():
    """Get the camera back from the live page, if that is looking through it. Takes 3 s at the very most."""
    try:
        from .shelf import CameraClaim, folder
        if not folder().is_dir():
            return None                         # the live page is not installed
        claim = CameraClaim()
        if not claim.take():
            warn("another program still has the camera, trying anyway")
        return claim
    except Exception as e:
        warn(f"could not ask the live page for the camera ({e}), trying anyway")
        return None


def open_reid(cfg: Config):
    """The re-ID network, or None. One that will not load is no reason not to fly: the colour check is still there."""
    try:
        return make_reid(cfg.selector, cfg.hailo)
    except ValueError:                          # a mistake in the settings
        raise
    except Exception as e:
        warn(f"re-ID did not start ({type(e).__name__}: {e}), going on with the colour check alone")
        return None


def run(cfg: Config, connect: bool = False, display: bool = True, max_frames: int = 0,
        on_frame=None, source=None, vehicle=None, live_view=None, shelf=None) -> RunStats:
    """Run the loop until the source ends, max_frames is reached or the user presses q.

    on_frame, if given, is called with (source, detection, track, command) every frame;
    the tests use it to compare against the synthetic scene's ground truth.
    source and vehicle can be given directly; the simulation does that.
    live_view, if given, is a stream.LiveView that shows the run in a browser.
    shelf, if given, is a shelf.Shelf where pictures are left for the live page, a program of its own.
    """
    source = source or open_source(cfg.camera)
    intr = Intrinsics.from_config(cfg.camera)
    detector = make_detector(cfg.detector, intr, cfg.hailo.timeout_ms)
    tracker = MultiTracker(cfg.tracker)
    judge = make_judge(cfg.selector.judge, cfg.hailo)        # None unless a VLM settles look-alike ties
    reid = open_reid(cfg)
    selector = TargetSelector(cfg.selector, make_appearance(cfg.selector.appearance, cfg.hailo), resolve=judge, reid=reid)
    controller = FollowController(cfg.follow, cfg.camera)
    behaviour = Behaviour(cfg.behaviour)
    guard = None
    if cfg.obstacles.enabled:
        guard = Guard(cfg.obstacles, intr, cfg.camera.width, cfg.camera.height, cfg.camera.tilt_down_deg,
                      make_depth(cfg.obstacles, cfg.hailo))
    height = HeightCheck(cfg.height, cfg.camera.tilt_down_deg, cfg.follow.person_height_m, warn)
    places = GroundPlaces()
    numbering = live_view is not None or display or cfg.log.video
    people = People() if numbering or shelf is not None else None       # numbers for people to read
    vehicle = vehicle or open_vehicle(cfg.mavlink, connect)
    log = RunLog(cfg.log.dir, cfg.log.csv)
    writer = None
    stats = RunStats()
    t_prev = None
    lean_prev = None                        # how the drone was leaning in the last picture
    loop_total = work_total = age_total = 0.0
    fps = 0.0
    live = getattr(source, "live", False)   # a live camera can miss a picture; a file just ends
    t_last_frame = t_last_dets = time.monotonic()
    done_prev = None                        # when the last command went out
    guard_size = (cfg.camera.width, cfg.camera.height)

    try:
        while True:
            tic = time.perf_counter()
            mark(blackbox.CAMERA)                  # for the flight logger, here and below: where the loop is now

            # 1. Get a picture. A file or a test scene that runs out ends the run. A live camera
            #    that misses a picture is given dropout_s to come back, with the drone told to
            #    hold still meanwhile, because one bad read should not end a flight.
            streaming = live_view is not None and live_view.wants_frame()
            source.want_view = streaming           # a camera that has a bigger picture to show copies it only then
            frame, t = source.read()
            if frame is None:
                patience = cfg.camera.dropout_s if stats.frames else cfg.camera.start_timeout_s
                if not live or time.monotonic() - t_last_frame > patience:
                    if live:
                        warn(f"no picture from the camera for {patience:.0f} s, stopping")
                    break
                stats.dropped += 1
                vehicle.poll()
                vehicle.send(Command())
                controller.held()
                time.sleep(0.005)
                continue
            t_last_frame = time.monotonic()
            got = time.perf_counter()
            h, w = frame.shape[:2]
            if (w, h) != (cfg.camera.width, cfg.camera.height):
                intr = Intrinsics.from_config(cfg.camera, w, h)      # the camera chose another size
                detector.intr = intr                         # it works out distances with it
                if guard is not None and (w, h) != guard_size:
                    guard.resized(intr, w, h)
                    guard_size = (w, h)
            dt = 0.0 if t_prev is None else max(t - t_prev, 1e-3)

            # 2. Read what the flight controller has sent since the last picture: mode, lean,
            #    height, speed, battery. A fresh switch into GUIDED starts a new lock.
            mark(blackbox.LINK)
            vehicle.poll()
            polled = time.perf_counter()
            state = VehicleState.of(vehicle)
            if behaviour.entered_guided(state) and cfg.behaviour.relock_on_guided:
                selector.release()                 # each time the pilot hands over, pick the target afresh
                if people is not None:
                    people.followed = None         # the next target may be somebody else: keep both numbers
                if judge is not None:
                    judge.reset()
                controller.reset()
                behaviour.reset()
                height.reset()

            elif selector.gave_up and not selector.waits(t) and (state.mode == "DRY-RUN"
                                       or state.mode not in ("GUIDED", "SIM", "DRY-RUN") and cfg.behaviour.relock_on_guided):
                # In flight, a lost target stays lost until the pilot hands over again. On the bench there
                # is no pilot to do that, and the run would never lock on to anybody again.
                selector.release()
                behaviour.reset()

            # 3. The pipeline, one stage after another:
            mark(blackbox.FIND)
            try:
                dets = detector.detect_all(frame)          # everything that looks like a target
            except ChipError as e:
                # treated like a missed picture: hold still, try the next one, give up after a while
                vehicle.send(Command())
                controller.held()
                if getattr(source, "view", None) is not None:
                    source.view.drop()                     # nobody will show it, and the camera needs it back
                if not stats.chip_missed:
                    warn(f"the AI HAT did not answer ({e}), holding still")
                stats.chip_missed += 1
                patience = cfg.camera.dropout_s if stats.frames else cfg.camera.start_timeout_s
                if time.monotonic() - t_last_dets > patience:
                    warn(f"no answer from the AI HAT for {patience:.0f} s, stopping")
                    break
                continue
            mark(blackbox.STEER)
            t_last_dets = time.monotonic()
            seen = time.perf_counter()
            if guard is not None:
                guard.start(frame)                     # the chip is free until the next picture
            t_prev = t
            # the lean when this picture was taken, not the lean now: the picture is already old
            lean = vehicle.attitude_at(t) if hasattr(vehicle, "attitude_at") else vehicle.attitude
            age_s = vehicle.picture_age(t) if hasattr(vehicle, "picture_age") else 0.0
            moved = None
            if lean_prev is not None and lean != lean_prev:
                moved = partial(pixel_after_turn, intr=intr, tilt_down_deg=cfg.camera.tilt_down_deg,
                                before=lean_prev, after=lean)
            lean_prev = lean
            tracks = tracker.update(dets, t, moved)        # smoothed, numbered, gaps bridged
            places.fly(getattr(vehicle, "velocity", None), dt)
            metres = partial(controller.measured_m, intr=intr, frame_h=h, attitude=lean, alt_m=state.alt_m)
            place = partial(places.of, intr=intr, tilt_down_deg=cfg.camera.tilt_down_deg, att=lean, distance=metres)
            track = selector.update(tracks, frame, t, place, places.drone)      # the one target being followed, or None
            if judge is not None and selector.clear_view:
                judge.observe(frame, track, selector.status, t)   # keep a clear picture of the target
            # what the picture before showed, for planning ahead. Nothing when it only watches, or has not looked lately
            room = None if guard is None or not cfg.obstacles.act else guard.fresh_room(t)
            follow_cmd = controller.step(track, w, h, dt, lean, intr,
                                         getattr(vehicle, "velocity", None), state.alt_m,
                                         vehicle.attitude.yaw, age_s, room)  # the speeds that would follow it
            height.look(track, intr, h, lean, state.alt_m, t)
            if behaviour.state == FOLLOW and state.mode in ("GUIDED", "SIM"):
                follow_cmd = height.climb(follow_cmd, dt)          # lower than it thinks: climb back slowly
            azimuth = controller.bearing.azimuth if controller.bearing is not None else None
            maybe = expected = None
            if cfg.behaviour.search_round and hasattr(controller, "expected_azimuth"):     # where a lost target went
                expected = controller.expected_azimuth(vehicle.attitude.yaw)
            if cfg.behaviour.search_round and (k := selector.undecided(tracks)) is not None:       # turn to face them
                b = pixel_bearing(k.cx, k.cy, intr, cfg.camera.tilt_down_deg, lean)
                maybe = k.id, wrap(b.azimuth + lean.yaw - vehicle.attitude.yaw), selector.still_there(k, t, place)
            cmd = behaviour.step(follow_cmd, track is not None, selector.gave_up, azimuth,
                                 state, t, dt, controller.nearest_m, selector.waits(t), maybe,
                                 vehicle.attitude.yaw, expected)     # follow, search or hold, inside the limits
            if behaviour.state == HOLD:
                controller.held()                          # the drone was told to stop, not to follow
            want = behaviour.limit(follow_cmd, state)      # what following would ask for, in any flight mode
            if guard is not None:                          # last: not into a wall or a tree, whatever asked for it
                guard.update(t, lean, state.alt_m, places.drone, vehicle.attitude.yaw,
                             None if track is None else track.box,
                             None if track is None or track.coasting else place(track),
                             height.reads_high_m)
                slower = guard.limit(cmd)
                if cfg.obstacles.act:
                    cmd = slower
                    if guard.slowing:
                        controller.slowed(cmd.vx)
            mark(blackbox.SEND)
            sent = vehicle.send(cmd)                       # goes out only when live and in GUIDED
            stalled = getattr(vehicle, "overrode", False)
            if stalled:                                    # the program had stalled, and zero speed went out instead
                cmd = Command()
                controller.held()

            # 4. Bookkeeping: statistics, the CSV log, the picture with its overlay.

            done = time.perf_counter()
            mark(blackbox.SAVE)
            # from the last command to this one, so that saving and drawing the last picture count too
            loop_ms, work_ms = (done - (done_prev or tic)) * 1000.0, (done - got) * 1000.0
            done_prev = done
            age_ms = (time.monotonic() - t) * 1000.0 if live else None
            loop_total += loop_ms
            work_total += work_ms
            age_total += age_ms or 0.0
            fps = 0.9 * fps + 0.1 * (1000.0 / max(loop_ms, 0.01)) if fps else 1000.0 / max(loop_ms, 0.01)
            stats.frames += 1
            blackbox.handled(stats.frames)
            stats.detected += bool(dets)
            stats.tracked += track is not None
            stats.following += behaviour.state == FOLLOW
            stats.sent += bool(sent)
            det = dets[0] if dets else None
            log.write(t, det, track, cmd, sent, vehicle.mode, loop_ms, behaviour.state, selector.status,
                      controller, lean, state.alt_m, len(tracks), want, state.battery_v,
                      work_ms, age_ms, (polled - got) * 1000.0, (seen - polled) * 1000.0, (done - seen) * 1000.0,
                      stalled, vehicle.take_watch_gap() * 1000.0 if hasattr(vehicle, "take_watch_gap") else None,
                      height.seen_m, selector.judged, guard, selector.why, selector.broke)
            if on_frame is not None:
                on_frame(source, det, track, cmd)

            def number_people():
                if reid is not None:                       # they last for the whole run, whatever was followed meanwhile
                    return reid.number(frame, tracks, t)
                return people.update(tracks, track, selector.status in ("locked", "coasting", "looking", "waiting"), frame, t)

            # while the pilot flies, the picture shows what following would ask for
            shown = want if behaviour.state == IDLE else cmd
            numbers = {}
            if numbering or reid is not None:
                numbers = number_people()
            if shelf is not None and shelf.due():          # somebody has the live page open
                try:
                    if not numbering and reid is None:
                        numbers = number_people()
                    shelf.put(frame, live_state(
                        frame, intr, dets, tracks, track, shown, vehicle, behaviour,
                        selector.status, controller, lean, sent, fps, work_ms, age_ms, cfg, numbers, guard, selector))
                except Exception as e:                     # watching must never end a flight
                    shelf.rest()
                    if not shelf.failed:
                        warn(f"a picture for the live page failed, trying again every few seconds: {type(e).__name__}: {e}")
                    shelf.failed = True
            if streaming:                                  # before the overlay: the browser draws its own
                bigger = getattr(source, "view", None)
                live_view.show(frame.copy() if bigger is None else bigger, live_state(
                    frame, intr, dets, tracks, track, shown, vehicle, behaviour,
                    selector.status, controller, lean, sent, fps, work_ms, age_ms, cfg, numbers, guard, selector))
            if display or cfg.log.video:
                view = draw_overlay(frame, dets, tracks, track, shown, fps, vehicle.mode, sent,
                                    behaviour.state, controller.ground_range_m, numbers)
                if cfg.log.video:
                    if writer is None and log.path is not None:
                        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                        # .avi, not .mp4: an mp4 cannot be opened at all if the power goes before it is closed
                        writer = cv2.VideoWriter(str(log.path.with_suffix(".avi")), fourcc,
                                                 cfg.camera.fps, (w, h))
                    if writer is not None:
                        writer.write(view)
                if display:
                    cv2.imshow("follow drone", view)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (ord("q"), 27):
                        break
                    if key == ord("r"):            # pick the target again
                        selector.release()
                        if people is not None:
                            people.followed = None
                        if judge is not None:
                            judge.reset()
            if max_frames and stats.frames >= max_frames:
                break
    except KeyboardInterrupt:
        print("stopped by the user")            # the finally block below still closes the log and the video
    finally:
        mark(blackbox.ENDED)
        # stopping the drone comes first, and one step that fails does not keep the others from running
        steps = [vehicle.close]
        if guard is not None:
            steps.append(guard.close)
        if judge is not None:
            steps.append(judge.close)
        if reid is not None:
            steps.append(reid.close)
        if live_view is not None:
            steps.append(live_view.let_go)      # a picture nobody took is still in the camera's memory
        steps += [source.release, log.close]
        if writer is not None:
            steps.append(writer.release)
        if display:
            steps.append(cv2.destroyAllWindows)
        if judge is not None:
            steps.append(lambda: print(judge.summary()))
        if reid is not None:
            steps.append(lambda: print(reid.summary()))
        for step in steps:
            try:
                step()
            except Exception as e:
                warn(f"while closing: {type(e).__name__}: {e}")

    n = max(stats.frames, 1)
    stats.mean_loop_ms, stats.mean_work_ms, stats.mean_age_ms = loop_total / n, work_total / n, age_total / n
    return stats


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Follow a target seen by the camera.")
    p.add_argument("--config", default="config/default.yaml", help="settings file")
    p.add_argument("--source", choices=["webcam", "file", "synthetic", "gstreamer", "picamera2"], help="camera source")
    p.add_argument("--path", help="video file for --source file")
    p.add_argument("--detector", choices=["aruco", "color", "person", "yolo"], help="what to look for")
    p.add_argument("--model", help="YOLOv8 .onnx file for --detector yolo")
    p.add_argument("--mavlink", metavar="URL", help="connect to a flight controller or SITL, "
                   "e.g. tcp:127.0.0.1:5760, udp:127.0.0.1:14550 or COM7")
    p.add_argument("--live", action="store_true", help="really send velocity commands "
                   "(only while the vehicle is in GUIDED mode)")
    p.add_argument("--no-display", action="store_true", help="run without a window")
    p.add_argument("--record", action="store_true", help="save the overlay video next to the log")
    p.add_argument("--stream", metavar="PORT", type=int, nargs="?", const=8080, help="show the picture live in a "
                   "browser on the same network (default port 8080); for the bench, not with --live")
    p.add_argument("--share", action="store_true", help="leave pictures for the live page that runs beside this "
                   "program (scripts/live_page.sh); also with --live")
    p.add_argument("--max-frames", type=int, default=0, help="stop after this many frames")
    args = p.parse_args(argv)

    overrides = {"camera": {}, "detector": {}, "mavlink": {}, "log": {}}
    if args.source:
        overrides["camera"]["source"] = args.source
    if args.path:
        overrides["camera"]["path"] = args.path
    if args.detector:
        overrides["detector"]["type"] = args.detector
    if args.model:
        overrides["detector"]["yolo"] = {"model": args.model}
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

    if cfg.mavlink.live and not args.live:
        print("mavlink.live is on in the settings file: set it to false there and use --live", file=sys.stderr)
        return 2
    if cfg.mavlink.live and not args.mavlink:
        print("--live needs --mavlink URL", file=sys.stderr)
        return 2
    if cfg.mavlink.live and args.stream is not None:
        print("--stream is for the bench: with --live use --share and scripts/live_page.sh", file=sys.stderr)
        return 2
    if cfg.mavlink.live and cfg.selector.judge == "vlm":
        print("selector.judge: vlm can stop the follow loop while it answers: set it to none with --live", file=sys.stderr)
        return 2
    if cfg.mavlink.live:
        print("LIVE: velocity commands will be sent whenever the vehicle is in GUIDED mode.")

    # a plain kill (pkill -f followdrone.app) ends the run as cleanly as Ctrl+C, so that a run left
    # in the background still finishes its video file. The same when the terminal or the SSH session goes
    # away (SIGHUP), unless nohup asked to ignore that. It can come twice, from the kernel and from the
    # shell: the second one must not interrupt the closing down. Ctrl+C still can.
    signals = [signal.SIGTERM]
    if hasattr(signal, "SIGHUP") and signal.getsignal(signal.SIGHUP) != signal.SIG_IGN:
        signals.append(signal.SIGHUP)

    def end_run(signum, _frame):
        for s in signals:
            signal.signal(s, signal.SIG_IGN)
        raise KeyboardInterrupt

    for s in signals:
        signal.signal(s, end_run)
    live_view = None
    if args.stream is not None:
        from .stream import LiveView
        try:
            live_view = LiveView(args.stream, fps=cfg.camera.fps)
        except (OSError, OverflowError) as e:
            print(f"cannot use port {args.stream} for the live page ({e}). Is another run still going? "
                  f"Another port: --stream 8081", file=sys.stderr)
            return 2
        cfg.camera.view_size = (cfg.camera.view_size or cfg.camera.sensor_size
                                or [2 * cfg.camera.width, 2 * cfg.camera.height])
        print(f"live view: http://{socket.gethostname()}.local:{live_view.port}", flush=True)
    shelf, claim = None, None
    if args.share or cfg.camera.source == "picamera2":
        claim = claim_camera()
    if args.share:
        try:
            from .shelf import Shelf
            shelf = Shelf()
        except Exception as e:
            warn(f"the live page gets no pictures ({e}), the run goes on without it")
    box = blackbox.Box(cfg.log.dir) if cfg.log.box else None
    if box is not None and box.error:
        warn(f"the flight logger does not work ({box.error}), the run goes on")
    try:
        stats = run(cfg, connect=bool(args.mavlink), display=not args.no_display, max_frames=args.max_frames,
                    live_view=live_view, shelf=shelf)
    finally:
        if box is not None:
            box.close()
            if box.error:
                warn(f"the flight logger: {box.error}")
        if claim is not None:
            claim.close()
        if live_view is not None:
            live_view.close()
    print(stats.summary())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
