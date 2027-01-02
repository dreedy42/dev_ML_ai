"""What the operator sees and what gets saved: the on-screen overlay, the live page's numbers and the CSV log."""
from __future__ import annotations

import csv
import math
import os
import queue
import sys
import threading
import time
from pathlib import Path
from typing import List, Optional

import cv2

from .controller import Command
from .detector import Detection
from .tracker import Track, overlap

# OpenCV colours are (blue, green, red), not (red, green, blue)
GREEN, YELLOW, RED, WHITE = (60, 220, 60), (0, 210, 255), (60, 60, 230), (245, 245, 245)


def unsure(dets: List[Detection], tracks: List[Track]) -> List[Detection]:
    """What might be a target: found in this picture, but not (yet) one of the confirmed tracks.

    Either the network's own score was low (weak), or it has not been seen often enough yet.
    """
    sure = [k.box for k in tracks if k.confirmed]
    return [d for d in dets if all(overlap((d.cx - d.w / 2, d.cy - d.h / 2, d.cx + d.w / 2, d.cy + d.h / 2), b) < 0.4
                                   for b in sure)]


def draw_overlay(frame, dets: List[Detection], tracks: List[Track], target: Optional[Track], cmd: Command,
                 fps: float, mode: str, sending: bool, state: str = "", ground_range_m: Optional[float] = None,
                 numbers: Optional[dict] = None):
    """Draw on the picture what the code is doing. What each mark means:
        white cross     the middle of the picture, where the drone is pointing
        green box       a confirmed target, with its number; the locked one is thicker and has its distance
        yellow box      possibly a target: a low score, just appeared, or a prediction while it is hidden
        top strip       behaviour state, frames per second, flight mode, whether commands go out,
                        and the command: forward and down speed, turn rate
    """
    def name(k):                    # the person's number (people.py or roster.py), else the track's
        n = (numbers or {}).get(k.id, k.id)
        return "?" if n is None else n
    h, w = frame.shape[:2]
    cv2.drawMarker(frame, (w // 2, h // 2), WHITE, cv2.MARKER_CROSS, 18, 1)
    for d in unsure(dets, tracks):
        p0 = (int(d.cx - d.w / 2), int(d.cy - d.h / 2))
        p1 = (int(d.cx + d.w / 2), int(d.cy + d.h / 2))
        cv2.rectangle(frame, p0, p1, YELLOW, 1)
    for k in tracks:
        if not k.confirmed or (target is not None and k.id == target.id):
            continue
        colour = YELLOW if k.coasting else GREEN
        x0, y0, x1, y1 = (int(v) for v in k.box)
        cv2.rectangle(frame, (x0, y0), (x1, y1), colour, 1)
        cv2.putText(frame, f"#{name(k)}", (int(k.cx) - 10, int(k.cy - k.h / 2) - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, 1, cv2.LINE_AA)
    if target is not None:
        colour = YELLOW if target.coasting else GREEN
        x0, y0, x1, y1 = (int(v) for v in target.box)
        cv2.rectangle(frame, (x0, y0), (x1, y1), colour, 2)
        centre = (int(target.cx), int(target.cy))
        cv2.circle(frame, centre, 5, colour, -1)
        cv2.line(frame, (w // 2, h // 2), centre, colour, 1)
        label = f"#{name(target)}"
        if ground_range_m is not None:
            label += f"  {ground_range_m:.1f} m"
        cv2.putText(frame, label, (x0, max(y0 - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)
    lines = [
        f"{state or ('TRACKING' if target else 'LOST')}   {fps:4.1f} fps   mode {mode}   {'SENDING' if sending else 'not sending'}",
        f"fwd {cmd.vx:+.2f}  down {cmd.vz:+.2f} m/s   yaw {cmd.yaw_rate:+.2f} rad/s",
    ]
    frame[0:48] = frame[0:48] // 3                 # dark strip so the text reads on any scene
    for i, text in enumerate(lines):
        cv2.putText(frame, text, (8, 19 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    RED if target is None else WHITE, 1, cv2.LINE_AA)
    return frame


def live_state(frame, intr, dets: List[Detection], tracks: List[Track], target: Optional[Track], cmd: Command,
               vehicle, behaviour, lock: str, controller, lean, sent: bool, fps: float, work_ms: float,
               age_ms: Optional[float], cfg, numbers: dict, guard=None, selector=None) -> dict:
    """The numbers the live page shows with one picture (web/live.html reads them by these names)."""
    r = lambda v, n=2: None if v is None or not math.isfinite(v) else round(float(v), n)
    deg = lambda v: r(math.degrees(v), 1)
    box = lambda b: [r(b.cx, 1), r(b.cy, 1), r(b.w, 1), r(b.h, 1)]
    h, w = frame.shape[:2]
    bearing = controller.bearing
    speed = getattr(vehicle, "velocity", None)
    reid = getattr(selector, "reid", None)
    return {
        "w": w, "h": h, "fx": r(intr.fx), "fy": r(intr.fy), "cx": r(intr.cx), "cy": r(intr.cy),
        "dist": [r(d, 6) for d in intr.dist],
        "found": len(dets),
        "tracks": [{"id": k.id, "n": numbers[k.id], "box": box(k), "seen": not k.coasting, "range_m": r(k.range_m)}
                   for k in tracks if k.id in numbers],
        "maybe": [{"box": box(d), "score": r(d.confidence)} for d in unsure(dets, tracks)],
        "target": None if target is None else {
            "id": target.id, "n": numbers.get(target.id, target.id), "box": box(target), "seen": not target.coasting, "age_s": r(target.age_s, 1),
            "range_m": r(controller.ground_range_m), "bearing_deg": deg(bearing.azimuth) if bearing else None},
        # with re-ID on: everybody numbered so far, in view or not, and how sure it is of the one followed. A number is null
        # while it is not clear who somebody is
        "people": [] if reid is None else reid.roster.everybody(),
        "reid": {"on": reid is not None, "like": None if reid is None else r(selector.judged[2]),
                 "why": "" if reid is None else selector.judged[3]},
        "lock": lock, "state": behaviour.state, "reason": behaviour.reason,
        "forward": r(cmd.vx), "down": r(cmd.vz), "turn_deg": deg(cmd.yaw_rate), "sent": bool(sent),
        # nothing connected means no vehicle numbers at all, rather than zeros that look like readings
        "vehicle": None if vehicle.mode == "DRY-RUN" else {
            "mode": vehicle.mode, "link": bool(getattr(vehicle, "link_ok", True)),
            "alt_m": r(getattr(vehicle, "alt_m", None)), "battery_v": r(getattr(vehicle, "battery_v", None)),
            "battery_pct": r(getattr(vehicle, "battery_pct", None), 0),
            "speed": r(math.hypot(speed[0], speed[1])) if speed else None,
            "roll": deg(lean.roll), "pitch": deg(lean.pitch), "heading": r(math.degrees(lean.yaw) % 360, 1)},
        "room": None if guard is None else {"ahead_m": r(guard.room.room_ahead_m), "behind_m": r(guard.room.room_behind_m),
                                            "slowing": guard.slowing, "acts": guard.cfg.act},
        "fps": r(fps, 1), "work_ms": r(work_ms, 1), "age_ms": r(age_ms, 0),
        "set": {"detector": Path(cfg.detector.yolo.model).stem if "yolo" in cfg.detector.type else cfg.detector.type,
                "person": cfg.detector.type in ("person", "yolo", "hailo_yolo"), "tilt": cfg.camera.tilt_down_deg,
                # without a calibration the lens is a guess, and so are all angles and distances from it
                # (the simulation draws its picture with the very lens in the settings)
                "calibrated": cfg.camera.fx > 0 or vehicle.mode == "SIM",
                "hold_m": cfg.follow.target_range_m, "min_m": cfg.follow.min_range_m,
                "max_forward": cfg.follow.forward.limit, "max_climb": cfg.follow.climb.limit,
                "max_turn_deg": deg(cfg.follow.yaw.limit), "battery_min_v": cfg.behaviour.battery_min_v,
                "min_alt_m": cfg.behaviour.min_alt_m},
    }


class RunLog:
    """One CSV row per frame, so a run can be plotted and compared afterwards.

    A thread of its own does the writing: a slow, full or broken card must not hold up or end a flight.
    """
    FIELDS = ["t", "detected", "det_cx", "det_cy", "det_w", "det_h", "tracks", "target_id", "coasting",
              "trk_cx", "trk_cy", "range_m", "ground_range_m", "azimuth_deg", "depression_deg",
              "roll_deg", "pitch_deg", "alt_m", "vx", "vy", "vz", "yaw_rate",
              "state", "lock", "sent", "mode", "loop_ms",
              # what following would ask for, logged in every flight mode. vx to yaw_rate above are
              # the command after the mode and safety checks, so they are zero while the pilot flies.
              "want_vx", "want_vy", "want_vz", "want_yaw_rate", "battery_v",
              # loop_ms includes waiting for the camera; work_ms does not. age_ms is how old the
              # picture was when its command was ready, for a live camera.
              "work_ms", "age_ms",
              # the three parts of work_ms: reading the flight controller, the detector, and everything from
              # the tracker to the command. stalled is 1 when the stall stop had taken over before this row.
              # watch_ms is the longest the stall stop itself was held up; near 30 is normal.
              "poll_ms", "detect_ms", "steer_ms", "stalled", "watch_ms",
              # how long the planner took, and how near the person would come if they turned round and ran at the drone
              # now, by its plan. Empty when the normal controller steered.
              "plan_ms", "plan_turned_m",
              # the height above the person's feet by the camera alone, see height.py. Compare it with alt_m
              "seen_alt_m",
              # who was judged last: the one followed, or after a loss the likeliest to be them. Their likeness to the
              # target by colour (0..1) and by re-ID (-1..1), and what kept them from being taken: colour, tie, place,
              # re-ID, or checking when they have to look right a few more times.
              "judged_id", "colour_like", "reid_like", "not_taken",
              # why the lock was let go last: colour, place, re-ID or track ended
              "let_go",
              # what ended the unbroken view that keeps the lock through a change of light: gap, near (somebody beside them),
              # look or size. Empty while it holds
              "broke",
              # with obstacles.enabled: metres of room before the margin round the nearest thing ahead and behind, empty
              # when not measured. slowed is 1 when the command was cut for it (with obstacles.act off: would have been). ground_fit is how well the depth picture
              # matched the ground (0.05 is usual, above 0.08 it is not used), depth_failed counts missing answers
              "room_ahead_m", "room_behind_m", "slowed", "ground_fit", "depth_failed",
              # the height it measured with: lower than alt_m when the person's head and feet say that alt_m has drifted
              "room_height_m"]
    FLUSH_S = 1.0                    # write to the card this often, so a power cut loses little

    def __init__(self, directory: str, enabled: bool = True):
        self.file = None
        self.path = None
        if not enabled:
            return
        folder = Path(directory)
        folder.mkdir(parents=True, exist_ok=True)
        stem, n = time.strftime("run_%Y%m%d_%H%M%S"), 1
        while self.file is None:
            self.path = folder / (f"{stem}.csv" if n == 1 else f"{stem}_{n}.csv")
            try:
                self.file = self.path.open("x", newline="", encoding="utf-8")
            except FileExistsError:         # the Pi has no clock battery, so a time can come round twice
                n += 1
        self.rows = queue.SimpleQueue()
        self.rows.put(self.FIELDS)
        self.thread = threading.Thread(target=self._save, args=(self.file,), name="log", daemon=True)
        self.thread.start()

    def _save(self, file):
        out, flushed = csv.writer(file), time.monotonic()
        try:
            while True:
                row = self.rows.get()
                if row is not None:
                    out.writerow(row)
                if row is None or time.monotonic() - flushed > self.FLUSH_S:
                    file.flush()
                    os.fsync(file.fileno())         # flush alone leaves it in memory for up to half a minute
                    flushed = time.monotonic()
                if row is None:
                    break
        except OSError as e:
            try:
                print(f"WARNING: the log stopped ({e}), the run goes on without it", file=sys.stderr, flush=True)
            except (OSError, ValueError):
                pass
        finally:
            self.file = None                        # from here on write() keeps nothing
            try:
                file.close()
            except OSError:
                pass

    def write(self, t, det: Optional[Detection], track: Optional[Track], cmd: Command, sent: bool, mode: str,
              loop_ms: float, state: str = "", lock: str = "", controller=None, attitude=None,
              alt_m: Optional[float] = None, n_tracks: int = 0, want: Optional[Command] = None,
              battery_v: Optional[float] = None, work_ms: Optional[float] = None, age_ms: Optional[float] = None,
              poll_ms: Optional[float] = None, detect_ms: Optional[float] = None, steer_ms: Optional[float] = None,
              stalled: bool = False, watch_ms: Optional[float] = None, seen_alt_m: Optional[float] = None,
              judged=(None, None, None, ""), guard=None, let_go: str = "", broke: str = ""):
        if self.file is None:
            return
        f = lambda v: "" if v is None else f"{v:.3f}"
        deg = lambda v: None if v is None else math.degrees(v)
        plan_ms = getattr(controller, "plan_ms", None)
        b = getattr(controller, "bearing", None)
        self.rows.put([
            f"{t:.4f}", int(det is not None),
            f(det.cx if det else None), f(det.cy if det else None),
            f(det.w if det else None), f(det.h if det else None),
            n_tracks, track.id if track else "", int(bool(track and track.coasting)),
            f(track.cx if track else None), f(track.cy if track else None),
            f(track.range_m if track else None), f(getattr(controller, "ground_range_m", None)),
            f(deg(b.azimuth) if b else None), f(deg(b.depression) if b else None),
            f(deg(attitude.roll) if attitude else None), f(deg(attitude.pitch) if attitude else None), f(alt_m),
            f(cmd.vx), f(cmd.vy), f(cmd.vz), f(cmd.yaw_rate), state, lock, int(sent), mode, f"{loop_ms:.2f}",
            f(want.vx if want else None), f(want.vy if want else None),
            f(want.vz if want else None), f(want.yaw_rate if want else None), f(battery_v),
            f(work_ms), f(age_ms), f(poll_ms), f(detect_ms), f(steer_ms), int(stalled), f(watch_ms),
            f(plan_ms), None if plan_ms is None else f(controller.planner.turned_nearest_m), f(seen_alt_m),
            "" if judged[0] is None else judged[0], f(judged[1]), f(judged[2]), judged[3], let_go, broke]
                      + ([""] * 6 if guard is None else [
                          f(guard.room.room_ahead_m), f(guard.room.room_behind_m), int(guard.slowing),
                          f(guard.sight.error), guard.failed, f(guard.height_m)]))

    def close(self):
        if self.path is not None:
            self.rows.put(None)
            self.thread.join(5.0)
