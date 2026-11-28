"""What the operator sees and what gets saved: the on-screen overlay and the CSV log."""
from __future__ import annotations

import csv
import time
from pathlib import Path
from typing import Optional

import cv2

from .controller import Command
from .detector import Detection
from .tracker import Track

GREEN, AMBER, RED, WHITE = (60, 220, 60), (0, 190, 255), (60, 60, 230), (245, 245, 245)


def draw_overlay(frame, det: Optional[Detection], track: Optional[Track], cmd: Command,
                 fps: float, mode: str, sending: bool):
    h, w = frame.shape[:2]
    cv2.drawMarker(frame, (w // 2, h // 2), WHITE, cv2.MARKER_CROSS, 18, 1)
    if det is not None:
        p0 = (int(det.cx - det.w / 2), int(det.cy - det.h / 2))
        p1 = (int(det.cx + det.w / 2), int(det.cy + det.h / 2))
        cv2.rectangle(frame, p0, p1, GREEN, 2)
    if track is not None:
        colour = AMBER if track.coasting else GREEN
        centre = (int(track.cx), int(track.cy))
        cv2.circle(frame, centre, 5, colour, -1)
        cv2.line(frame, (w // 2, h // 2), centre, colour, 1)
        if track.range_m is not None:
            cv2.putText(frame, f"{track.range_m:.1f} m", (centre[0] + 8, centre[1] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)
    state = "LOST" if track is None else ("COASTING" if track.coasting else "TRACKING")
    lines = [
        f"{state}   {fps:4.1f} fps   mode {mode}   {'SENDING' if sending else 'not sending'}",
        f"fwd {cmd.vx:+.2f}  down {cmd.vz:+.2f} m/s   yaw {cmd.yaw_rate:+.2f} rad/s",
    ]
    frame[0:48] = frame[0:48] // 3                 # dark strip so the text reads on any scene
    for i, text in enumerate(lines):
        cv2.putText(frame, text, (8, 19 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    RED if track is None else WHITE, 1, cv2.LINE_AA)
    return frame


class RunLog:
    """One CSV row per frame, so a run can be plotted and compared afterwards."""
    FIELDS = ["t", "detected", "det_cx", "det_cy", "det_w", "det_h", "tracking", "coasting",
              "trk_cx", "trk_cy", "range_m", "vx", "vy", "vz", "yaw_rate", "sent", "mode", "loop_ms"]

    def __init__(self, directory: str, enabled: bool = True):
        self.file = None
        self.path = None
        if not enabled:
            return
        folder = Path(directory)
        folder.mkdir(parents=True, exist_ok=True)
        self.path = folder / time.strftime("run_%Y%m%d_%H%M%S.csv")
        self.file = self.path.open("w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow(self.FIELDS)

    def write(self, t, det: Optional[Detection], track: Optional[Track], cmd: Command,
              sent: bool, mode: str, loop_ms: float):
        if self.file is None:
            return
        f = lambda v: "" if v is None else f"{v:.3f}"
        self.writer.writerow([
            f"{t:.4f}", int(det is not None),
            f(det.cx if det else None), f(det.cy if det else None),
            f(det.w if det else None), f(det.h if det else None),
            int(track is not None), int(bool(track and track.coasting)),
            f(track.cx if track else None), f(track.cy if track else None),
            f(track.range_m if track else None),
            f(cmd.vx), f(cmd.vy), f(cmd.vz), f(cmd.yaw_rate), int(sent), mode, f"{loop_ms:.2f}"])

    def close(self):
        if self.file is not None:
            self.file.close()
