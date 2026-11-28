"""Where frames come from: a webcam, a video file, the drone camera, or a synthetic scene.

Every source has the same two methods, so the rest of the code does not care which is used:
    read()    -> (frame, timestamp_s) or (None, timestamp_s) when no frame is available
    release()
"""
from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass

import cv2
import numpy as np

from .config import CameraConfig


@dataclass
class Intrinsics:
    """Pinhole camera model in pixels."""
    fx: float
    fy: float
    cx: float
    cy: float

    @staticmethod
    def from_fov(width: int, height: int, hfov_deg: float) -> "Intrinsics":
        fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        return Intrinsics(fx=fx, fy=fx, cx=width / 2.0, cy=height / 2.0)


class OpenCVSource:
    """Webcam, video file or GStreamer pipeline, all through cv2.VideoCapture."""

    def __init__(self, cfg: CameraConfig):
        if cfg.source == "webcam":
            # DirectShow opens much faster than the default backend on Windows
            backend = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY
            self.cap = cv2.VideoCapture(cfg.index, backend)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.height)
            self.cap.set(cv2.CAP_PROP_FPS, cfg.fps)
        elif cfg.source == "file":
            self.cap = cv2.VideoCapture(cfg.path)
        elif cfg.source == "gstreamer":
            self.cap = cv2.VideoCapture(cfg.pipeline, cv2.CAP_GSTREAMER)
        else:
            raise ValueError(f"unknown camera source '{cfg.source}'")
        if not self.cap.isOpened():
            raise RuntimeError(f"could not open camera source '{cfg.source}'")
        self.is_file = cfg.source == "file"
        self.file_dt = 1.0 / max(cfg.fps, 1.0)
        self.frame_no = 0

    def read(self):
        ok, frame = self.cap.read()
        if self.is_file:
            # a file plays back at its own pace, so time comes from the frame count
            t = self.frame_no * self.file_dt
        else:
            t = time.monotonic()
        self.frame_no += 1
        return (frame if ok else None), t

    def release(self):
        self.cap.release()


class SyntheticSource:
    """A drawn scene with a target that moves and changes size on a known path.

    It needs no hardware and always produces the same frames, so tests and benchmarks
    can compare what the detector reports against `truth` (cx, cy, size in pixels).
    """

    def __init__(self, cfg: CameraConfig, seed: int = 0):
        self.w, self.h = cfg.width, cfg.height
        self.dt = 1.0 / max(cfg.fps, 1.0)
        self.target = cfg.synthetic_target
        self.frame_no = 0
        self.truth = None
        self.rng = np.random.default_rng(seed)
        ramp = np.linspace(90, 150, self.w, dtype=np.float32)
        self.background = np.repeat(ramp[None, :], self.h, axis=0)
        if self.target == "aruco":
            from .detector import aruco_dictionary, aruco_marker_image
            marker = aruco_marker_image(aruco_dictionary("DICT_4X4_50"), 0, 200)
            # a marker is only detectable with a white border around it
            self.tile = cv2.copyMakeBorder(marker, 50, 50, 50, 50, cv2.BORDER_CONSTANT, value=255)

    def read(self):
        t = self.frame_no * self.dt
        self.frame_no += 1
        cx = self.w / 2 + 0.30 * self.w * math.sin(0.7 * t)
        cy = self.h / 2 + 0.22 * self.h * math.sin(1.1 * t + 0.5)
        size = 0.16 * self.h * (1.0 + 0.35 * math.sin(0.4 * t))     # marker side or ball diameter

        gray = self.background + self.rng.normal(0, 3, self.background.shape).astype(np.float32)
        frame = cv2.cvtColor(np.clip(gray, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)

        if self.target == "aruco":
            tile_px = max(int(round(size * 300 / 200)), 12)         # tile is the marker plus border
            tile = cv2.resize(self.tile, (tile_px, tile_px), interpolation=cv2.INTER_AREA)
            x0, y0 = int(round(cx - tile_px / 2)), int(round(cy - tile_px / 2))
            frame[y0:y0 + tile_px, x0:x0 + tile_px] = cv2.cvtColor(tile, cv2.COLOR_GRAY2BGR)
            cx, cy = x0 + tile_px / 2, y0 + tile_px / 2             # where it really landed
            size = tile_px * 200 / 300
        else:
            cv2.circle(frame, (int(round(cx)), int(round(cy))), int(round(size / 2)), (0, 120, 255), -1)

        self.truth = (cx, cy, size)
        return frame, t

    def release(self):
        pass


def open_source(cfg: CameraConfig):
    if cfg.source == "synthetic":
        return SyntheticSource(cfg)
    return OpenCVSource(cfg)
