"""Where frames come from: a webcam, a video file, the drone camera, or a synthetic scene.

    webcam      cv2.VideoCapture on a camera number
    file        a recorded video
    gstreamer   any GStreamer pipeline (needs OpenCV built with GStreamer)
    picamera2   the Raspberry Pi camera on the Pi 5, through the picamera2 library
    synthetic   a drawn scene with a target on a known path, for tests

Every source has the same two methods, so the rest of the code does not care which is used:
    read()    -> (frame, timestamp_s) or (None, timestamp_s) when no frame is available
    release()
"""
from __future__ import annotations

import math
import os
import sys
import threading
import time
from concurrent.futures import TimeoutError as FutureTimeout
from dataclasses import dataclass, field
from functools import lru_cache

import cv2
import numpy as np

from .config import CameraConfig


@lru_cache(maxsize=8)
def lens_limit(dist: tuple) -> tuple:
    """How far from the middle the distortion formula can be used: (undistorted, distorted) distance, focal length 1.

    The formula is a polynomial fitted to the pictures of the chessboard. For a wide lens it turns round
    somewhere outside them: further out would then land nearer the middle, and something beyond the edge
    of the picture would seem to be inside it.
    """
    k1, k2, k3 = dist[0], dist[1], dist[4] if len(dist) > 4 else 0.0
    r = np.linspace(0.0, 5.0, 5001)
    bent = r * (1 + k1 * r ** 2 + k2 * r ** 4 + k3 * r ** 6)
    turns = np.flatnonzero(np.diff(bent) <= 0)
    if not len(turns):
        return math.inf, math.inf
    end = int(0.95 * turns[0])                  # a little before it, where the formula is still well behaved
    return float(r[end]), float(bent[end])


@dataclass
class Intrinsics:
    """Pinhole camera model in pixels, with the lens distortion when it has been calibrated."""
    fx: float
    fy: float
    cx: float
    cy: float
    dist: tuple = field(default_factory=tuple)

    @property
    def K(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])

    def normalize(self, u: float, v: float) -> tuple:
        """Pixel to the point on the plane one unit in front of the lens, with distortion removed."""
        if self.dist:
            # past the lens formula's limit there is no answer, and OpenCV returns a wrong one: use the limit
            x, y = (u - self.cx) / self.fx, (v - self.cy) / self.fy
            k = min(1.0, lens_limit(self.dist)[1] / max(math.hypot(x, y), 1e-9))
            u, v = self.cx + k * x * self.fx, self.cy + k * y * self.fy
            pt = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), self.K, np.array(self.dist, dtype=np.float64))
            return float(pt[0, 0, 0]), float(pt[0, 0, 1])
        return (u - self.cx) / self.fx, (v - self.cy) / self.fy

    def pixel(self, x: float, y: float) -> tuple:
        """The opposite of normalize: a point on that plane to its pixel, distortion added."""
        if self.dist:
            k = min(1.0, lens_limit(self.dist)[0] / max(math.hypot(x, y), 1e-9))
            x, y = k * x, k * y
            pts, _ = cv2.projectPoints(np.array([[x, y, 1.0]]), np.zeros(3), np.zeros(3), self.K,
                                       np.array(self.dist, dtype=np.float64))
            return float(pts[0, 0, 0]), float(pts[0, 0, 1])
        return self.fx * x + self.cx, self.fy * y + self.cy

    @staticmethod
    def from_fov(width: int, height: int, hfov_deg: float) -> "Intrinsics":
        fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        return Intrinsics(fx=fx, fy=fx, cx=width / 2.0, cy=height / 2.0)

    @staticmethod
    def from_config(cfg: CameraConfig, width: int = 0, height: int = 0) -> "Intrinsics":
        """Calibrated numbers when the settings have them, otherwise the field-of-view guess.

        width and height are the size of the frames actually arriving; a calibration made at
        the configured size is scaled to them.
        """
        w, h = width or cfg.width, height or cfg.height
        if cfg.fx > 0:
            if ((cfg.cx and abs(cfg.cx / cfg.width - 0.5) > 0.08)
                    or (cfg.cy and abs(cfg.cy / cfg.height - 0.5) > 0.08)):
                raise ValueError(f"camera.fx, fy, cx, cy are not for {cfg.width} x {cfg.height} pictures: "
                                 "calibrate at this size, or scale them with it")
            sx, sy = w / float(cfg.width), h / float(cfg.height)
            return Intrinsics(fx=cfg.fx * sx, fy=(cfg.fy or cfg.fx) * sy,
                              cx=(cfg.cx or cfg.width / 2.0) * sx, cy=(cfg.cy or cfg.height / 2.0) * sy,
                              dist=tuple(float(d) for d in cfg.dist))
        return Intrinsics.from_fov(w, h, cfg.hfov_deg)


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
        self.live = not self.is_file            # a live camera can miss a frame and carry on
        fps = self.cap.get(cv2.CAP_PROP_FPS) if self.is_file else 0.0
        self.file_dt = 1.0 / (fps if 1.0 <= fps <= 1000.0 else max(cfg.fps, 1.0))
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


class BigPicture:
    """The camera's big picture, still in the camera's own memory.

    Copying it out takes a few milliseconds that the follow loop does not have, so that is left to the thread
    that shows it. The camera has only a few of these buffers: each one is handed back by take() or drop().
    """

    def __init__(self, request):
        request.acquire()                       # keep the buffer after the loop has let go of it
        self.request = request
        self.lock = threading.Lock()

    def take(self):
        """The picture as an array, or None when it was already taken or dropped."""
        with self.lock:
            request, self.request = self.request, None
            if request is None:
                return None
            try:
                return request.make_array("main")
            finally:
                request.release()

    def drop(self, wait: bool = False):
        """Hand the buffer back unseen. While it is being taken there is nothing to do; wait: until that is over."""
        if not self.lock.acquire(blocking=wait):
            return
        try:
            request, self.request = self.request, None
            if request is not None:
                request.release()
        finally:
            self.lock.release()


class Picamera2Source:
    """The Pi camera on a Raspberry Pi 5. Needs the picamera2 library (sudo apt install python3-picamera2).

    Frames come in BGR order, as OpenCV expects: picamera2's "RGB888" format is stored B, G, R.
    The time stamp is the sensor's own, so frame-to-frame times are exact even when Python is busy.

    With camera.view_size the camera delivers two sizes of the same picture: the follow code's own and a
    bigger one for people to look at. Both are made by the Pi's camera hardware. For pictures where
    want_view is set the big one is then in view, as a BigPicture that whoever shows it has to take or drop.
    """

    live = True

    def __init__(self, cfg: CameraConfig):
        if cfg.rotation not in (0, 180):
            raise ValueError(f"camera.rotation must be 0 or 180, not {cfg.rotation}")
        from picamera2 import Picamera2          # imported here so the rest of the code runs without it
        if cfg.lens_shading:
            self.cam = Picamera2()
        else:
            # the tuning file that belongs to the installed camera software, without its lens part
            tuning = Picamera2.load_tuning_file("imx219.json")
            tuning["algorithms"] = [a for a in tuning["algorithms"] if "rpi.alsc" not in a]
            self.cam = Picamera2(tuning=tuning)
        extra = {}
        if cfg.sensor_size:
            # read the whole sensor and scale down; left alone, picamera2 picks the mode nearest the
            # output size, and the IMX219's 640 x 480 mode only covers the middle 39 % of the width
            extra["sensor"] = {"output_size": tuple(cfg.sensor_size)}
            if cfg.sensor_bit_depth:
                extra["sensor"]["bit_depth"] = cfg.sensor_bit_depth
        if cfg.rotation == 180:
            from libcamera import Transform
            extra["transform"] = Transform(hflip=1, vflip=1)
        small = {"size": (cfg.width, cfg.height), "format": "RGB888"}
        self.stream = "main"
        self.want_view, self.view = False, None
        if cfg.view_size:
            # the second stream may not be the bigger one, so the follow code's picture moves there
            self.stream, extra["lores"] = "lores", small
        config = self.cam.create_video_configuration(
            main={"size": tuple(cfg.view_size), "format": "RGB888"} if cfg.view_size else small,
            controls={"FrameRate": float(cfg.fps)}, buffer_count=6 if cfg.view_size else 4, **extra)
        self.cam.configure(config)
        if cfg.focus_dioptres is not None:
            # a camera that refocuses mid-flight changes its own focal length: lock it for calibration and flight
            if "LensPosition" in self.cam.camera_controls:
                from libcamera import controls
                self.cam.set_controls({"AfMode": controls.AfModeEnum.Manual, "LensPosition": float(cfg.focus_dioptres)})
            else:
                # without its focus motor driver the lens cannot move, so there is nothing to lock
                print("WARNING: the camera has no focus control, so camera.focus_dioptres is ignored. For the "
                      "Arducam autofocus IMX219, add ',vcm' to its dtoverlay line in /boot/firmware/config.txt "
                      "and reboot.", file=sys.stderr)
        self.read_timeout_s = cfg.read_timeout_s
        self.job = None                  # the picture being waited for
        self.cam.start()

    def read(self):
        # Never wait without a limit: a camera that has stopped would freeze the whole loop while the
        # drone flies on at its last speed. After a miss the same job is waited for again; asking
        # afresh each time would leave pictures nobody hands back, and the camera has only a few buffers.
        self.view = None
        if self.job is None:
            self.job = self.cam.capture_request(wait=False)
        try:
            request = self.job.get_result(timeout=self.read_timeout_s)
        except (TimeoutError, FutureTimeout):      # two different classes before Python 3.11
            return None, time.monotonic()
        self.job = None
        try:
            frame = request.make_array(self.stream)
            if self.want_view and self.stream == "lores":
                self.view = BigPicture(request)
            stamp_ns = request.get_metadata().get("SensorTimestamp")
        finally:
            request.release()
        t = stamp_ns / 1e9 if stamp_ns else time.monotonic()
        return frame, t

    def release(self):
        # Not cam.stop() first: picamera2 queues that behind the picture still being waited for, so after a
        # camera failure it would never return. close() ends picamera2's own thread and then stops the camera.
        self.job = None
        self.cam.close()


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
    if cfg.source == "picamera2":
        return Picamera2Source(cfg)
    return OpenCVSource(cfg)
