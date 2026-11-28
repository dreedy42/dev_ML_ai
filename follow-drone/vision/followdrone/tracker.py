"""Smooth the detections and bridge short gaps.

A detector gives a jittery position and sometimes misses a frame. The tracker runs a
constant-velocity Kalman filter on the target centre, so the controller gets a steady
position and a velocity, and keeps predicting for a short time when the target is lost.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

from .config import TrackerConfig
from .detector import Detection


@dataclass
class Track:
    cx: float
    cy: float
    vx: float                # pixels per second
    vy: float
    w: float
    h: float
    range_m: Optional[float]
    coasting: bool           # True when this is a prediction with no detection behind it
    age_s: float             # time since the track started


class Tracker:
    def __init__(self, cfg: TrackerConfig):
        self.cfg = cfg
        self.x = None            # state: [cx, cy, vx, vy]
        self.P = None            # state covariance
        self.t_last = None
        self.t_start = None
        self.t_seen = None
        self.w = self.h = 0.0
        self.range_m = None

    def reset(self):
        self.x = None

    def _predict(self, dt: float):
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.cfg.process_noise ** 2
        # noise from an unknown acceleration acting for dt
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ G.T * q

    def _correct(self, z: np.ndarray):
        H = np.zeros((2, 4))
        H[0, 0] = H[1, 1] = 1.0
        R = np.eye(2) * self.cfg.measurement_noise ** 2
        innovation = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ innovation
        self.P = (np.eye(4) - K @ H) @ self.P

    def update(self, det: Optional[Detection], t: float) -> Optional[Track]:
        if self.x is None:
            if det is None:
                return None
            self.x = np.array([det.cx, det.cy, 0.0, 0.0])
            self.P = np.diag([25.0, 25.0, 1e4, 1e4])     # position known, velocity not
            self.t_last = self.t_start = self.t_seen = t
            self.w, self.h, self.range_m = det.w, det.h, det.range_m
            return self._track(t, coasting=False)

        dt = max(t - self.t_last, 1e-3)
        self.t_last = t
        self._predict(dt)

        if det is None:
            if t - self.t_seen > self.cfg.max_coast_s:
                self.reset()
                return None
            return self._track(t, coasting=True)

        self._correct(np.array([det.cx, det.cy]))
        self.t_seen = t
        a = self.cfg.size_smoothing
        self.w += a * (det.w - self.w)
        self.h += a * (det.h - self.h)
        if det.range_m is not None:
            self.range_m = det.range_m if self.range_m is None else self.range_m + a * (det.range_m - self.range_m)
        return self._track(t, coasting=False)

    def _track(self, t: float, coasting: bool) -> Track:
        cx, cy, vx, vy = (float(v) for v in self.x)
        return Track(cx, cy, vx, vy, self.w, self.h, self.range_m, coasting, t - self.t_start)
