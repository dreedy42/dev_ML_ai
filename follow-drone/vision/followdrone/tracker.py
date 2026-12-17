"""Smooth the detections, bridge short gaps and keep each target's identity.

A detector gives jittery positions, sometimes misses a frame, and can return several
targets with no memory of which was which. Each track here runs a constant-velocity
Kalman filter on one target's centre, so the controller gets a steady position and a
velocity, the track keeps predicting for a short time when its target is not seen, and
the same person keeps the same number from frame to frame.

    Tracker        one target, one detection per frame (the marker and colour detectors)
    MultiTracker   several targets, a list of detections per frame (a person detector)
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional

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
    id: int = 0              # stays the same for as long as the track lives
    hits: int = 1            # detections that have been matched to it
    confirmed: bool = True   # False until it has been seen often enough to trust
    label: str = ""
    since_seen_s: float = 0.0  # 0 while the target is being detected; grows while coasting

    @property
    def box(self) -> tuple:
        """(x0, y0, x1, y1) in pixels."""
        return (self.cx - self.w / 2, self.cy - self.h / 2, self.cx + self.w / 2, self.cy + self.h / 2)


class _Filter:
    """Kalman filter for one target: state [cx, cy, vx, vy]."""

    def __init__(self, cfg: TrackerConfig, det: Detection, t: float, track_id: int = 0):
        self.cfg = cfg
        self.id = track_id
        self.x = np.array([det.cx, det.cy, 0.0, 0.0])
        self.P = np.diag([25.0, 25.0, 1e4, 1e4])     # position known, velocity not
        self.t_last = self.t_start = self.t_seen = t
        self.w, self.h, self.range_m = det.w, det.h, det.range_m
        self.label = det.label
        self.hits = 1
        self.coasting = False

    def predict(self, t: float):
        dt = max(t - self.t_last, 1e-3)
        self.t_last = t
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.cfg.process_noise ** 2
        # noise from an unknown acceleration acting for dt
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ G.T * q

    def correct(self, det: Detection, t: float):
        H = np.zeros((2, 4))
        H[0, 0] = H[1, 1] = 1.0
        R = np.eye(2) * self.cfg.measurement_noise ** 2
        innovation = np.array([det.cx, det.cy]) - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ innovation
        self.P = (np.eye(4) - K @ H) @ self.P
        self.t_seen = t
        self.hits += 1
        self.coasting = False
        a = self.cfg.size_smoothing
        self.w += a * (det.w - self.w)
        self.h += a * (det.h - self.h)
        if det.range_m is not None:
            self.range_m = det.range_m if self.range_m is None else self.range_m + a * (det.range_m - self.range_m)
        if det.label:
            self.label = det.label

    def expired(self, t: float) -> bool:
        return t - self.t_seen > self.cfg.max_coast_s

    def track(self, t: float) -> Track:
        cx, cy, vx, vy = (float(v) for v in self.x)
        return Track(cx, cy, vx, vy, self.w, self.h, self.range_m, self.coasting, t - self.t_start,
                     self.id, self.hits, self.hits >= self.cfg.confirm_hits, self.label, t - self.t_seen)


class Tracker:
    """One target. Give it the detector's single best detection (or None) every frame."""

    def __init__(self, cfg: TrackerConfig):
        self.cfg = cfg
        self.filter: Optional[_Filter] = None

    def reset(self):
        self.filter = None

    def update(self, det: Optional[Detection], t: float) -> Optional[Track]:
        if self.filter is None:
            if det is None:
                return None
            self.filter = _Filter(self.cfg, det, t)
            return self.filter.track(t)

        self.filter.predict(t)
        if det is None:
            if self.filter.expired(t):
                self.reset()
                return None
            self.filter.coasting = True
            return self.filter.track(t)
        self.filter.correct(det, t)
        return self.filter.track(t)


class MultiTracker:
    """Several targets. Each detection goes to the track it fits best, or starts a new one."""

    def __init__(self, cfg: TrackerConfig):
        self.cfg = cfg
        self.filters: List[_Filter] = []
        self.next_id = 1

    def reset(self):
        self.filters = []

    def _cost(self, f: _Filter, det: Detection) -> Optional[float]:
        """How badly `det` fits track `f`, or None when it cannot be the same target."""
        size = max((f.w + f.h) / 2.0, 12.0)
        distance = math.hypot(det.cx - f.x[0], det.cy - f.x[1]) / size
        if distance > self.cfg.gate:
            return None
        grow = abs(math.log(max(det.h, 1.0) / max(f.h, 1.0)))
        if grow > math.log(2.0):                     # a target does not halve or double between frames
            return None
        if det.label and f.label and det.label != f.label:
            return None
        return distance + 0.5 * grow

    def update(self, dets: List[Detection], t: float) -> List[Track]:
        for f in self.filters:
            f.predict(t)

        # cheapest pairs first; a handful of targets does not need anything cleverer
        pairs = []
        for i, f in enumerate(self.filters):
            for j, det in enumerate(dets):
                cost = self._cost(f, det)
                if cost is not None:
                    pairs.append((cost, i, j))
        used_f, used_d = set(), set()
        for cost, i, j in sorted(pairs):
            if i in used_f or j in used_d:
                continue
            self.filters[i].correct(dets[j], t)
            used_f.add(i)
            used_d.add(j)

        for i, f in enumerate(self.filters):
            if i not in used_f:
                f.coasting = True
        # an unconfirmed track that misses a frame was most likely a false alarm
        self.filters = [f for f in self.filters
                        if not f.expired(t) and not (f.coasting and f.hits < self.cfg.confirm_hits)]

        for j, det in enumerate(dets):
            if j not in used_d and len(self.filters) < self.cfg.max_tracks:
                self.filters.append(_Filter(self.cfg, det, t, self.next_id))
                self.next_id += 1
        return [f.track(t) for f in self.filters]
