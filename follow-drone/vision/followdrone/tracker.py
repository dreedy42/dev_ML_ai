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
from typing import Callable, List, Optional, Sequence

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


def overlap(a: Sequence[float], b: Sequence[float]) -> float:
    """Shared area of two boxes divided by their combined area (0..1)."""
    x0, y0, x1, y1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(x1 - x0, 0.0) * max(y1 - y0, 0.0)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def _box(d) -> tuple:
    return (d.cx - d.w / 2, d.cy - d.h / 2, d.cx + d.w / 2, d.cy + d.h / 2)


class _Filter:
    """Kalman filter for one target: state [cx, cy, vx, vy].

    A Kalman filter keeps two things: a best guess of the state (x) and how unsure it is of that
    guess (P, a 4 x 4 covariance matrix). Every frame it does two steps:
        predict   move the guess forward in time (position += velocity * dt) and grow the
                  uncertainty, because the target may have sped up or turned meanwhile;
        correct   when a detection arrives, pull the guess towards it. How far depends on the
                  two uncertainties: a sure prediction and a noisy detector move it a little,
                  an unsure prediction and a precise detector move it a lot.
    The velocity is never measured directly; the filter works it out from how the position moves.
    """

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
        # F moves the state on by dt at constant velocity: cx += vx * dt, cy += vy * dt
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.cfg.process_noise ** 2
        # noise from an unknown acceleration acting for dt: it shifts the position by a t^2 / 2
        # and the velocity by a t, which is what G says
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x                          # the predicted state
        self.P = F @ self.P @ F.T + G @ G.T * q      # the predicted uncertainty: always grows

    def turn(self, moved: Callable[[float, float], Optional[tuple]]):
        """Shift the prediction by how far the camera's own turning has moved the picture."""
        new = moved(float(self.x[0]), float(self.x[1]))
        if new is None:                              # now behind the lens: leave the prediction alone
            return
        shift = np.array(new) - self.x[:2]
        self.x[:2] = new
        # the attitude and the picture are never timed perfectly, so a big turn leaves some doubt
        self.P[[0, 1], [0, 1]] += (0.1 * shift) ** 2

    def correct(self, det: Detection, t: float):
        H = np.zeros((2, 4))                         # the detector measures cx and cy, not the velocity
        H[0, 0] = H[1, 1] = 1.0
        R = np.eye(2) * self.cfg.measurement_noise ** 2      # how noisy the detector is
        innovation = np.array([det.cx, det.cy]) - H @ self.x     # detection minus prediction
        S = H @ self.P @ H.T + R                     # how big that difference is expected to be
        K = self.P @ H.T @ np.linalg.inv(S)          # the Kalman gain: how much to believe the detection
        self.x = self.x + K @ innovation             # corrected state (the velocity moves too)
        self.P = (np.eye(4) - K @ H) @ self.P        # corrected uncertainty: always shrinks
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

    @property
    def box(self) -> tuple:
        cx, cy = self.x[:2]
        return (cx - self.w / 2, cy - self.h / 2, cx + self.w / 2, cy + self.h / 2)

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

    def update(self, dets: List[Detection], t: float,
               moved: Optional[Callable[[float, float], Optional[tuple]]] = None) -> List[Track]:
        """moved, if given, says where a pixel of the last picture is in this one because the camera turned."""
        # 1. move every track on to this frame's time, and by the camera's own turning. Without the
        #    second part a gust that tips the drone throws the target several box sizes across the
        #    picture, and the detection no longer matches its own track.
        for f in self.filters:
            f.predict(t)
            if moved is not None:
                f.turn(moved)

        # 2. pair detections with tracks, cheapest pairs first (closest, most similar size);
        #    a handful of targets does not need anything cleverer
        pairs = []
        for i, f in enumerate(self.filters):
            for j, det in enumerate(dets):
                cost = self._cost(f, det)
                if cost is not None:
                    pairs.append((cost, i, j))
        used_f, used_d = set(), set()

        def pair_up(pairs):
            for cost, i, j in sorted(pairs):
                if i in used_f or j in used_d:
                    continue
                self.filters[i].correct(dets[j], t)
                used_f.add(i)
                used_d.add(j)

        pair_up([p for p in pairs if not dets[p[2]].weak])
        #    then the detections the network was unsure about (a person half behind a car), but only for
        #    steady tracks still without one, and only where they overlap: the idea of ByteTrack
        #    (Zhang et al., github.com/FoundationVision/ByteTrack, MIT)
        weak = []
        for i, f in enumerate(self.filters):
            if i in used_f or f.hits < self.cfg.confirm_hits:
                continue
            for j, det in enumerate(dets):
                if det.weak and (not det.label or not f.label or det.label == f.label):
                    shared = overlap(f.box, _box(det))
                    if shared >= self.cfg.weak_overlap:
                        weak.append((-shared, i, j))
        pair_up(weak)

        # 3. tracks with no detection this frame coast on their prediction; drop the stale ones
        for i, f in enumerate(self.filters):
            if i not in used_f:
                f.coasting = True
        # an unconfirmed track that misses a frame was most likely a false alarm
        self.filters = [f for f in self.filters
                        if not f.expired(t) and not (f.coasting and f.hits < self.cfg.confirm_hits)]

        # 4. every detection left over starts a new track, with a new number
        for j, det in enumerate(dets):
            if j not in used_d and not det.weak and len(self.filters) < self.cfg.max_tracks:
                self.filters.append(_Filter(self.cfg, det, t, self.next_id))
                self.next_id += 1
        return [f.track(t) for f in self.filters]
