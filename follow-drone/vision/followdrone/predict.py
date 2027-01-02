"""Where the person is going, and where they must be once they are out of sight. Nothing here steers the drone.

Straight on, slowing down gently. On the walks of January 2 (557 s of following, two flights) that came within 0.4 m after 1 s and
0.9 m after 2 s (median). Following a bend instead was no better: people turn too suddenly for it.
Pointing the nose, or flying, ahead of somebody in view to cut the corner was tried in simulation and left out. It kept no closer to
the wanted distance, and it turned the camera away from them.
"""
from __future__ import annotations

import math
from typing import Optional

import numpy as np

from .config import PredictConfig
from .geometry import wrap

FORGET_S = 1.0          # seen again after longer than this, somebody's speed is worked out afresh
FASTEST_MPS = 5.0       # nobody here runs faster; a jump of the box can look like it


class Predictor:
    """Works in metres over the ground, north and east, from where the drone was when it was last reset."""

    def __init__(self, cfg: PredictConfig, motion):
        self.cfg = cfg
        self.motion = motion                # a TargetMotion of its own (controller.py)
        self.reset()

    def reset(self):
        self.motion.reset()
        self.unseen_s = 0.0                 # how long ago the person was last seen
        self.moved = np.zeros(2)            # how far the drone has flown since

    def seen(self, rel_ne: np.ndarray, drone_vel_ne: np.ndarray, dt: float, sigma_m: float):
        """rel_ne: where the person is from the drone."""
        gap = self.unseen_s + dt
        if gap > FORGET_S:
            self.reset()
            gap = dt
        self.motion.update(rel_ne, (self.moved + drone_vel_ne * dt) / gap, gap, sigma_m)
        self.unseen_s, self.moved = 0.0, np.zeros(2)

    def unseen(self, drone_vel_ne: Optional[np.ndarray], dt: float):
        self.unseen_s += dt
        if drone_vel_ne is not None:
            self.moved = self.moved + drone_vel_ne * dt

    def place(self, ahead_s: float = 0.0) -> Optional[np.ndarray]:
        """Where the person is expected this long from now, north and east of where the drone is now."""
        if self.motion.x is None:
            return None
        v = self.motion.x[2:]
        v = v * min(1.0, FASTEST_MPS / max(float(np.hypot(*v)), 1e-6))
        slow = self.cfg.slow_s
        return (self.motion.x[:2] + v * slow * (1.0 - math.exp(-(self.unseen_s + ahead_s) / slow))
                - self.motion.drone - self.moved)

    def azimuth(self, heading: float, ahead_s: float = 0.0) -> Optional[float]:
        """The direction to there, in radians right of the nose. None when nobody was seen since the last reset."""
        there = self.place(ahead_s)
        return None if there is None else wrap(math.atan2(there[1], there[0]) - heading)
