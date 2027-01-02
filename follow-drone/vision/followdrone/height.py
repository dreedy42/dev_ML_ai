"""Is the drone really as high as the flight controller says? The camera can tell, from the person it follows.

The flight controller works its height out from air pressure. When the weather's pressure falls, the reading creeps
up and the drone, which holds the reading, sinks. On January 2 2027 that was about 1.5 m in 10 minutes.

The angles down to a person's feet and head give the drone's height above the ground they stand on, without the
flight controller's height. Hidden legs, a child or somebody sitting make the drone look HIGHER than it is, never
lower, so this only ever climbs. It climbs only while it follows, slowly, and by no more than a set amount.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import replace
from statistics import median
from typing import Optional

from .camera import Intrinsics
from .config import HeightConfig
from .controller import Command
from .geometry import Attitude, pixel_bearing
from .tracker import Track

EVERY_S = 0.1           # one look this often is plenty: the height changes slowly
NEAR_M, FAR_M = 5.0, 12.0       # only looks at a person this far off count


class HeightCheck:
    def __init__(self, cfg: HeightConfig, tilt_down_deg: float, person_height_m: float, warn=print):
        self.cfg, self.tilt, self.person = cfg, tilt_down_deg, person_height_m
        self.looks: deque = deque()                  # (time, height seen, reading)
        self.seen_m: Optional[float] = None          # height above the person's feet, None when it cannot tell
        self.reads_high_m: Optional[float] = None    # how much higher the flight controller says it is
        self.climbing, self.climbed = False, 0.0
        self.warned, self.warn = False, warn

    def reset(self):
        """The pilot has just handed over: start afresh."""
        self.looks.clear()
        self.seen_m = self.reads_high_m = None
        self.climbing, self.climbed = False, 0.0

    def look(self, track: Optional[Track], intr: Intrinsics, frame_h: int, att: Attitude,
             alt_m: Optional[float], t: float):
        while self.looks and t - self.looks[0][0] > self.cfg.window_s:
            self.looks.popleft()
        if not self.looks or t - self.looks[-1][0] >= EVERY_S:
            h = None if alt_m is None else self._height(track, intr, frame_h, att)
            if h is not None:
                self.looks.append((t, h, alt_m))
        # enough looks, over most of the window: a few odd boxes must not move the drone
        if len(self.looks) < 0.4 * self.cfg.window_s / EVERY_S or t - self.looks[0][0] < 0.7 * self.cfg.window_s:
            self.seen_m = self.reads_high_m = None
            return
        off = median(a - h for _, h, a in self.looks)
        self.reads_high_m = off
        self.seen_m = alt_m - off if alt_m is not None else None
        if off > self.cfg.warn_m and not self.warned:
            self.warned = True
            self.warn(f"the height reads {alt_m:.1f} m, but the camera says about {self.seen_m:.1f} m above the "
                      "person's feet. The drone is lower than it thinks")

    def _height(self, track: Optional[Track], intr: Intrinsics, frame_h: int, att: Attitude) -> Optional[float]:
        if track is None or track.coasting or track.label != "person":
            return None
        top, bottom = track.cy - track.h / 2.0, track.cy + track.h / 2.0
        if top <= 6 or bottom >= frame_h - 6 or abs(att.pitch) > math.radians(6) or abs(att.roll) > math.radians(6):
            return None                     # cut off, or tipped so far that a late lean would spoil the angles
        head = math.tan(pixel_bearing(track.cx, top, intr, self.tilt, att).depression)
        feet = math.tan(pixel_bearing(track.cx, bottom, intr, self.tilt, att).depression)
        if not NEAR_M < self.person / max(feet - head, 1e-3) < FAR_M:
            return None                     # so near that they are probably running at it, or too far off to measure
        return self.person * feet / (feet - head)

    def climb(self, cmd: Command, dt: float) -> Command:
        """cmd, with a slow climb in it while the drone is lower above the person than it should be."""
        c = self.cfg
        if c.min_seen_m <= 0 or self.seen_m is None or self.climbed >= c.max_climb_m:
            self.climbing = False
            return cmd
        # start a little lower than where it stops, or it would start and stop all the time
        self.climbing = self.seen_m < c.min_seen_m - (0.0 if self.climbing else 0.2)
        if not self.climbing:
            return cmd
        self.climbed += c.climb_rate * min(dt, 0.1)
        return replace(cmd, vz=min(cmd.vz, -c.climb_rate))
