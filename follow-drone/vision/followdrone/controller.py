"""Turn the tracked target position into velocity commands for the drone.

Three independent loops, each a PID:
    yaw      target left or right of centre  ->  turn towards it
    climb    target above or below centre    ->  climb or descend
    forward  target too far or too close     ->  move forward or back

Commands use the drone body frame that ArduPilot expects: x forward, y right, z DOWN,
yaw rate positive clockwise seen from above. So "climb" is a negative vz.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from .config import FollowConfig, PidConfig
from .tracker import Track


@dataclass
class Command:
    vx: float = 0.0          # m/s forward
    vy: float = 0.0          # m/s right
    vz: float = 0.0          # m/s down
    yaw_rate: float = 0.0    # rad/s clockwise

    @property
    def is_zero(self) -> bool:
        return self.vx == 0 and self.vy == 0 and self.vz == 0 and self.yaw_rate == 0


class Pid:
    def __init__(self, cfg: PidConfig):
        self.cfg = cfg
        self.integral = 0.0
        self.last_error = None

    def reset(self):
        self.integral = 0.0
        self.last_error = None

    def step(self, error: float, dt: float) -> float:
        c = self.cfg
        if abs(error) < c.deadband:
            error = 0.0
        derivative = 0.0 if self.last_error is None or dt <= 0 else (error - self.last_error) / dt
        self.last_error = error
        raw = c.kp * error + c.ki * (self.integral + error * dt) + c.kd * derivative
        out = max(-c.limit, min(c.limit, raw))
        if out == raw:
            # only accumulate while the output is not saturated, so the integral cannot wind up
            self.integral += error * dt
        return out


class FollowController:
    def __init__(self, cfg: FollowConfig):
        self.cfg = cfg
        self.yaw = Pid(cfg.yaw)
        self.climb = Pid(cfg.climb)
        self.forward = Pid(cfg.forward)

    def reset(self):
        self.yaw.reset()
        self.climb.reset()
        self.forward.reset()

    def step(self, track: Optional[Track], frame_w: int, frame_h: int, dt: float) -> Command:
        if track is None:
            # no target: stop and hold position; the flight controller does the holding
            self.reset()
            return Command()

        ex = (track.cx - frame_w / 2.0) / (frame_w / 2.0)      # +1 = right edge
        ey = (track.cy - frame_h / 2.0) / (frame_h / 2.0)      # +1 = bottom edge
        yaw_rate = self.yaw.step(ex, dt)
        vz = self.climb.step(ey, dt)                           # target low in frame -> descend

        if track.coasting:
            # the position is a guess: keep pointing at it, but do not chase it
            self.forward.reset()
            return Command(0.0, 0.0, 0.0, yaw_rate)

        if track.range_m is not None:
            range_error = track.range_m - self.cfg.target_range_m          # metres, + = too far
        else:
            # no range: use apparent size. Smaller than wanted means too far away
            frac = track.h / float(frame_h)
            range_error = (self.cfg.target_height_frac - frac) / self.cfg.target_height_frac
        vx = self.forward.step(range_error, dt)
        return Command(vx, 0.0, vz, yaw_rate)
