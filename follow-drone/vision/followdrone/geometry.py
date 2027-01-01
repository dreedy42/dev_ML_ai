"""Where the target is relative to the ground, not relative to the picture.

A quadcopter leans to move: nose down to go forward, sideways to slide. A camera bolted to
the frame leans with it, so the target slides around the picture even when nothing in the
world has changed. Steering from picture coordinates would then chase the drone's own lean.

This module turns a pixel into a direction in the level frame: x forward along the drone's
heading, y to the right, z down, with gravity taken out using the roll and pitch reported
by the flight controller. The controller works in those angles.

Conventions (the same as ArduPilot):
    roll   positive with the right side down
    pitch  positive with the nose up
    body frame     x forward, y right, z down
    camera frame   x right in the picture, y down in the picture, z out of the lens
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np

from .camera import Intrinsics


@dataclass(frozen=True)
class Attitude:
    roll: float = 0.0       # radians
    pitch: float = 0.0
    yaw: float = 0.0        # heading, clockwise from north; only differences matter here


LEVEL = Attitude()


def wrap(angle: float) -> float:
    """The same angle, between -pi and pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


class AttitudeHistory:
    """The last couple of seconds of attitude, so a picture can be paired with the lean it was taken at.

    A picture is 50 to 100 ms old by the time the detector has finished with it. A drone in gusts can
    lean several degrees in that time, and several degrees is more than the size of a far-off target.
    """

    def __init__(self, keep: int = 128):
        self.samples = deque(maxlen=keep)       # (time, Attitude), oldest first

    def add(self, t: float, att: Attitude):
        if self.samples and t <= self.samples[-1][0]:
            return                              # late or repeated: the newer one is already here
        self.samples.append((t, att))

    def clear(self):
        self.samples.clear()

    def at(self, t: float) -> Optional[Attitude]:
        """The attitude at time t, or the newest one when t is not covered (a video file has its own clock)."""
        if not self.samples:
            return None
        newer = self.samples[-1]
        if t >= newer[0] or t < self.samples[0][0]:
            return newer[1]
        for older in reversed(self.samples):
            if older[0] <= t:
                break
            newer = older
        (t0, a), (t1, b) = older, newer
        k = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return Attitude(a.roll + k * (b.roll - a.roll), a.pitch + k * (b.pitch - a.pitch),
                        wrap(a.yaw + k * wrap(b.yaw - a.yaw)))


@dataclass(frozen=True)
class Bearing:
    azimuth: float          # radians right of the drone's heading
    elevation: float        # radians above the horizon; a target on the ground is negative

    @property
    def depression(self) -> float:
        return -self.elevation


class GroundPlaces:
    """Where things stand on the ground, in metres north and east of where this was started.

    Worked out from the drone's own speed, so it slowly drifts. Good for comparing two places a few seconds apart."""

    def __init__(self):
        self.drone = np.zeros(2)

    def fly(self, velocity: Optional[tuple], dt: float):
        if velocity is not None:
            self.drone = self.drone + np.array(velocity[:2], dtype=float) * dt

    def of(self, track, intr: Intrinsics, tilt_down_deg: float, att: Attitude,
           distance: Optional[Callable] = None) -> Optional[np.ndarray]:
        """The place of a track, or None when its distance is not known.

        distance(track, bearing) gives the metres along the ground. Without it they come from the size of the box."""
        if track.range_m is None:
            return None
        b = pixel_bearing(track.cx, track.cy, intr, tilt_down_deg, att)
        way = att.yaw + b.azimuth
        metres = ground_range(track.range_m, b) if distance is None else distance(track, b)
        return self.drone + metres * np.array([math.cos(way), math.sin(way)])


# Rotation matrices: multiplying a direction by one of these turns it by angle a (radians) about
# that axis. Several turns in a row are the matrices multiplied together.
def rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


# a camera looking straight ahead: lens axis along the nose, picture x to the right, picture y down
_CAMERA_AHEAD = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])


def body_from_camera(tilt_down_deg: float) -> np.ndarray:
    """Turns a direction in the camera frame into the body frame."""
    return rot_y(-math.radians(tilt_down_deg)) @ _CAMERA_AHEAD


def level_from_body(att: Attitude) -> np.ndarray:
    """Turns a direction in the body frame into the level frame (heading kept, lean removed)."""
    return rot_y(att.pitch) @ rot_x(att.roll)


def pixel_bearing(u: float, v: float, intr: Intrinsics, tilt_down_deg: float = 0.0,
                  att: Attitude = LEVEL) -> Bearing:
    """Direction of pixel (u, v) in the level frame."""
    # 1. the pixel as a ray leaving the lens: one unit forward, nx right and ny down
    nx, ny = intr.normalize(u, v)
    ray = np.array([nx, ny, 1.0])
    # 2. turn the ray from the camera's frame into the drone's (camera tilt), then into the
    #    level frame (the drone's roll and pitch taken out). Matrices apply right to left.
    x, y, z = level_from_body(att) @ body_from_camera(tilt_down_deg) @ ray
    # 3. read the two angles off the level ray: left-right from x and y, up-down from z
    return Bearing(azimuth=math.atan2(y, x), elevation=math.atan2(-z, math.hypot(x, y)))


def project(point_level: np.ndarray, intr: Intrinsics, tilt_down_deg: float = 0.0,
            att: Attitude = LEVEL) -> Optional[tuple]:
    """The pixel where a point in the level frame appears, or None when it is behind the lens.

    The exact opposite of pixel_bearing; the simulator uses it to draw what the camera would see.
    """
    cam = (level_from_body(att) @ body_from_camera(tilt_down_deg)).T @ np.asarray(point_level, dtype=float)
    if cam[2] <= 0.05:
        return None
    return intr.pixel(cam[0] / cam[2], cam[1] / cam[2])


def pixel_after_turn(u: float, v: float, intr: Intrinsics, tilt_down_deg: float,
                     before: Attitude, after: Attitude) -> Optional[tuple]:
    """Where something seen at pixel (u, v) shows up once the drone has turned and leaned from `before` to `after`.

    Only the turning is accounted for, not the drone's movement, which shifts a target metres away far less.
    """
    nx, ny = intr.normalize(u, v)
    ray = level_from_body(before) @ body_from_camera(tilt_down_deg) @ np.array([nx, ny, 1.0])
    new = project(rot_z(before.yaw - after.yaw) @ ray, intr, tilt_down_deg, after)
    if new is None:
        return None
    # move the pixel by the turn; past the lens formula's limit `ray` is not exactly where (u, v) was
    u0, v0 = intr.pixel(nx, ny)
    return u + new[0] - u0, v + new[1] - v0


def ground_distance_to_height(depression: float, drop_m: float) -> Optional[float]:
    """Distance along the ground to a point `drop_m` below the drone, seen `depression` radians below the horizon.

    None when the point is too near the horizon, or too little below the drone, to say.
    """
    if drop_m < 0.3 or depression < math.radians(1.0):
        return None
    return drop_m / math.tan(min(depression, math.radians(89.0)))


def ground_range(slant_m: float, bearing: Bearing) -> float:
    """Distance along the ground for a target `slant_m` away along the line of sight."""
    return slant_m * math.cos(bearing.elevation)
