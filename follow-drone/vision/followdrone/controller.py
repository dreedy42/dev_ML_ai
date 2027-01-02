"""Turn the tracked target position into velocity commands for the drone.

Three independent loops, each a PID:
    yaw      target left or right of the heading  ->  turn towards it
    climb    target above or below the wanted sight line  ->  climb or descend
    forward  target too far or too close  ->  move forward or back

The errors are angles and metres in the level frame (see geometry.py), not positions in the
picture, so the drone's own lean while it accelerates does not look like the target moving.

Commands use the frame that ArduPilot expects: x forward, y right, z DOWN, yaw rate positive
clockwise seen from above. So "climb" is a negative vz.
"""
from __future__ import annotations

import math
import sys
import time
from dataclasses import dataclass, replace
from typing import Optional

import numpy as np

from .camera import Intrinsics
from .config import CameraConfig, FollowConfig, PidConfig
from .geometry import LEVEL, Attitude, Bearing, ground_distance_to_height, ground_range, pixel_bearing, wrap
from .planner import Planner
from .predict import Predictor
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
    """A PID with the details that matter on a vehicle:

    * the dead zone is taken off the error instead of snapping it to zero, so the output
      does not jump as the error crosses the edge of the zone;
    * the derivative is taken from the raw error and smoothed, so noise and the dead zone
      do not turn into kicks;
    * the integral stops growing while the output is at its limit;
    * the output can be given a largest rate of change, which is an acceleration limit when
      the output is a speed.
    """

    def __init__(self, cfg: PidConfig):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.last_error = None
        self.derivative = 0.0
        self.last_output = 0.0

    def step(self, error: float, dt: float) -> float:
        c = self.cfg
        if self.last_error is not None and dt > 0:
            raw_rate = (error - self.last_error) / dt
            blend = 1.0 if c.d_filter_s <= 0 else dt / (c.d_filter_s + dt)
            self.derivative += blend * (raw_rate - self.derivative)
        self.last_error = error

        # P (proportional) reacts to the error now, I (integral) to the error added up over time,
        # D (derivative) to how fast the error is changing, which damps overshoot
        acting = math.copysign(max(abs(error) - c.deadband, 0.0), error)
        # inside the dead zone the loop rests, so measurement noise cannot twitch the drone; the
        # derivative is let back in gradually over one more dead-zone width, so it cannot kick either
        d_weight = 1.0 if c.deadband <= 0 else min(abs(acting) / c.deadband, 1.0)
        raw = c.kp * acting + c.ki * (self.integral + acting * dt) + c.kd * self.derivative * d_weight
        out = max(-c.limit, min(c.limit, raw))
        if out == raw:
            # only accumulate while the output is not saturated, so the integral cannot wind up
            self.integral += acting * dt
        if c.slew > 0 and dt > 0:
            step = c.slew * dt
            out = max(self.last_output - step, min(self.last_output + step, out))
        self.last_output = out
        return out


HEAD_LEARN_S = 4.0          # how fast the correction of the distance by the head is learned,
HEAD_LEARN_SLOW_S = 30.0    # and unlearned while the box reads much too far, because that is what hidden legs do
WAY_BACK_GAP_S = 0.2        # after a longer gap between two pictures the way it came is forgotten
WAY_BACK_WIDTH_M = 1.0      # the drone counts as on the line it came along when it is no farther off it than this
COMING_CLOSER_MPS = 0.5     # a walk; the jumps of the head's angle, smoothed out, stay below it


class TargetMotion:
    """The target's own velocity over the ground, north and east in m/s.

    The camera sees where the target is relative to the drone; the flight controller knows how
    the drone is moving. Adding the two gives the target's position on the ground (up to an
    unknown offset, which does not matter), and a constant-velocity Kalman filter on that gives
    its velocity. Matching that velocity directly is what lets the drone keep pace instead of
    always trailing: a loop that only looks at the distance has to be behind to move at all.
    """

    def __init__(self, accel_noise: float = 1.5):
        self.q = accel_noise ** 2
        self.reset()

    def reset(self):
        self.x = None            # [n, e, vn, ve] of the target, relative to where the drone started
        self.drone = np.zeros(2)

    def update(self, rel_ne: np.ndarray, drone_vel_ne: np.ndarray, dt: float, sigma_m: float) -> np.ndarray:
        self.drone = self.drone + drone_vel_ne * dt              # where the drone has moved to
        z = self.drone + rel_ne
        if self.x is None:
            self.x = np.array([z[0], z[1], 0.0, 0.0])
            self.P = np.diag([sigma_m ** 2, sigma_m ** 2, 4.0, 4.0])
            return self.x[2:]
        # the same predict-then-correct steps as the tracker's filter (tracker.py explains them),
        # but in metres on the ground instead of pixels in the picture
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ G.T * self.q
        H = np.eye(2, 4)
        S = H @ self.P @ H.T + np.eye(2) * sigma_m ** 2
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (z - H @ self.x)
        self.P = (np.eye(4) - K @ H) @ self.P
        return self.x[2:]


class FollowController:
    def __init__(self, cfg: FollowConfig, camera: Optional[CameraConfig] = None):
        self.cfg = cfg
        self.camera = camera or CameraConfig()
        self.yaw = Pid(cfg.yaw)
        self.climb = Pid(cfg.climb)
        self.forward = Pid(replace(cfg.forward, slew=0.0))      # the rate limit goes on the total, below
        self.motion = TargetMotion()
        self.turning = TargetMotion(cfg.chase.turn_accel)       # quicker and noisier: only ever slows the drone
        self.box_motion = TargetMotion()             # its speed by the size of its box, which the drone's lean hardly changes
        self.head_motion = TargetMotion(cfg.pace_check_accel)   # by the head, smoothed until the jumps are gone
        self.box_m = 0.0                             # distance by the size of the box alone
        self.turning_head = TargetMotion(cfg.chase.turn_accel)
        self.box_away = 0.0                          # the same by its box alone
        self.turning_away = 0.0                      # the target's speed away from the drone by that one
        self.head_m = None                           # distance by the angle to the head alone, not corrected
        self.box_to_head = 1.0                       # the distance by the box over the one by the head, as it usually is
        self.head_seen_s = 0.0                       # how long they have been compared
        self.legs_hidden = False                     # the box suddenly reads much farther than that
        self.head_scale = 1.0                        # what that is multiplied by, see _learn_head_scale. It belongs to
                                                     # the height reading and the camera, so a lost target does not clear it
        self.was_held = False                        # the drone was told to stand still since the last step
        self.last_vx = 0.0                           # forward speed while the target was last seen
        self.sent_vx = 0.0                           # forward speed last asked for, faded or not
        self.last_heading: Optional[np.ndarray] = None
        self.bearing: Optional[Bearing] = None       # where the target was on the last step, for the log
        self.ground_range_m: Optional[float] = None
        self.nearest_m: Optional[float] = None       # the closest the target may be; the minimum range uses this
        self.target_velocity: Optional[np.ndarray] = None
        self.predictor = Predictor(cfg.predict, TargetMotion(cfg.predict.accel))    # kept while the person is lost
        self.planner = self._make_planner()
        self.plan_late = 0.0                         # counts up with every late plan, and slowly down with the others
        self.gap_m: Optional[float] = None           # the nearest distance, smoothed for the planner
        self.came = np.zeros(2)                      # north, east: how far it has come along the line it points, see _way_back
        self.came_v: Optional[np.ndarray] = None     # its velocity when that was last brought up to date
        self.way_back = 0.0                          # how fast it may back away over that
        self.coming: Optional[float] = None          # the person's speed away from the drone, kept while they surely come at it
        self.plan_ms: Optional[float] = None         # how long the last one took, None when the normal controller flew

    def _make_planner(self) -> Optional[Planner]:
        p, f, c = self.cfg.planner, self.cfg.forward, self.cfg.chase
        if not p.enabled:
            return None
        return Planner(p, self.cfg.target_range_m, self.cfg.min_range_m, f.limit, c.back_limit or f.limit,
                       f.slew or 2.0, c.brake or f.slew or 2.0)

    def _plan(self, usual: float, measured: float, pace: float, across: float, v: float, dt: float, age_s: float, room) -> float:
        """The forward speed by the planner, or `usual`, the normal controller's, when the planner has nothing to say."""
        if self.planner is None or self.plan_late >= self.cfg.planner.late_times:
            return usual
        tic = time.perf_counter()
        # the quick estimates only ever slow the drone. The box alone may stop it, not send it backwards
        slack = self.cfg.planner.turn_slack
        away = min(pace, self.turning_away + slack, max(self.box_away + slack, 0.0))
        # The distance by the angle to the head swings by metres when the drone tips and flies low. The planner would
        # answer that, and tip it again. So the swings are smoothed out, except where the box too says they are nearer.
        if self.gap_m is None:
            self.gap_m = measured
        self.gap_m += (away - v) * dt
        self.gap_m += (measured - self.gap_m) * min(dt / self.cfg.planner.gap_s, 1.0)
        self.gap_m = gap = min(self.gap_m, max(measured, self.box_m))
        nearest = gap if self.nearest_m >= measured else min(gap, self.nearest_m)      # less when the picture cuts them off
        distance = min(self.box_m, max(gap, self.cfg.target_range_m))                  # as in _distance
        if away < -COMING_CLOSER_MPS:
            distance = gap                           # surely coming closer: then believe whatever says they are near
        since = (away - v) * age_s                   # the gap has changed since the picture was taken
        try:
            vx = self.planner.step(distance + since, nearest + since, away, self.turning_away, v, self.sent_vx, dt,
                                   *room, across)
            if not math.isfinite(vx):
                raise FloatingPointError("the plan is not a number")
        except Exception as e:                       # planning must never end a flight
            self.plan_late = self.cfg.planner.late_times
            self._say(f"the planner failed ({type(e).__name__}: {e}), the normal controller flies on")
            return usual
        self.plan_ms = (time.perf_counter() - tic) * 1000.0
        self.plan_late = self.plan_late + 1 if self.plan_ms > self.cfg.planner.late_ms else max(self.plan_late - 0.25, 0.0)
        if self.plan_late >= self.cfg.planner.late_times:
            self._say(f"the planner is too slow ({self.plan_ms:.0f} ms), the normal controller flies on")
        return vx

    def _look_back(self, velocity: Optional[tuple], yaw: float, dt: float):
        """Work out how fast the drone may back away over ground it has just flown over itself: way_back, in m/s.

        Nobody looks behind it, so otherwise it is slow to back away (chase.back_near). But where it came from, nothing was
        in the way a moment ago. Slow enough to stop where that ends. Called for every picture, also while the person is
        hidden: the drone moves then too."""
        v = None if velocity is None else np.array(velocity[:2], dtype=float)
        if v is not None and not np.isfinite(v).all():
            v = None
        if v is None or self.came_v is None or dt > WAY_BACK_GAP_S:
            self.came = np.zeros(2)                             # nobody knows where it has been since
        else:
            self.came = self.came + (v + self.came_v) / 2.0 * dt    # from the farthest back it has been, on this line
        self.came_v = v
        ahead = (math.cos(yaw), math.sin(yaw))
        clear, aside = float(self.came @ ahead), float(ahead[0] * self.came[1] - ahead[1] * self.came[0])
        if clear < 0 or abs(aside) > WAY_BACK_WIDTH_M:
            self.came = np.zeros(2)
            clear = 0.0
        self.way_back = min(self.cfg.chase.back_limit or self.cfg.forward.limit, self._stops_within(clear))

    def _stops_within(self, clear_m: float) -> float:
        """The speed from which the drone stops within this distance: v * (delay + lag) + v^2 / (2 * accel)."""
        p = self.cfg.planner
        late = p.escape_accel * (p.delay_s + p.lag_s)
        return math.sqrt(late ** 2 + 2 * p.escape_accel * max(clear_m, 0.0)) - late

    @staticmethod
    def _say(text: str):
        try:
            print(f"WARNING: {text}", file=sys.stderr, flush=True)
        except (OSError, ValueError):
            pass

    def expected_azimuth(self, heading: float) -> Optional[float]:
        """Where the person is expected now, in radians right of the nose at this heading, also long after they were lost.
        None when nobody was followed since the pilot handed over."""
        return self.predictor.azimuth(heading)

    def reset(self):
        """Start afresh, for a new person."""
        self._lost()
        self.predictor.reset()

    def _lost(self):
        self.yaw.reset()
        self.climb.reset()
        self.forward.reset()
        self.motion.reset()
        self.turning.reset()
        self.turning_head.reset()
        self.box_away = 0.0
        self.box_motion.reset()
        self.head_motion.reset()
        self.turning_away = 0.0
        self.last_vx = self.sent_vx = 0.0
        self.was_held = False
        self.last_heading = None
        self.target_velocity = None
        self.ground_range_m = self.nearest_m = None
        self.plan_late, self.gap_m, self.coming = 0.0, None, None
        self.came, self.came_v, self.way_back = np.zeros(2), None, 0.0
        if self.planner is not None:
            self.planner.reset()

    def held(self):
        """Call this when zero speed was sent instead of this controller's command (no picture, or a safety
        hold). The next step then builds up from the speed the drone really has, not from the old command."""
        self.was_held = True

    def slowed(self, vx: float):
        """Call this when a slower forward speed went out than step() asked for, because something is in the way.
        The next step then speeds up or slows down from there."""
        self.last_vx = self.sent_vx = vx

    def _learn_head_scale(self, track: Track, frame_h: int, dt: float):
        """Compare the distance by the head with the distance by the box while the whole person can be seen.

        A height that reads 1 m too high makes the head say 11 m for somebody 8 m away. Nothing shows that while the
        box says 8. But when their legs go out of sight the box says 16, and then 11 is believed: the drone takes it
        for somebody hurrying away and follows, up to 3 m from them. It is only ever used to read nearer."""
        top, bottom = track.cy - track.h / 2.0, track.cy + track.h / 2.0
        if track.label != "person" or track.coasting or self.head_m is None or top <= 6 or bottom >= frame_h - 6:
            return
        now = min(max(self.box_m / max(self.head_m, 0.1), 0.4), 4.0)
        if self.head_seen_s == 0.0:
            self.box_to_head = now
        off = now / self.box_to_head
        self.legs_hidden = off > 1.35
        self.head_seen_s += dt
        learn_s = HEAD_LEARN_SLOW_S if off > 1.25 else HEAD_LEARN_S / 4.0 if off < 0.8 else HEAD_LEARN_S
        if off <= 1.25:
            learn_s = min(learn_s, max(self.head_seen_s, 0.1))      # an average at first, while little is known
        self.box_to_head += (now - self.box_to_head) * min(dt / learn_s, 1.0)
        self.head_scale = min(max(self.box_to_head, 0.5), 1.0)

    def _pace(self, by_head: float, rel, los: float, heading, drone_v, dt: float, measured: float) -> float:
        """The target's speed away from the drone, from two distances that go wrong in different ways.

        The angle to the head jumps when the drone tips, and the drone tips when it answers the jump. The size
        of the box hardly cares, but hidden legs shrink it as if the person walked away. So the box decides,
        inside what the head allows, now or with its jumps smoothed out."""
        def speed(motion, place, sigma):
            return float(motion.update(place, drone_v, dt, sigma) @ heading)
        box, slack = self.box_m * np.array([math.cos(los), math.sin(los)]), self.cfg.pace_slack
        steady = speed(self.head_motion, rel, max(0.06 * measured, 0.15))
        pace = min(max(speed(self.box_motion, box, max(0.06 * self.box_m, 0.15)), min(steady, by_head) - slack),
                   max(steady, by_head) + slack)
        if self.legs_hidden:
            pace = min(pace, steady, by_head)   # the box shrank because of what hides them, not because they left
        if steady < -COMING_CLOSER_MPS:
            # surely coming closer: back away by whichever says faster, and a little more, because this knows it later
            pace = min(pace, by_head) - slack
        # the same with quicker and noisier estimates, which only ever slow the drone: has the target turned back?
        quick_head = speed(self.turning_head, rel, max(0.03 * measured, 0.1))
        quick_box = speed(self.turning, box, max(0.03 * self.box_m, 0.1))
        self.turning_away = min(pace, max(quick_box, min(steady, quick_head) - slack))
        self.box_away = min(pace, quick_box)
        return pace

    def _top_speed(self) -> float:
        """The most the drone may fly forward now, in m/s.

        Two limits, and the lower one counts. The first is on the drone's speed: full speed only when the
        target is well beyond the wanted distance. The second is on the speed at which the gap closes, so a
        target that stops or turns back slows the drone at once, before it is near. It can be below zero:
        somebody who runs at the drone makes it back away.
        """
        c, top = self.cfg.chase, self.cfg.forward.limit
        if c.near_limit <= 0:
            return top
        gap = 0.0 if self.nearest_m is None else max(self.nearest_m - self.cfg.target_range_m, 0.0)
        closing = c.closing_limit + c.closing_per_m * gap
        # The box alone may stop the chase, because braking tips the drone and then the head says nothing true for a
        # moment. It may not send the drone backwards: legs that come back into sight look like a rush at the drone.
        return min(top, c.near_limit + c.limit_per_m * gap, self.turning_away + closing, max(self.box_away + closing, 0.0))

    def _distance(self, track: Track, b: Bearing, intr: Intrinsics, frame_h: int, attitude: Attitude,
                  alt_m: Optional[float]) -> tuple:
        """(distance to steer by, nearest the target may be, distance as measured), in metres along the ground.

        The last one is for estimating the target's own speed. The distance to steer by will not do: it can
        stand still at target_range_m while the drone closes in, which looks like a target moving along with
        the drone, and matching that speed would keep the drone going.

        A person's range comes from how tall their box is, so a person whose legs are hidden, or cut
        off by the edge of the picture, looks farther away than they are. The top of the head gives
        a second opinion that needs no legs: the flight controller knows the drone's height, so the
        angle down to the head gives the distance.

        The second opinion takes the ground to be level with the take-off point, so it may only make
        the drone more careful. It can stop it from closing in; it never makes it back away, because
        on a downhill slope that would send the drone backwards for no reason.
        """
        distance = self.box_m = ground_range(track.range_m, b)
        if track.label != "person":
            return distance, distance, distance             # a marker's size is exact, or it is not seen at all
        # The range takes the box as if it stood square in the middle of the picture. Looking down at somebody,
        # that reads too far; the angles to the head and the feet do not. Whichever says nearer counts.
        top, tilt = track.cy - track.h / 2.0, self.camera.tilt_down_deg
        head = pixel_bearing(track.cx, top, intr, tilt, attitude)
        feet = pixel_bearing(track.cx, track.cy + track.h / 2.0, intr, tilt, attitude)
        span = math.tan(feet.depression) - math.tan(head.depression)
        if span > 1e-3:
            distance = self.box_m = min(distance, track.range_m * track.h / intr.fy / span)
        nearest, self.head_m = distance, None
        if alt_m is not None:
            by_head = ground_distance_to_height(head.depression, alt_m - self.cfg.person_height_m)
            if by_head is not None:
                self.head_m = by_head
                nearest = min(nearest, self.head_scale * by_head)
        measured = nearest
        # 6 pixels: YOLO's box round a person who is cut off can stop up to 5 short of the edge
        if track.cy + track.h / 2.0 >= frame_h - 6 or top <= 6:
            # part of the person is outside the picture: whatever the numbers say, do not close in
            nearest = min(nearest, self.cfg.min_range_m - 0.01)
        return min(distance, max(nearest, self.cfg.target_range_m)), nearest, measured

    def measured_m(self, track: Track, b: Bearing, intr: Intrinsics, frame_h: int, attitude: Attitude,
                   alt_m: Optional[float]) -> float:
        """How far off a track stands, along the ground. Hidden legs do not make a person read farther off here."""
        return self._distance(track, b, intr, frame_h, attitude, alt_m)[2]

    def step(self, track: Optional[Track], frame_w: int, frame_h: int, dt: float,
             attitude: Attitude = LEVEL, intr: Optional[Intrinsics] = None,
             velocity: Optional[tuple] = None, alt_m: Optional[float] = None,
             heading_now: Optional[float] = None, age_s: float = 0.0, room=None) -> Command:
        """attitude: the drone's lean and heading when the picture was taken.
        velocity: the drone's own north, east, down speed from the flight controller, if known.
        alt_m: its height above the take-off point, if known.
        heading_now: its heading at this moment. The drone has kept turning since the picture, and
        turning by the old angle would overshoot.
        age_s: how old the picture is. The target has kept moving since, too.
        room: how far the drone may go before something is in its way (room_ahead_m, room_behind_m), if that is
        measured. Only the planner uses it, to slow down early. It is not what stops the drone, and it must be fresh."""
        self.plan_ms = None
        if self.planner is not None:
            if self.planner.sent:                    # whoever slowed the last command down has put that in sent_vx
                self.planner.sent[-1] = (self.planner.sent[-1][0], self.sent_vx)
            self.planner.clock += dt
        if track is None or track.coasting or track.range_m is None:
            self.predictor.unseen(None if velocity is None else np.array(velocity[:2], dtype=float), dt)
        if track is None:
            # no target: stop and hold position; the flight controller does the holding
            self._lost()
            self.bearing = self.ground_range_m = None
            return Command()

        # where the target is, as angles over level ground (the drone's own lean taken out)
        intr = intr or Intrinsics.from_config(self.camera, frame_w, frame_h)
        tilt = self.camera.tilt_down_deg
        b = pixel_bearing(track.cx, track.cy, intr, tilt, attitude)
        yaw_now = attitude.yaw if heading_now is None else heading_now
        b = Bearing(wrap(b.azimuth + attitude.yaw - yaw_now), b.elevation)
        self.bearing = b
        if self.planner is not None:
            self._look_back(velocity, yaw_now, dt)

        # loop 1, yaw: turn until the target is straight ahead
        yaw_rate = self.yaw.step(b.azimuth, dt)

        # loop 2, climb: hold the target at the wanted angle below the horizon

        wanted = tilt if self.cfg.target_depression_deg is None else self.cfg.target_depression_deg
        if self.cfg.hold_altitude:
            vz = 0.0
        else:
            vz = self.climb.step(b.depression - math.radians(wanted), dt)     # target low -> descend

        if track.coasting:
            # the position is a guess: keep pointing at it and do not chase it, but do not brake
            # hard either. A target that drops out for a few frames is usually still moving the
            # same way, and stopping dead puts the drone further behind every time it happens.
            fade = max(0.0, 1.0 - track.since_seen_s / max(self.cfg.coast_fade_s, 1e-3))
            # last_vx is left as it was before the gap, so a gap of any length fades from the same
            # speed. When the target comes back the speed builds up again from sent_vx: jumping
            # straight to the old speed tips the drone hard, which can throw the target out of
            # the picture again, and so on until it is lost.
            full = 0.0 if self.was_held else self.last_vx
            vx = full
            if self.target_velocity is not None and self.last_heading is not None:
                # never keep closing on a target that was itself coming towards the drone
                away = float(self.target_velocity @ self.last_heading)
                vx = min(vx, max(away, 0.0))
            vx *= fade
            if self.cfg.forward.slew > 0:
                # ease down to that at the normal rate, inside the fade: one missed picture of a person
                # standing still must not stop the drone dead
                vx = max(vx, min(full * fade, self.sent_vx - self.cfg.forward.slew * min(dt, 0.1)))
            if self.nearest_m is not None and self.nearest_m < self.cfg.min_range_m + 1.0:
                vx = min(vx, 0.0)
            if self.coming is not None and not self.was_held and velocity is not None and self.gap_m is not None:
                # somebody runs at the drone, and braking has tipped the camera over their head. They are still coming:
                # go on backing away, as far as the way it came reaches
                drone = velocity[0] * math.cos(yaw_now) + velocity[1] * math.sin(yaw_now)
                self.gap_m += (self.coming - drone) * dt
                if self.gap_m < self.cfg.planner.safe_m:
                    down = (self.cfg.chase.brake or self.cfg.forward.slew) * min(dt, 0.1)
                    vx = min(vx, max(-self.way_back, self.sent_vx - down))
            self.sent_vx = vx
            if self.planner is not None:
                self.planner.flown(vx)
            return Command(self.sent_vx, 0.0, 0.0, yaw_rate)

        # loop 3, forward: hold the distance (from the range if the detector gives one,
        # otherwise from how big the target looks)
        if track.range_m is not None:
            distance, self.nearest_m, measured = self._distance(track, b, intr, frame_h, attitude, alt_m)
            self._learn_head_scale(track, frame_h, dt)
            self.ground_range_m = distance
            range_error = distance - self.cfg.target_range_m               # metres, + = too far
        else:
            # no range: use apparent size. Half the wanted size means twice the wanted distance
            distance = measured = None
            self.ground_range_m = self.nearest_m = None
            frac = max(track.h / float(frame_h), 1e-3)
            range_error = (self.cfg.target_height_frac / frac - 1.0) * self.cfg.target_range_m
        vx = self.forward.step(range_error, dt)
        self.coming = None

        # feed-forward: add the target's own speed, so the drone keeps pace instead of trailing
        ff_forward, moving, speed_across = 0.0, False, 0.0
        if distance is not None and velocity is not None and self.cfg.feed_forward > 0:
            los = yaw_now + b.azimuth                                  # direction to the target, from north
            rel = measured * np.array([math.cos(los), math.sin(los)])
            drone_v = np.array(velocity[:2], dtype=float)
            v_t = self.motion.update(rel, drone_v, max(dt, 1e-3), max(0.06 * measured, 0.15))
            self.target_velocity = v_t
            self.predictor.seen(rel, drone_v, max(dt, 1e-3), max(0.06 * measured, 0.15))
            heading = np.array([math.cos(yaw_now), math.sin(yaw_now)])
            self.last_heading = heading
            pace = float(v_t @ heading)
            if self.cfg.pace_slack > 0:
                pace = self._pace(pace, rel, los, heading, drone_v, max(dt, 1e-3), measured)
                moving = self.planner is not None
            ff_forward = self.cfg.feed_forward * pace
            # the line of sight turns as the target moves across it: turn with it
            across = np.array([-math.sin(los), math.cos(los)])
            speed_across = float(v_t @ across)
            sight_rate = float((v_t - drone_v) @ across) / max(measured, 1.0)
            # and make up the angle it has turned since the picture was taken, as the yaw loop would
            yaw_rate += self.cfg.feed_forward * sight_rate * (1.0 + self.cfg.yaw.kp * age_s)
            yaw_rate = max(-self.cfg.yaw.limit, min(self.cfg.yaw.limit, yaw_rate))

        # last, the limits: top speed, turn before going forward, minimum range, acceleration
        chase = self.cfg.chase
        back = chase.back_limit or self.cfg.forward.limit
        if chase.back_near > 0 and self.nearest_m is not None:
            # nobody looks behind the drone: back away fast only from somebody who is really near
            back = min(back, chase.back_near + chase.back_per_m * max(self.cfg.target_range_m - self.nearest_m, 0.0))
        vx = max(-back, min(self._top_speed(), vx + ff_forward))
        if self.was_held and self.cfg.forward.slew > 0 and dt > 0:
            now = 0.0 if velocity is None else velocity[0] * math.cos(yaw_now) + velocity[1] * math.sin(yaw_now)
            self.sent_vx = max(min(self.sent_vx, 0.0), min(max(self.sent_vx, 0.0), now))
        if self.was_held and self.planner is not None:
            self.planner.sent.clear()
        # "forward" is along the nose: with the target well off to one side, turn first
        straight = max(math.cos(b.azimuth), 0.0)
        vx *= straight
        if moving:
            known = [getattr(room, side, None) for side in ("room_ahead_m", "room_behind_m")]
            known = [r if r is not None and math.isfinite(r) else None for r in known]
            plan = self._plan(vx, measured, pace, speed_across, float(drone_v @ heading), max(dt, 1e-3), age_s, known)
            if min(pace, self.turning_away) < -COMING_CLOSER_MPS:
                self.coming = min(pace, self.turning_away)
                plan = min(plan, vx)                 # somebody comes at it: whichever of the two gets away faster
            # the plan goes on from the last command, so straight limits it: multiplied in, it would count again each time
            vx = max(-max(back, self.way_back) * straight, min(self.cfg.forward.limit * straight, plan))
            if known[0] is not None:
                vx = min(vx, self._stops_within(known[0]))
            if known[1] is not None:
                vx = max(vx, -self._stops_within(known[1]))
        if self.nearest_m is not None and self.nearest_m < self.cfg.min_range_m:
            vx = min(vx, 0.0)                                               # never close in further
        if self.cfg.forward.slew > 0 and dt > 0:
            # an acceleration limit; dt can span a gap. Braking may be quicker than speeding up
            step = self.cfg.forward.slew * min(dt, 0.1)
            down = (chase.brake or self.cfg.forward.slew) * min(dt, 0.1)
            # stopping while it flies backward is braking too
            vx = max(self.sent_vx - down, min(max(self.sent_vx + step, min(self.sent_vx + down, 0.0)), vx))
        if measured is not None and measured < self.cfg.min_range_m:
            # really inside the minimum range: stop at once, whatever the acceleration limit. Not for a person who
            # is only cut off by the picture edge: that happens at 8 m in a gust, and braking hard there swings
            # the camera up and off them
            vx = min(vx, 0.0)
        self.was_held = False
        self.last_vx = self.sent_vx = vx
        if self.planner is not None:
            self.planner.flown(vx)
        return Command(vx, 0.0, vz, yaw_rate)
