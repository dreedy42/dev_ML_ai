"""What the drone should be doing right now, on top of the follow controller.

    IDLE      not in GUIDED: compute and log, nothing is sent anyway
    WAITING   in GUIDED, no target locked yet: hold still
    FOLLOW    target locked: the follow controller drives
    SEARCH    target lost a moment ago: stay in place and turn towards where it was last seen. If that
              was nearly straight ahead, wait a moment first: a gust has probably tipped the camera
              off it, and turning away would only make sure of losing it. With behaviour.search_round it
              then turns all the way round on the spot, for as long as re-ID can still take them back
    HOLD      gave up, battery low, link lost, height unknown or below 1 m: hold still and leave it to the pilot

Limits applied to every command, whatever the state:
    never descend below behaviour.min_alt_m, never climb above behaviour.max_alt_m.

A low battery is latched: once the charge falls below battery_min_pct, or the pack stays below
battery_min_v for battery_low_s, the drone holds until
the pilot takes it out of GUIDED, even if the reading creeps back up. A battery reading recovers
a little when the load drops, and that must not restart the follow.

It still never arms, takes off, lands or changes the flight mode. When it stops following,
it sends zero velocity, and ArduPilot in GUIDED holds the position.
"""
from __future__ import annotations

import math
import sys
from collections import deque
from dataclasses import dataclass, replace
from typing import Optional

from .config import BehaviourConfig
from .controller import Command

IDLE, WAITING, FOLLOW, SEARCH, HOLD = "IDLE", "WAITING", "FOLLOW", "SEARCH", "HOLD"
JUST_NOW_S = 1.5                 # how near the target came in this time before the loss says whether it went past the drone
NO_TAKE_OFF_M = 1.0              # handed over at this height or lower, the drone holds still


@dataclass
class VehicleState:
    mode: str = "DRY-RUN"
    alt_m: Optional[float] = None
    battery_pct: Optional[float] = None
    link_ok: bool = True
    battery_v: Optional[float] = None
    attitude_ok: bool = True
    on_ground: bool = False

    @staticmethod
    def of(vehicle) -> "VehicleState":
        return VehicleState(vehicle.mode, getattr(vehicle, "alt_m", None),
                            getattr(vehicle, "battery_pct", None), getattr(vehicle, "link_ok", True),
                            getattr(vehicle, "battery_v", None), getattr(vehicle, "attitude_ok", True),
                            getattr(vehicle, "on_ground", False))


class Behaviour:
    def __init__(self, cfg: BehaviourConfig):
        self.cfg = cfg
        self.state = IDLE
        self.reason = ""
        self.last_mode = None
        self.lost_at: Optional[float] = None
        self.last_azimuth = 0.0          # where the target was last seen, radians right of the nose
        self.searched = 0.0              # how far the search has turned so far
        self.ranges = deque()            # (when, how far off the target was along the ground), the last moments before the loss
        self.way: Optional[float] = None    # which way round: 1 clockwise, -1 the other way
        self.turned = 0.0                # how far it has turned in this round, in the direction of the search
        self.turning = 0.0               # the turning speed asked for last
        self.heading: Optional[float] = None
        self.rest_until: Optional[float] = None     # a round is complete: look this way until then
        self.looked_at = {}              # somebody who may be the target -> since when it has been facing them
        self.battery_low = False         # latched until the pilot leaves GUIDED
        self.volts_low_since: Optional[float] = None
        self.paused: Optional[str] = None    # what it was doing before a gap in the telemetry
        self.no_volts_since: Optional[float] = None
        self.warned_no_volts = False

    def entered_guided(self, vehicle: VehicleState) -> bool:
        """True on the first frame after the pilot switches into GUIDED (or at start in dry run)."""
        guided_now = vehicle.mode in ("GUIDED", "DRY-RUN", "SIM")
        entered = guided_now and self.last_mode != vehicle.mode
        self.last_mode = vehicle.mode
        return entered

    def step(self, follow_cmd: Command, has_target: bool, gave_up: bool, azimuth: Optional[float],
             vehicle: VehicleState, t: float, dt: float, range_m: Optional[float] = None, can_return: bool = False,
             maybe: Optional[tuple] = None, heading: Optional[float] = None,
             expected: Optional[float] = None) -> Command:
        """range_m: the nearest the target may be. The others are for turning round to find it (search_round):
        can_return, whether it would still be taken back; maybe, (track number, radians right of the nose, whether
        they stand where it was lost) of somebody in view who may be it; heading, the drone's own, to know how far it
        has really turned;
        expected, where a lost target is predicted to be now, radians right of the nose: it faces that way first,
        for search_wait_s."""
        if azimuth is not None and has_target:
            self.last_azimuth = azimuth
            if range_m is not None:
                self.ranges.append((t, range_m))
            while self.ranges and t - self.ranges[0][0] > JUST_NOW_S:
                self.ranges.popleft()

        # Timed in every mode, so handing over with a low pack does not start the wait again.
        # A voltage that has gone missing is not a voltage that has recovered: the timer keeps running.
        if vehicle.battery_v is not None and vehicle.battery_v >= self.cfg.battery_min_v:
            self.volts_low_since = None
        elif vehicle.battery_v is not None and self.volts_low_since is None:
            self.volts_low_since = t

        self._check_voltage_arrives(vehicle, t)

        # 1. Not in GUIDED: the pilot is flying. Nothing this code says is sent anyway.
        if vehicle.mode not in ("GUIDED", "DRY-RUN", "SIM"):
            self._set(IDLE, f"mode {vehicle.mode}")
            self._found()
            self.paused = None
            self.battery_low = False         # the pilot has taken over: the latch is cleared
            return Command()
        # 2. Safety holds come before anything to do with the target.
        if not vehicle.link_ok:
            self.paused = self.paused or self.state
            self._set(HOLD, "no heartbeat from the flight controller")
            return Command()
        if vehicle.battery_pct is not None and vehicle.battery_pct < self.cfg.battery_min_pct:
            self.battery_low = True
        if self.volts_low_since is not None and t - self.volts_low_since >= self.cfg.battery_low_s:
            self.battery_low = True
        if self.battery_low:
            self._set(HOLD, "battery low, bring it home")
            return self.limit(Command(), vehicle)

        if vehicle.mode == "GUIDED" and vehicle.alt_m is None:
            # without a height the floor and ceiling below cannot work
            self.paused = self.paused or self.state
            self._set(HOLD, "no height from the flight controller")
            return Command()
        if vehicle.mode == "GUIDED" and not vehicle.attitude_ok:
            # without the lean and heading, neither the distance nor the direction can be trusted
            self.paused = self.paused or self.state
            self._set(HOLD, "no attitude from the flight controller")
            return self.limit(Command(), vehicle)
        if vehicle.mode == "GUIDED" and vehicle.alt_m <= NO_TAKE_OFF_M:
            # on the ground or just off it: following must never turn into a take-off, nor skim along the ground
            self.paused = self.paused or self.state
            self._set(HOLD, "below 1 m, take off by hand first")
            return Command()
        if self.paused is not None:              # the gap is over: carry on from where it was
            self.state, self.reason, self.paused = self.paused, "", None

        # 3. A target is locked: follow it, inside the height limits.
        if has_target:
            self._found()
            self._set(FOLLOW, "")
            return self.limit(follow_cmd, vehicle)

        if self.cfg.search_round and can_return and self.state in (FOLLOW, SEARCH, HOLD):
            if self.lost_at is None:
                self.lost_at = t
            if self.way is None:
                self.way = math.copysign(1.0, (self.last_azimuth if expected is None else expected) or 1.0)
            # the nearest of them: one view of somebody running under the drone can read too far off
            near = min((m for _t, m in self.ranges), default=math.inf) < self.cfg.search_near_m
            if near or gave_up or expected is not None:
                return self.limit(self._look_round(near, maybe, heading, expected, t, dt), vehicle)

        # 4. The target was being followed a moment ago: turn and look for it, for a while.
        if self.state in (FOLLOW, SEARCH) and not gave_up:
            if self.lost_at is None:
                self.lost_at = t
            if t - self.lost_at <= self.cfg.search_s and self.searched < 2 * math.pi:
                self._set(SEARCH, "target lost, looking")
                if self.searched >= math.radians(self.cfg.search_turn_deg):
                    return self.limit(Command(), vehicle)       # far enough: wait here for it to come back
                ahead = abs(self.last_azimuth) < math.radians(self.cfg.search_ahead_deg)
                if ahead and t - self.lost_at < self.cfg.search_wait_s:
                    return self.limit(Command(), vehicle)
                rate = math.copysign(self.cfg.search_yaw_rate, self.last_azimuth or 1.0)
                self.searched += abs(rate) * dt
                return self.limit(Command(0.0, 0.0, 0.0, rate), vehicle)
            self._set(HOLD, "target not found again")
            return self.limit(Command(), vehicle)
        # 5. Gave up, or nothing has been locked yet: hold still.
        if gave_up or self.state in (HOLD,):
            self._set(HOLD, self.reason or "target not found again")
            return self.limit(Command(), vehicle)
        self._set(WAITING, "no target locked")
        return self.limit(Command(), vehicle)

    def _look_round(self, near: bool, maybe: Optional[tuple], heading: Optional[float], expected: Optional[float],
                    t: float, dt: float) -> Command:
        """Turn on the spot: first to where they are predicted to be, then all the way round, starting on the side
        they went to. Stop for anybody who may be them."""
        self._set(SEARCH, "target lost, turning to find them")
        way = self.way
        if heading is None or self.heading is None:
            self.turned += way * self.turning * dt
        else:
            self.turned += way * math.remainder(heading - self.heading, 2 * math.pi)
        self.heading, self.turning = heading, 0.0
        if maybe is not None:
            number, azimuth, still_there = maybe
            # never turn away from somebody who stands where the target was lost, unless re-ID says it is somebody else
            if still_there or t - self.looked_at.setdefault(number, t) < self.cfg.search_look_s:
                rate = self.cfg.search_face_rate
                self.turning = max(-rate, min(rate, 2.0 * azimuth))
                return Command(0.0, 0.0, 0.0, self.turning)
        if expected is not None and t - self.lost_at < self.cfg.search_wait_s:
            # whoever goes behind something comes out where they were going, so keep that in the middle of the picture
            self.turned, rate = 0.0, self.cfg.search_face_rate
            self.turning = max(-rate, min(rate, 2.0 * expected))
            return Command(0.0, 0.0, 0.0, self.turning)
        ahead = abs(self.last_azimuth) < math.radians(self.cfg.search_ahead_deg)
        if ahead and not near and t - self.lost_at < self.cfg.search_wait_s:
            return Command()
        if self.turned >= 2 * math.pi:
            self.turned, self.rest_until = 0.0, t + self.cfg.search_pause_s
        if self.rest_until is not None and t < self.rest_until:
            return Command()
        self.turning = way * self.cfg.search_round_rate
        return Command(0.0, 0.0, 0.0, self.turning)

    def _found(self):
        """Nobody is being searched for (any more)."""
        self.lost_at, self.searched, self.turned, self.turning = None, 0.0, 0.0, 0.0
        self.heading = self.rest_until = self.way = None
        self.looked_at = {}

    def _check_voltage_arrives(self, vehicle: VehicleState, t: float):
        """Say so, once, when the low-voltage stop is switched on but no voltage ever comes in."""
        if (self.warned_no_volts or self.cfg.battery_min_v <= 0 or vehicle.battery_v is not None
                or vehicle.mode in ("DRY-RUN", "SIM")):
            self.no_volts_since = None
            return
        if self.no_volts_since is None:
            self.no_volts_since = t
        elif t - self.no_volts_since >= self.cfg.battery_low_s:
            self.warned_no_volts = True
            print("WARNING: no battery voltage from the flight controller, so following will NOT stop on a low "
                  "battery. Check BATT_MONITOR, or watch the battery yourself.", file=sys.stderr, flush=True)

    def limit(self, cmd: Command, vehicle: VehicleState) -> Command:
        """Keep a command inside the height limits."""
        if vehicle.alt_m is None:
            return cmd
        vz = cmd.vz
        if vehicle.alt_m <= self.cfg.min_alt_m:
            vz = min(vz, 0.0)              # z is down: no more descending
        # Refusing to descend is not enough: ArduPilot holds the height it was last asked for, which
        # may already be under the floor. Slow the descent as the floor nears, then climb back (the idea
        # is from ArduPilot's AC_Avoid and PX4's follow mode). Not below 1 m: following must never
        # turn into a take-off.
        if self.cfg.floor_climb_rate > 0 and vehicle.alt_m > NO_TAKE_OFF_M:
            room = vehicle.alt_m - self.cfg.min_alt_m - self.cfg.floor_margin_m
            vz = min(vz, max(room, -self.cfg.floor_climb_rate))
        if vehicle.alt_m >= self.cfg.max_alt_m:
            vz = max(vz, 0.0)
        if vehicle.on_ground:
            vz = max(vz, 0.0)              # never ask for a climb there, however high the reading has crept
        return replace(cmd, vz=vz)

    def _set(self, state: str, reason: str):
        self.state, self.reason = state, reason

    def reset(self):
        """Start afresh (the pilot has just switched into GUIDED). A low battery stays latched."""
        self.state, self.reason, self.paused = WAITING, "", None
        self.last_azimuth, self.ranges = 0.0, deque()
        self._found()
