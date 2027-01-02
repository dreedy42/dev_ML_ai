"""Stay out of walls, trees and other things: how much room there is, and how fast the drone may fly into it.

    camera picture -> depth network (AI HAT) -> Sight -> SpaceMap -> Room -> Guard -> command

    Sight      turns the network's answer into metres, for everything at the drone's own height
    SpaceMap   remembers, seen from above, where something stands and where it is free. That is also how the
               drone knows about a wall behind it: only if the camera has looked there before
    Guard      the last check before a command goes out. Along the nose it only ever makes the drone slower. Sideways it
               moves away, slowly, from what stands close beside it. It never goes round anything

What it cannot do. One camera does not measure distance, the network guesses it from how things look:
  * near things are placed right or too near nine times in ten, trees and bare branches less often, and now and then it
    sees something near where nothing is. Take thin wire and glass as not seen at all
  * it sees nothing behind or beside the camera, so the drone can still back into what it has never looked at
  * it does not stop wind, a climb or a descent from pushing the drone into something
It is a second pair of eyes. The pilot is the first. Anything that measures real distances (a lidar) can feed the
same map through SpaceMap.add().

The network says "nearer" and "farther", not metres. The ground gives the scale: the flight controller knows the
drone's height and lean, so for every pixel that shows ground the real distance is known.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Optional

import numpy as np

from .camera import Intrinsics
from .config import ObstacleConfig
from .controller import Command
from .geometry import Attitude, body_from_camera, level_from_body

ROWS, COLS = 64, 80                 # the network's answer is averaged down to this
THIN_CELLS = 5                      # up to 4 cells wide is thin: 32 of the 640 pixels
THIN_ABOVE = 0.05                   # thin things are looked for down to 3 degrees below the horizon. Lower there is grass and gravel
GROUND_BELOW = 0.38                 # ground is looked for where the sight line drops this much per metre (22 degrees)
GROUND_FIT = 0.2                    # a pixel within this share of the line agrees with it
FORGET_S = 30.0                     # a height error that seems to shrink is believed this slowly
LOWEST_M = 1.2                      # a corrected height is never lower than this: under 1 m nothing can be measured
MAX_OFFSET = 0.08                   # 1/m
LOOSEST_FIT = 0.08                  # worse than this and the picture's own scale is not used
SCALE_KEEP = 0.05                   # how fast the remembered scale follows
SCALE_TILT = 0.7                    # how much the scale grows per radian that the camera points further down. Measured: 1.8
                                    # (pictures level and 14 degrees down); less of it errs towards seeing things too near
LOW_THINGS = 0.6                    # what lies deeper below the drone than this share of its height is ground or flown over


@dataclass
class Room:
    """How far the drone's centre may still move along its heading, in metres, with the margin already taken off.

    None means "not measured". It never means "free"."""
    room_ahead_m: Optional[float] = None
    room_behind_m: Optional[float] = None
    t: float = -1e9                 # when the newest picture behind this was taken, on the camera's clock


def fit_ground(q: np.ndarray, w: np.ndarray, rng) -> Optional[tuple]:
    """(a, b, error): w = a * q + b for most of the pixels, whatever stands on the ground ignored.

    q is the network's answer, w the inverse depth the ground would have there. Not a plain least-squares line,
    because that would be pulled along by every object in the picture."""
    far = w <= np.median(w)
    near_i, far_i = np.flatnonzero(~far), np.flatnonzero(far)
    if len(near_i) < 30 or len(far_i) < 30:
        return None
    i, j = rng.choice(near_i, 128), rng.choice(far_i, 128)
    dq = q[i] - q[j]
    ok = dq > 1e-6
    a = (w[i] - w[j])[ok] / dq[ok]
    b = w[i][ok] - a * q[i][ok]
    ok = (a > 0) & (np.abs(b) <= MAX_OFFSET)
    some = np.maximum(q[i[:32]], 1e-6)
    a, b = np.r_[a[ok], w[i[:32]] / some], np.r_[b[ok], np.zeros(32)]       # always also try lines through zero
    thin = slice(None, None, max(1, len(q) // 300))
    off = (a[:, None] * q[thin] + b[:, None]) / w[thin] - 1.0
    k = int(np.argmax(np.maximum(0.0, 1.0 - (off / GROUND_FIT) ** 2).sum(1)))
    a, b = float(a[k]), float(b[k])
    for _ in range(2):
        use = np.abs((a * q + b) / w - 1.0) < GROUND_FIT
        if use.sum() < 30:
            return None
        x, y = q[use] / w[use], 1.0 / w[use]
        xx, xy, yy = float(x @ x), float(x @ y), float(y @ y)
        det = xx * yy - xy * xy
        if det > 1e-9 * xx * yy:
            a, b = (yy * float(x.sum()) - xy * float(y.sum())) / det, (xx * float(y.sum()) - xy * float(x.sum())) / det
        if det <= 1e-9 * xx * yy or a <= 0 or abs(b) > MAX_OFFSET:
            b = max(-MAX_OFFSET, min(MAX_OFFSET, b))
            a = (float(x.sum()) - b * xy) / xx
    return (a, b, float(np.median(np.abs((a * q + b) / w - 1.0)))) if a > 0 else None


def thin(q: np.ndarray) -> np.ndarray:
    """How much every cell stands out from what is left and right of it, where that is narrower than THIN_CELLS cells.

    A pole fills only part of a cell, and the cell then reads somewhere between the pole and what is behind it: much too far."""
    n = THIN_CELLS // 2
    table = q.reshape(ROWS, COLS)

    def spread(x, pick, fill):
        wide = np.pad(x, ((0, 0), (n, n)), constant_values=fill)
        return pick.reduce([wide[:, k:k + COLS] for k in range(2 * n + 1)])
    wide_things = spread(spread(table, np.minimum, np.inf), np.maximum, -np.inf)
    return (table - wide_things).ravel()


class Sight:
    """Distances to what is at the drone's height, from one answer of the depth network."""

    def __init__(self, cfg: ObstacleConfig, intr: Intrinsics, width: int, height: int, tilt_down_deg: float):
        self.cfg = cfg
        self.px = (np.arange(COLS) + 0.5) * width / COLS
        self.py = (np.arange(ROWS) + 0.5) * height / ROWS
        rays = np.array([[*intr.normalize(float(u), float(v)), 1.0] for v in self.py for u in self.px])
        # towards the corners the lens formula stops being true
        u, v = np.meshgrid(self.px, self.py)
        back = np.array([intr.pixel(x, y) for x, y, _ in rays])
        self.usable = (np.hypot(back[:, 0] - u.ravel(), back[:, 1] - v.ravel()) < 4.0)
        self.rays = (rays @ body_from_camera(tilt_down_deg).T).astype(np.float32)
        self.middle = body_from_camera(tilt_down_deg) @ np.array([0.0, 0.0, 1.0])       # where the camera points
        self.scale: Optional[float] = None          # remembered: height * (drop of the sight line) / answer, for a level camera
        self.error: Optional[float] = None          # of the last ground fit, for the log
        self.rng = np.random.default_rng(0)

    def look(self, answer: np.ndarray, att: Attitude, height_m: Optional[float], person: Optional[tuple] = None):
        """(azimuth, distance) of the nearest thing in every column of the picture, or None when not measured.

        azimuth is in radians right of the nose. distance is along the ground, inf where nothing is near.
        person is the box (x0, y0, x1, y1) of whoever is being followed: they are not an obstacle."""
        if height_m is None or height_m < 1.0:
            return None
        q = answer.reshape(-1).astype(np.float32)
        if not np.isfinite(q).all():
            return None
        d = self.rays @ level_from_body(att).T.astype(np.float32)
        ground = self.usable & (d[:, 2] > GROUND_BELOW)
        q_ground, drop = q[ground], d[ground, 2]
        fit = fit_ground(q_ground, drop / height_m, self.rng) if ground.sum() >= 150 else None
        self.error = None if fit is None else fit[2]
        good = fit is not None and fit[2] < LOOSEST_FIT
        # the network hardly notices how far down the camera points, so the scale has to be told
        ahead = self.middle @ level_from_body(att).T
        tilt = math.exp(SCALE_TILT * math.asin(max(-1.0, min(1.0, float(ahead[2])))))
        q = q + self.cfg.thin_gain * thin(q) * (d[:, 2] < THIN_ABOVE)      # not for the ground, which was fitted first
        inverse = []
        if good:
            inverse.append(fit[0] * q + fit[1])
            now = float(np.median(drop / np.maximum(q_ground, 1e-6))) / tilt
            self.scale = now if self.scale is None else self.scale + SCALE_KEEP * (now - self.scale)
        if self.scale is not None and self.scale > 0:
            # Close to a wall there is no ground in the picture, and the wall is taken for it. The network answers as
            # if it always hung at the same height, so the scale from before still holds. The nearer answer counts.
            inverse.append(self.scale * tilt * q / height_m)
        if not inverse:
            return None
        depth = 1.0 / np.maximum(np.max(inverse, axis=0), 1.0 / 100.0)
        flat = np.hypot(d[:, 0], d[:, 1])
        seen = flat * depth                                     # along the ground, as the network has it
        c = self.cfg
        # the network pulls everything towards a middle distance: near things read too far. See ObstacleConfig
        metres = height_m * (seen / (c.squash_gain * height_m)) ** (1.0 / c.squash_power)
        metres = np.minimum(metres, seen) if c.squash_power < 1.0 else metres
        slope = d[:, 2] / np.maximum(flat, 1e-6)
        solid = self.usable & (np.abs(slope * metres) < c.band_m) & (slope * seen < LOW_THINGS * height_m)
        if person is not None:
            x0, y0, x1, y1 = person
            dx, dy = 0.2 * (x1 - x0) + 8.0, 0.1 * (y1 - y0) + 8.0
            solid &= ~np.outer((self.py > y0 - dy) & (self.py < y1 + dy), (self.px > x0 - dx) & (self.px < x1 + dx)).ravel()
        table = np.where(solid, metres, np.inf).reshape(ROWS, COLS)
        rows = np.argpartition(table, 2, axis=0)[2]             # the third nearest: one odd cell is not a wall
        cols = np.arange(COLS)
        at = rows * COLS + cols
        level = np.argmin(np.where(self.usable, np.abs(slope), np.inf).reshape(ROWS, COLS), axis=0) * COLS + cols
        near = table[rows, cols]
        at = np.where(np.isfinite(near), at, level)
        keep = self.usable[at]
        if person is not None:
            # where the person hides what is straight behind them, nothing found does not mean nothing there
            y = self.py[level // COLS]
            keep &= np.isfinite(near) | ~((self.px > x0) & (self.px < x1) & (y > y0) & (y < y1))
        return np.arctan2(d[at, 1], d[at, 0])[keep], near[keep]


class SpaceMap:
    """What stands where, seen from above: a square of small cells around the drone that moves along with it.

    Each look makes the cells where something was seen more certain and the cells in front of it less. Positions come
    from the drone's own speed, which drifts, so what has not been seen for a while is forgotten."""
    CELL_M = 0.4
    CELLS = 80                      # 32 m across
    HIT, FREE, MOST, LEAST, SURE = 1.0, 0.35, 4.0, -2.0, 1.5
    SPREAD = (0.88, 1.0, 1.12)

    def __init__(self, cfg: ObstacleConfig):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.score = np.zeros((self.CELLS, self.CELLS), np.float32)
        self.seen_at = np.full((self.CELLS, self.CELLS), -1e9)
        self.corner: Optional[np.ndarray] = None    # which cell of the world is at the edge of the square

    def _move(self, drone: np.ndarray):
        """Keep the drone in the middle: wipe the rows and columns that now stand for new ground."""
        want = np.floor(drone / self.CELL_M).astype(int) - self.CELLS // 2
        if self.corner is None or np.abs(want - self.corner).max() >= self.CELLS:
            self.reset()
        else:
            for axis in (0, 1):
                step = int(want[axis] - self.corner[axis])
                first = self.corner[axis] + (self.CELLS if step > 0 else step)
                gone = np.arange(first, first + abs(step)) % self.CELLS
                if axis == 0:
                    self.score[gone], self.seen_at[gone] = 0.0, -1e9
                else:
                    self.score[:, gone], self.seen_at[:, gone] = 0.0, -1e9
        self.corner = want

    def add(self, drone: np.ndarray, heading: float, azimuth: np.ndarray, distance: np.ndarray, t: float):
        """One look around from where the drone was: directions right of the nose, and metres (inf: nothing near)."""
        self._move(drone)
        way = heading + np.asarray(azimuth)
        far = np.asarray(distance, dtype=float)
        unit = np.stack([np.cos(way), np.sin(way)], 1)
        hit = far <= self.cfg.range_m
        # free up to a little before what was seen
        steps = np.arange(0.5, self.cfg.range_m, self.CELL_M)
        open_to = np.minimum(far, self.cfg.range_m) * (1.0 - self.cfg.unsure) - self.CELL_M
        ray, step = np.nonzero(steps[None, :] < open_to[:, None])
        free = self._cells(drone + unit[ray] * steps[step][:, None])
        # a little nearer and farther too: two looks at a thin pole seldom give the very same distance
        full = np.concatenate([self._cells(drone + unit[hit] * (far[hit] * k)[:, None]) for k in self.SPREAD])
        mark = np.zeros((self.CELLS, self.CELLS), np.int8)
        mark[free[:, 0], free[:, 1]] = 1
        mark[full[:, 0], full[:, 1]] = 2
        self.score = np.clip(self.score + self.HIT * (mark == 2) - self.FREE * (mark == 1), self.LEAST, self.MOST)
        self.seen_at[mark == 2] = t

    def _cells(self, places: np.ndarray) -> np.ndarray:
        return np.floor(places / self.CELL_M).astype(int) % self.CELLS

    def known(self, place: np.ndarray) -> bool:
        """Whether this spot has been looked at or flown through."""
        row, col = np.floor(np.asarray(place) / self.CELL_M).astype(int) % self.CELLS
        return bool(self.score[row, col] != 0.0)

    def flown(self, drone: np.ndarray):
        """The drone is here, so nothing else is."""
        row, col = np.floor(np.asarray(drone) / self.CELL_M).astype(int) % self.CELLS
        self.score[row, col] = self.LEAST

    def clear(self, place: np.ndarray, radius_m: float):
        """Forget what stands here: it is the person being followed, seen before they were locked on to."""
        r = int(math.ceil(radius_m / self.CELL_M))
        row, col = np.floor(np.asarray(place) / self.CELL_M).astype(int)
        self.score[np.ix_(np.arange(row - r, row + r + 1) % self.CELLS, np.arange(col - r, col + r + 1) % self.CELLS)] = -self.FREE

    def things(self, t: float) -> np.ndarray:
        """Middles of the cells that hold something, metres north and east."""
        if self.corner is None:
            return np.zeros((0, 2))
        r, c = np.nonzero((self.score >= self.SURE) & (t - self.seen_at < self.cfg.memory_s))
        cells = np.stack([r, c], 1)
        world = self.corner + (cells - self.corner) % self.CELLS
        return (world + 0.5) * self.CELL_M

    def nearest(self, drone: np.ndarray, way: float, t: float) -> Optional[float]:
        """Metres to the first thing in the drone's path in this direction; None when nothing is known there."""
        things = self.things(t) - drone
        along = things @ np.array([math.cos(way), math.sin(way)])
        across = np.abs(things @ np.array([-math.sin(way), math.cos(way)]))
        on = (across < self.cfg.half_width_m) & (along > 0.0)
        return float(along[on].min()) if on.any() else None

    def free(self, place: np.ndarray) -> bool:
        """Whether this spot has been looked at, and nothing was there."""
        row, col = np.floor(np.asarray(place) / self.CELL_M).astype(int) % self.CELLS
        return bool(self.score[row, col] < 0.0)


def top_speed(room_m: float, react_s: float, brake: float) -> float:
    """The fastest the drone may fly so that it can still stop within room_m."""
    room_m = max(room_m, 0.0)
    return math.sqrt((brake * react_s) ** 2 + 2.0 * brake * room_m) - brake * react_s


class Guard:
    """Keeps the map, and slows the drone down in front of what is in it."""

    def __init__(self, cfg: ObstacleConfig, intr: Intrinsics, width: int, height: int, tilt_down_deg: float, net):
        self.cfg = cfg
        self.net = net
        self.make_sight = lambda i, w, h: Sight(cfg, i, w, h, tilt_down_deg)
        self.sight = self.make_sight(intr, width, height)
        self.too_high = 0.0                         # metres the flight controller's height reads too high, by the camera
        self.t_height: Optional[float] = None
        self.height_m: Optional[float] = None       # the height the distances are measured with
        self.map = SpaceMap(cfg)
        self.asked: Optional[tuple] = None          # what belongs to the picture the network is busy with
        self.begun = False                          # a picture has gone to the network, update() has not come yet
        self.t_look = -1e9
        self.count = 0
        self.failed = 0                             # pictures the network gave no answer for
        self.puzzled = False                        # the newest answer could not be turned into metres
        self.room = Room()
        self.blind_m = 0.0                          # how far it has backed into what it has not seen
        self.place: Optional[np.ndarray] = None
        self.slowing = False                        # the last command was cut because of something in the way
        self.push = 0.0                             # m/s to the right, away from what stands beside it
        self.pushing = False                        # the last command had that in it

    def resized(self, intr: Intrinsics, width: int, height: int):
        self.sight = self.make_sight(intr, width, height)

    def start(self, frame):
        """Call as soon as the people have been found in this picture, and update() for the same one later on.

        The chip is then busy while the loop works out where to fly, not while the next picture waits for it."""
        from .hailo import ChipError
        self.count += 1
        if self.asked is not None or self.begun or self.count < self.cfg.every_n:
            return
        self.count = 0
        try:
            self.net.start(frame)
            self.begun = True
        except ChipError:
            self.failed += 1

    def update(self, t: float, att: Attitude, height_m: Optional[float], drone: np.ndarray, heading: float,
               person: Optional[tuple] = None, person_at: Optional[np.ndarray] = None,
               reads_high_m: Optional[float] = None) -> Room:
        """Call once per picture, after start(). Never waits for the network.

        person is the box of whoever is followed, person_at where they stand, in the same metres as drone.
        reads_high_m is how much too high height_m is by the camera (height.py), None when it cannot tell."""
        from .hailo import ChipError
        height_m = self.height_m = self._true_height(t, height_m, reads_high_m)
        try:
            answer = None if self.begun else self.net.ready()
            if answer is not None and self.asked is not None:
                t_pic, lean, high, place, box = self.asked
                self.asked = None
                found = self.sight.look(answer, lean, high, box)
                if found is not None:
                    self.map.add(place, lean.yaw, *found, t_pic)
                    self.t_look = t_pic
                self.puzzled = found is None and high is not None
        except ChipError:
            self.asked = None
            self.begun = False
            self.failed += 1
        if self.begun:                              # the picture start() sent off is this one
            self.asked, self.begun = (t, att, height_m, drone.copy(), person), False
        if person_at is not None and self.map.corner is not None:
            self.map.clear(person_at, 0.8)
        margin = self.cfg.margin_m
        room = Room(t=self.t_look)
        if t - self.t_look <= self.cfg.max_age_s:
            ahead = self.map.nearest(drone, heading, t)
            room.room_ahead_m = max((self.cfg.range_m if ahead is None else ahead) - margin, 0.0)
        behind = self.map.nearest(drone, heading + math.pi, t)
        room.room_behind_m = None if behind is None else max(behind - margin, 0.0)
        if self.cfg.back_blind_m > 0:
            blind = self._blind_room(drone, heading)
            room.room_behind_m = blind if room.room_behind_m is None else min(blind, room.room_behind_m)
        self.room = room
        self.push = self._sideways(t, drone, heading)
        return room

    def _true_height(self, t: float, height_m: Optional[float], reads_high_m: Optional[float]) -> Optional[float]:
        """The height to measure with: all distances grow with it, and air pressure drifts.

        Only ever lower than the reading, so a mistake makes the drone brake early. Hidden legs make the camera's height too
        high, never too low: so a growing error is believed at once, a shrinking one slowly, and with nobody in view the last one stays."""
        dt = 0.0 if self.t_height is None else min(max(t - self.t_height, 0.0), 0.2)
        self.t_height = t
        if reads_high_m is not None:
            off = max(reads_high_m, 0.0)
            self.too_high = off if off > self.too_high else self.too_high + (off - self.too_high) * dt / FORGET_S
        return None if height_m is None else max(height_m - self.too_high, min(height_m, LOWEST_M))

    def _blind_room(self, drone: np.ndarray, heading: float) -> float:
        """How far it may still back away when only back_blind_m of that may be unseen."""
        back = -np.array([math.cos(heading), math.sin(heading)])
        if self.map.corner is None:
            return self.cfg.back_blind_m
        moved = 0.0 if self.place is None else float((drone - self.place) @ back)
        self.place = drone.copy()
        if self.blind_m > 0.0 or not self.map.known(drone):
            self.blind_m = max(self.blind_m + moved, 0.0)       # going forward again gives it back
        self.map.flown(drone)
        clear = 0.0
        while self.blind_m == 0.0 and clear < self.cfg.range_m and self.map.known(drone + back * (clear + self.map.CELL_M)):
            clear += self.map.CELL_M
        return max(clear + self.cfg.back_blind_m - self.blind_m, 0.0)

    def fresh_room(self, t: float) -> Optional[Room]:
        """The room of the picture before, or None when the last look is too long ago. Planner input only: limit() still rules."""
        return self.room if t - self.t_look <= self.cfg.max_age_s else None

    def _sideways(self, t: float, drone: np.ndarray, heading: float) -> float:
        """Speed to the right that takes the drone away from what stands beside it, 0 when nothing does.

        Only over ground that has been seen to be free, and to the middle when something stands on both sides."""
        c = self.cfg
        if c.side_speed <= 0 or self.map.corner is None:
            return 0.0
        nose, right = np.array([math.cos(heading), math.sin(heading)]), np.array([-math.sin(heading), math.cos(heading)])
        off = self.map.things(t) - drone
        across = (off @ right)[np.abs(off @ nose) < c.side_m]
        gap = [min(np.abs(across[across * s > 0]), default=math.inf) for s in (1.0, -1.0)]      # right, left
        if min(gap) >= c.side_m:
            return 0.0
        way = 1.0 if gap[1] < gap[0] else -1.0
        short = (c.side_m - min(gap)) if max(gap) >= 2.0 * c.side_m else min((max(gap) - min(gap)) / 2.0, c.side_m)
        if not all(self.map.free(drone + right * way * s) for s in (self.map.CELL_M, 2 * self.map.CELL_M, 3 * self.map.CELL_M)):
            return 0.0
        return way * min(c.side_speed, short)

    def limit(self, cmd: Command) -> Command:
        """The same command, slower if it would not be able to stop in time, and away from what is close beside it."""
        c = self.cfg
        if self.room.room_ahead_m is not None:
            ahead = top_speed(self.room.room_ahead_m, c.react_s, c.brake)
        else:
            # no ground to be seen from up here, and never any before: most likely something fills the picture
            ahead = 0.0 if self.puzzled else c.blind_speed
        behind = (math.inf if self.room.room_behind_m is None
                  else top_speed(self.room.room_behind_m, c.react_s, c.brake))
        vx = max(-behind, min(ahead, cmd.vx))
        vy = cmd.vy if cmd.is_zero or self.push == 0.0 else self.push        # told to stay put, it stays put
        self.slowing = abs(vx - cmd.vx) > 0.02
        self.pushing = vy != cmd.vy
        return replace(cmd, vx=vx, vy=vy) if self.slowing or self.pushing else cmd

    def close(self):
        self.net.close()


def make_depth(cfg: ObstacleConfig, hailo):
    from .hailo import HailoDepth
    return HailoDepth(cfg.model)
