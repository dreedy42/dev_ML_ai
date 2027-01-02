"""Plan the forward speed a few seconds ahead: model predictive control (MPC).

The normal controller looks at where the person is now. This one knows how late the drone answers a command, rolls
that forward about four seconds, and picks the speeds that work out best over that time. Only the first bit of the plan
is flown. With the next picture it plans again.

Every plan has two endings that share their beginning:
    expected    the person goes on as now and slowly comes to a stop. The drone should end up at the wanted distance.
    turned      the person turns round this moment and runs at the drone. The drone flies on with the first command,
                finds out reaction_s later and backs away as hard as it can. Even then they should stay safe_m away.
The first command must suit both, so the drone goes fast only where it can still get out of the way.

How the drone answers: a command works delay_s later, and then the speed closes the difference with time constant
lag_s. On the flights of January 1, 2027 that model was within 0.08 m/s (rms) of the real speed for 9 minutes.

The plan is a small quadratic program. It is solved with a fixed number of steps of ADMM, the method the OSQP solver
uses, so it takes the same time for every picture. All the large matrices are worked out once, at the start.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Optional

import numpy as np

from .config import PlannerConfig


def _runs(speed: float, to: float, accel: float, t: np.ndarray) -> np.ndarray:
    """How far somebody gets in t seconds who changes from one speed to another with this acceleration."""
    change = abs(to - speed) / accel
    early = np.minimum(t, change)
    return speed * early + math.copysign(0.5 * accel, to - speed) * early ** 2 + to * (t - early)


class Planner:
    def __init__(self, cfg: PlannerConfig, target_m: float, min_gap_m: float, top: float, back: float,
                 speed_up: float, brake: float):
        """top and back: most speed forward and backward, m/s. speed_up and brake: the most the command may change, m/s2."""
        self.cfg, self.target_m, self.min_gap_m = cfg, target_m, min_gap_m
        self.top, self.back, self.speed_up, self.brake = top, back, speed_up, brake
        self.escape = min(brake, cfg.escape_accel)  # m/s2: what it counts on when it has to get away
        self.sent = deque()                         # (when, what): the commands that are still on their way
        self.clock = 0.0                            # seconds, moved on by the controller
        n, h = cfg.steps, cfg.step_s
        self.shared = s = max(1, min(n - 1, round(cfg.reaction_s / h)))
        self.t = h * np.arange(1, n + 1)
        size = 2 * n - s                            # the expected commands, then those after finding out that they turned

        # a command that runs in a straight line from one value to the next, through the drone's lag: what each
        # of the values does to the speed and to the place at every later moment
        keep = math.exp(-h / cfg.lag_s)
        ramp = 1.0 - (1.0 - keep) * cfg.lag_s / h   # share of the new value reached at the end of a step
        from_old = 1.0 - keep - ramp
        speed = np.zeros((n, n + 2))                # columns: speed now, command now, the n commands planned
        place = np.zeros((n, n + 2))
        v, p = np.zeros(n + 2), np.zeros(n + 2)
        v[0] = 1.0
        for k in range(n):
            old, new = np.zeros(n + 2), np.zeros(n + 2)
            old[k + 1], new[k + 2] = 1.0, 1.0
            after = keep * v + from_old * old + ramp * new
            p = p + h * (old + new) / 2.0 - cfg.lag_s * (after - v)     # from lag * dv/dt = command - v
            v = after
            speed[k], place[k] = v, p
        self.free, self.place = place[:, :2], place[:, 2:]

        expected = np.eye(n, size)
        # before the drone finds out, it flies on with the first command. Were it free to plan to brake a moment later,
        # it would plan that again with every picture and never do it
        turned = np.zeros((n, size))
        turned[:s, 0] = 1.0
        turned[s:, n:] = np.eye(n - s)
        steps = np.eye(n) - np.eye(n, k=-1)
        self.go_expected, self.go_turned = self.place @ expected, self.place @ turned
        # the rows that have limits: commands, changes of command, and how far the drone goes, for both endings
        own = slice(s, None)
        self.A = A = np.vstack([expected, turned[own], steps @ expected, (steps @ turned)[own],
                                self.go_expected, self.go_turned])
        self.rows = np.cumsum([n, n - s, n, n - s, n, n])
        hard = self.rows[3]

        # the cost: distance off, speed different from the person's, and changing speed
        late = np.ones(n)
        late[-1] = cfg.end_weight
        self.w_place = self.go_expected.T * (late * cfg.distance_weight)
        self.w_speed = speed[:, 2:] @ expected
        self.speed_free = speed[:, :2]
        P = self.w_place @ self.go_expected + cfg.speed_weight * self.w_speed.T @ self.w_speed
        P += cfg.change_weight / h ** 2 * (steps @ expected).T @ (steps @ expected)
        P += 1e-3 * np.eye(size) + 1e-3 / h ** 2 * (steps @ turned).T @ (steps @ turned)
        self.first = expected[0]
        self.change = cfg.change_weight / h ** 2 * self.first + 1e-3 / h ** 2 * turned[0]
        # ADMM: rho is its step size for each row. A limit that cannot be kept gives way a little when it is soft
        self.rho = np.where(np.arange(len(A)) < hard, cfg.rho, cfg.rho_place)
        self.inverse = np.linalg.inv(2.0 * P + (A.T * self.rho) @ A)
        self.pull = self.inverse @ A.T
        self.pull *= self.rho                       # the sums below count y in units of rho
        self.mix = A @ self.pull
        soft = np.where(np.arange(len(A)) < hard, 1e9, cfg.safe_weight)
        self.give = soft / (soft + self.rho)
        self.reset()

    def reset(self):
        self.sent.clear()
        self.z = np.zeros(len(self.A))
        self.y = np.zeros(len(self.A))
        self.fast = 0.0                             # how fast the person has been lately
        self.plan = None                            # the commands of the expected ending, for the log and the tests
        self.turned_nearest_m: Optional[float] = None

    def flown(self, vx: float):
        """Call this for every command that went out, this planner's or not: it is still on its way to the motors.
        clock must have been moved on to now."""
        if self.sent and self.sent[-1][0] == self.clock:
            self.sent.pop()
        self.sent.append((self.clock, vx))
        while len(self.sent) > 1 and self.sent[1][0] < self.clock - self.cfg.delay_s:
            self.sent.popleft()

    def _when_it_works(self, v: float, now: float) -> tuple:
        """(how far it gets, its speed) by the time a command sent now starts to work."""
        cfg, place = self.cfg, 0.0
        if not self.sent:
            keep = math.exp(-cfg.delay_s / cfg.lag_s)
            return now * cfg.delay_s + (v - now) * cfg.lag_s * (1 - keep), now + (v - now) * keep
        t0 = self.clock - cfg.delay_s
        for i, (t, u) in enumerate(self.sent):
            end = self.sent[i + 1][0] if i + 1 < len(self.sent) else self.clock
            length = end - (max(t, t0) if i else t0)     # before the oldest one is not known: take it as the same
            if length <= 0:
                continue
            keep = math.exp(-length / cfg.lag_s)
            place += u * length + (v - u) * cfg.lag_s * (1 - keep)
            v = u + (v - u) * keep
        return place, v

    def step(self, gap_m: float, nearest_m: float, away: float, away_least: float, v: float, now: float, dt: float,
             room_ahead_m: Optional[float] = None, room_behind_m: Optional[float] = None, across: float = 0.0) -> float:
        """The forward speed to ask for now, in m/s.

        gap_m: how far off the person is, to hold the distance by. nearest_m: the nearest they can be, to stay safe by.
        away: their speed away from the drone. away_least: the same by an estimate that is quicker to see them turn back.
        v: the drone's forward speed. now: the speed last asked for. dt: how long until the next one.
        room_ahead_m, room_behind_m: how far the drone may go before something is in its way. None: not known.
        across: the person's speed to the side. It only counts for how fast they could come if they turned."""
        cfg, n, s, t = self.cfg, self.cfg.steps, self.shared, self.t
        gone, v1 = self._when_it_works(v, now)
        start = np.array([v1, now])
        drift = gone + self.free @ start            # where the drone goes if every planned command were zero
        later = t + cfg.delay_s

        # where the person will be, counted from where the drone is now
        stop = cfg.person_stops_s if away > 0 else cfg.rush_stops_s
        fade = np.exp(-later / stop)
        person = gap_m + away * stop * (1.0 - fade)
        # a runner comes back faster than a walker, and somebody who ran a moment ago still is a runner
        self.fast = max(math.hypot(away, across), self.fast * math.exp(-dt / cfg.runner_s))
        rush = min(cfg.person_runs, max(cfg.still_runs + cfg.run_share * self.fast, 0.0))
        turned = nearest_m + _runs(away_least, min(-rush, away_least), cfg.person_turns, later)

        # How near they may come if they turn. Where they stand, they may already be too near for that: then it is
        # no reason to back off from somebody who has done nothing, only to go no nearer.
        slowest = max(now - self.brake * cfg.step_s, 0.0) if now > 0 else min(now + self.brake * cfg.step_s, 0.0)
        flee = np.maximum(slowest - self.escape * np.maximum(t - t[s - 1], 0.0), -self.back)
        best = drift + self.place @ flee
        left = float(np.min(turned - best))
        safe = min(cfg.safe_m, left)

        # a dead zone, so that noise in the distance does not move a drone that is where it should be
        off = gap_m - self.target_m
        aim = self.target_m + max(-cfg.deadband_m, min(cfg.deadband_m, off))
        want = person - aim - drift
        match = away * fade - self.speed_free @ start
        q = -2.0 * (self.w_place @ want + cfg.speed_weight * self.w_speed.T @ match + self.change * now)

        lo, hi = np.full(len(self.A), -np.inf), np.full(len(self.A), np.inf)
        r = self.rows
        lo[:r[1]], hi[:r[1]] = -self.back, self.top
        h = cfg.step_s
        lo[r[1]:r[3]], hi[r[1]:r[3]] = -self.brake * h, self.speed_up * h
        lo[r[1]] += now
        hi[r[1]] += now
        if now < 0:                                 # stopping while it flies backward is braking too
            hi[r[1]:r[3]] = self.brake * h
            hi[r[1]] += now
        lo[r[2]:r[3]] = -self.escape * h
        ahead = np.inf if room_ahead_m is None else max(room_ahead_m, 0.0)
        behind = np.inf if room_behind_m is None else max(room_behind_m, 0.0)
        lo[r[3]:] = np.tile(-behind - drift, 2)
        hi[r[3]:r[4]] = np.minimum(ahead, person - min(self.min_gap_m, gap_m)) - drift
        hi[r[4]:] = np.minimum(ahead, turned - safe) - drift
        hi = np.maximum(hi, lo)

        # the plan for the last picture is a good first guess for this one
        y, mix, give = self.y, self.mix, self.give
        base = -(self.A @ (self.inverse @ q))
        go = self.z - y
        seek, over = np.empty_like(y), np.empty_like(y)         # filled again each time: making new ones costs time
        for _ in range(cfg.iterations):
            np.dot(mix, go, out=seek)
            seek += base
            seek += y
            np.maximum(seek, lo, out=over)
            np.minimum(over, hi, out=over)
            np.subtract(seek, over, out=over)       # how far beyond its limit each row is
            y = np.multiply(over, give, out=y)
            np.subtract(seek, y, out=go)
            go -= y
        if not np.isfinite(y).all():
            raise FloatingPointError("the plan did not work out")
        self.z, self.y = seek - y, y
        x = self.pull @ go - self.inverse @ q
        self.plan = x[:n]
        self.turned_nearest_m = float(np.min(turned - drift - self.go_turned @ x))
        first = max(now + lo[r[1]] - now, min(hi[r[1]], float(x[0])))
        return max(-self.back, min(self.top, now + (first - now) * min(dt / h, 1.0)))
