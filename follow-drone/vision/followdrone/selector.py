"""Decide which track is THE target, and stay with it.

The tracker reports everything it can see. The drone must follow one of them and must not
swap to somebody else because they walked past. The selector:

    1. locks on to one track at the start (the one nearest the middle of the picture);
    2. returns that same track every frame for as long as it lives;
    3. when the track is lost, waits for the same target to come back. A new track is only
       accepted if it looks like the target did (see appearance.py), and not if two
       candidates look equally likely. A slower, smarter judge can be plugged in for those
       ties through `resolve`;
    4. keeps checking that the track it is following still looks like the target, and drops
       it if it has drifted on to somebody else;
    5. gives up after `reacquire_s`. It does not then pick a new person by itself: releasing
       the lock (the pilot switching into GUIDED again) is what starts a new lock.
"""
from __future__ import annotations

import math
from typing import Callable, List, Optional

import numpy as np

from .config import SelectorConfig
from .tracker import Track, overlap


class TargetSelector:
    def __init__(self, cfg: SelectorConfig, appearance=None,
                 resolve: Optional[Callable[[object, List[Track], Optional[np.ndarray]], Optional[int]]] = None):
        self.cfg = cfg
        self.appearance = appearance
        self.resolve = resolve          # called with (frame, candidates, template) when the choice is a tie
        self.release()

    def release(self):
        """Forget the target. The next suitable track becomes the new one."""
        self.locked_id: Optional[int] = None    # the track being followed now
        self.seeking = False                    # True: there is a target, but no track for it at the moment
        self.template: Optional[np.ndarray] = None      # the target's look now, following changes in light
        self.first_look: Optional[np.ndarray] = None    # and at the lock, which never drifts
        self.matched = (None, 0)                # the candidate that has looked right, and how many times running
        self.beside = set()                     # tracks that were in view together with the target: not the target
        self.last: Optional[Track] = None
        self.lost_since: Optional[float] = None
        self.doubt_since: Optional[float] = None
        self.banned = set()                     # tracks that turned out to be somebody else
        self.gave_up = False
        self.status = "no target"

    # ------------------------------------------------------------------ the three situations
    def update(self, tracks: List[Track], frame, t: float) -> Optional[Track]:
        by_id = {k.id: k for k in tracks}

        # situation 1: locked on, and that track still exists. Keep it, unless it has stopped
        # looking like the target (the tracker can slide on to another person after a crossing)
        if self.locked_id is not None:
            target = by_id.get(self.locked_id)
            if target is not None and (target.coasting or self._still_the_target(frame, target, tracks, t)):
                self.last, self.lost_since = target, None
                if not target.coasting:
                    self.beside = {k.id for k in tracks if k.id != target.id and k.confirmed and not k.coasting
                                   and overlap(k.box, target.box) < 0.05}
                self.status = "coasting" if target.coasting else "locked"
                return target
            if target is not None:
                # the track is alive but has drifted on to somebody else
                self.banned.add(target.id)
                self.beside = set()             # the two may have swapped, so the one beside it may be the target
            self.matched = (None, 0)
            self.locked_id, self.seeking, self.lost_since, self.doubt_since = None, True, t, None

        # situation 2: the target's track is gone. Wait for a new track that looks like it,
        # for up to reacquire_s, then give up
        if self.seeking:
            if self.gave_up or t - self.lost_since > self.cfg.reacquire_s:
                self.gave_up = True
                self.status = "gave up"
                return None
            fresh = [k for k in tracks if k.confirmed and not k.coasting
                     and k.id not in self.banned and k.id not in self.beside]
            found = self._recognise(fresh, frame)
            if found is None:
                self.status = "looking"
                return None
            self.locked_id, self.seeking, self.last, self.lost_since = found.id, False, found, None
            self.status = "locked"
            return found

        # situation 3: no target yet. Lock on to a steady track (by default the most central one)
        ready = [k for k in tracks if k.confirmed and not k.coasting and k.age_s >= self.cfg.lock_after_s]
        if not ready:
            self.status = "no target"
            return None
        target = self._first_choice(ready, frame)
        self.locked_id, self.last = target.id, target
        self.status = "locked"
        self._still_the_target(frame, target, tracks, t)       # takes the first picture of it
        return target

    # ------------------------------------------------------------------ helpers
    def _first_choice(self, tracks: List[Track], frame) -> Track:
        if self.cfg.policy == "largest":
            return max(tracks, key=lambda k: k.w * k.h)
        if frame is not None:
            h, w = frame.shape[:2]
            centre = (w / 2.0, h / 2.0)
        else:
            centre = (float(np.mean([k.cx for k in tracks])), float(np.mean([k.cy for k in tracks])))
        return min(tracks, key=lambda k: math.hypot(k.cx - centre[0], k.cy - centre[1]))

    def _still_the_target(self, frame, target: Track, tracks: List[Track], t: float) -> bool:
        """Compare the locked track with the stored look of the target, and keep that look current.

        False when the track has looked like somebody else for longer than `audit_s`: after two
        people cross, the tracker can come out the other side holding the wrong one.
        """
        if self.appearance is None or frame is None:
            return True
        if any(k.id != target.id and overlap(k.box, target.box) > 0.05 for k in tracks):
            return True                 # somebody is in front of or behind it: this view proves nothing
        sig = self.appearance.embed(frame, target.box)
        if sig is None:
            return True
        if self.template is None:
            self.template = self.first_look = sig
            return True
        alike = self._alike(sig)
        if alike >= self.cfg.min_similarity - self.cfg.audit_slack:
            self.doubt_since = None
            if alike >= self.cfg.min_similarity:        # a doubtful view must not teach us a new look
                self.template = self.template + self.cfg.template_rate * (sig - self.template)
            return True
        if self.doubt_since is None:
            self.doubt_since = t
        return t - self.doubt_since <= self.cfg.audit_s

    def _alike(self, sig) -> float:
        """How much a view looks like the target, now or as it was at the lock."""
        return max(self.appearance.similarity(self.template, sig), self.appearance.similarity(self.first_look, sig))

    def _recognise(self, candidates: List[Track], frame) -> Optional[Track]:
        if not candidates:
            return None
        if self.appearance is None or self.template is None or frame is None:
            # nothing to recognise it by: only take a track that starts where the target vanished
            if self.last is None:
                return None
            size = max((self.last.w + self.last.h) / 2.0, 12.0)
            near = [(math.hypot(k.cx - self.last.cx, k.cy - self.last.cy) / size, k) for k in candidates]
            near = sorted((d, k.id, k) for d, k in near if d <= self.cfg.reacquire_gate)
            if len(near) == 1 or (len(near) > 1 and near[1][0] - near[0][0] > 0.5):
                return near[0][2]
            return None

        scored = []
        for k in candidates:
            sig = self.appearance.embed(frame, k.box)
            if sig is not None:
                scored.append((self._alike(sig), k.id, k))
        scored.sort(reverse=True)
        if not scored:
            return None                 # nothing to judge on this picture (a model that skips frames)
        if scored[0][0] < self.cfg.min_similarity:
            self.matched = (None, 0)
            return None
        if len(scored) > 1 and scored[0][0] - scored[1][0] < self.cfg.margin:
            # two look-alikes: do not guess. A slower judge may decide, otherwise wait
            if self.resolve is not None:
                chosen = self.resolve(frame, [k for _s, _i, k in scored], self.template)
                return next((k for _s, _i, k in scored if k.id == chosen), None)
            return None
        # one lucky view is not enough: the same candidate has to look right several times running
        best = scored[0][2]
        self.matched = (best.id, self.matched[1] + 1 if self.matched[0] == best.id else 1)
        return best if self.matched[1] >= self.cfg.reacquire_checks else None
