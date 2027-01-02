"""Decide which track is THE target, and stay with it.

The tracker reports everything it can see. The drone must follow one of them and must not
swap to somebody else because they walked past. The selector:

    1. locks on to one track at the start (the one nearest the middle of the picture);
    2. returns that same track every frame for as long as it lives;
    3. when the track is lost, waits for the same target to come back. A new track is only
       accepted if it looks like the target did (see appearance.py), and not if two
       candidates look equally likely. It must also stand where the target can have got to
       since it was last seen. A slower, smarter judge can be plugged in for those
       ties through `resolve`;
    4. keeps checking that the track it is following still looks like the target, and drops
       it if it has drifted on to somebody else. Colours that change while the track runs on without
       a break are the light, not another person (see _unbroken);
    5. gives up after `reacquire_s`. It does not then pick a new person by itself: releasing
       the lock (the pilot switching into GUIDED again) is what starts a new lock.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Callable, List, Optional

import numpy as np

from .config import SelectorConfig
from .tracker import Track, overlap


# How far from its last place a lost target may turn up. In the flight of January 1 the same person came back up to
# 3.0 m to the side and 4.6 m nearer or farther, within 1.2 s, mostly because the distance had been read wrong.
SIDE_SLACK_M = 1.5
DEPTH_SLACK_M = 1.0
DEPTH_SLACK = 0.2           # and this part of the distance
WALK_S = 1.5                # the allowance for walking on stops growing this long after it was last seen
SETTLE_S = 0.5             # after a gap the smoothed size and place of a track need this long to show where it really is
NEAR_WIDTHS = 1.0          # somebody within this many of the target's widths could have swapped tracks with it
LOOK_ALIKE_REACH = 2.0      # somebody who looks the same makes the choice a tie within this many times those limits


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
        self.sure_look: Optional[np.ndarray] = None     # the same from sure views only: what a lost target must look like
        self.first_look: Optional[np.ndarray] = None    # and at the lock, which never drifts
        self.matched = (None, 0)                # the candidate that has looked right, and how many times running
        self.beside = set()                     # tracks seen apart from the target while it was in plain view: not the target
        self.crossed = set()                    # tracks that touched it since: the two may have swapped
        self.clear_view = False                 # this picture shows the target itself, alone and looking right
        self.last: Optional[Track] = None
        self.lost_since: Optional[float] = None
        self.back_at = -math.inf                # when the followed track was last picked up again after a gap
        self.glimpsed = -math.inf               # when somebody was last seen where the lost target can be
        self.last_place = None                  # (when, where the target stood, where the drone was) at the last sure view
        self.seen_at = 0.0                      # when its track was last seen at all, sure or not
        self.doubt_s = 0.0                      # how long it has looked wrong, counting only views that were checked
        self.doubt_at: Optional[float] = None   # the last such view
        self.recent = deque()                   # (when, look, height, width) since the last sure view, while nothing could have swapped
        self.broke = ""                         # for the log: what ended that since the last sure view: gap, near, look or size
        self.alike: Optional[float] = None      # how much the followed track looked like the target when last checked
        self.why = ""                           # for the log: why the target was let go last
        self.gave_up = False
        self.status = "no target"

    # ------------------------------------------------------------------ the three situations
    def update(self, tracks: List[Track], frame, t: float,
               place: Optional[Callable[[Track], Optional[np.ndarray]]] = None, drone=None) -> Optional[Track]:
        """place(track) gives where a track stands on the ground, and drone is where the drone is, both in metres.
        Without them a lost target is recognised by its looks alone."""
        target = self._choose(tracks, frame, t, place, drone)
        if target is not None and not target.coasting and place is not None:
            self.seen_at = t
            where = place(target)
            # a doubtful view may be of somebody else, and then the real one would be refused for standing elsewhere
            if where is not None and (self.last_place is None or self.clear_view and t - self.back_at >= SETTLE_S):
                self.last_place = (t, where, np.array(drone, dtype=float))
        return target

    def _can_be_there(self, track: Track, t: float, place, reach: float = 1.0) -> bool:
        """Whether the lost target can have got to where this track stands. `reach` stretches the limits.

        On January 1 the drone lost somebody 19 m away behind a wall, turned, and took a person 6 m away on
        the other side for them. The distance is the weak part: half-hidden legs make a person look farther off."""
        if place is None or self.last_place is None or self.cfg.reacquire_speed <= 0:
            return True
        now = place(track)
        if now is None:
            return True
        then, where, drone = self.last_place
        away = where - drone
        far = float(np.hypot(*away))
        along = away / max(far, 1e-6)
        moved = now - where
        # while its track was there but the view was not sure, it was being followed and may have walked all that time
        walked = self.cfg.reacquire_speed * (self.seen_at - then + min(t - self.seen_at, WALK_S))
        depth, side = abs(float(moved @ along)), abs(float(moved @ np.array([-along[1], along[0]])))
        far = max(far, float(np.hypot(*(now - drone))))
        return (side <= reach * (SIDE_SLACK_M + walked)
                and depth <= reach * (DEPTH_SLACK_M + DEPTH_SLACK * far + walked))

    def _choose(self, tracks: List[Track], frame, t: float, place, drone) -> Optional[Track]:
        by_id = {k.id: k for k in tracks}
        self.clear_view = False

        # situation 1: locked on, and that track still exists. Keep it, unless it has stopped
        # looking like the target (the tracker can slide on to another person after a crossing)
        if self.locked_id is not None:
            target = by_id.get(self.locked_id)
            # after a gap the tracker may have put somebody else on the same track
            if target is not None and not target.coasting and self.status == "coasting":
                self.back_at = t
            elsewhere = (target is not None and not target.coasting and t - self.back_at < SETTLE_S
                         and not self._can_be_there(target, t, place))
            if target is not None and not elsewhere and (
                    target.coasting or self._still_the_target(frame, target, tracks, t)):
                if target.coasting:
                    self._break("gap")
                self.last, self.lost_since = target, None
                self._note_neighbours(target, tracks)
                self.status = "coasting" if target.coasting else "locked"
                return target
            self.why = "track ended" if target is None else "place" if elsewhere else "colour"
            if target is not None:
                # the track is alive but has drifted on to somebody else
                self.beside -= self.crossed     # the two may have swapped, so the one it met may be the target
            self.matched = (None, 0)
            self.locked_id, self.seeking, self.lost_since, self.doubt_s = None, True, t, 0.0
            self.doubt_at, self.back_at, self.alike = None, -math.inf, None
            self.template = self.sure_look      # colours learned in odd light could fit somebody else as well
            self.recent.clear()

        # situation 2: the target's track is gone. Wait for a new track that looks like it,
        # for up to reacquire_s, then give up
        if self.seeking:
            # somebody seen for a moment where the target was may be it coming back: wait a little longer, once over
            if place is not None and any(not k.coasting and k.id not in self.beside and self._can_be_there(k, t, place)
                                         and not self._looks_different(frame, k) for k in tracks):
                self.glimpsed = t
            waited = t - max(self.lost_since, self.glimpsed)
            if self.gave_up or waited > self.cfg.reacquire_s or t - self.lost_since > 2 * self.cfg.reacquire_s:
                self.gave_up = True
                self.status = "gave up"
                return None
            # Somebody just outside the limits is still weighed against the others, because the distance can be wrong:
            # two who look alike are a tie, not a win for the one who happens to stand inside them.
            fresh = [k for k in tracks if k.confirmed and not k.coasting
                     and k.id not in self.beside and self._can_be_there(k, t, place, LOOK_ALIKE_REACH)]
            found = self._recognise(fresh, frame, lambda k: self._can_be_there(k, t, place))
            if found is None:
                self.status = "looking"
                return None
            self.locked_id, self.seeking, self.last, self.lost_since = found.id, False, found, None
            self.status, self.why, self.broke = "locked", "", ""
            return found

        # situation 3: no target yet. Lock on to a steady track (by default the most central one)
        # Choose first, then wait for that one to be steady: one missed detection must not hand the
        # lock to somebody else
        steady = [k for k in tracks if k.confirmed]
        target = self._first_choice(steady, frame) if steady else None
        if target is None or target.coasting or target.age_s < self.cfg.lock_after_s:
            self.status = "no target"
            return None
        self.locked_id, self.last = target.id, target
        self.status = "locked"
        self._still_the_target(frame, target, tracks, t)       # takes the first picture of it
        self._note_neighbours(target, tracks)
        return target

    # ------------------------------------------------------------------ helpers
    def _note_neighbours(self, target: Track, tracks: List[Track]):
        """Remember who is certainly not the target, and who may have swapped tracks with it."""
        others = [k for k in tracks if k.id != target.id]
        if self.clear_view:                     # the target is on its own track, so everybody else is somebody else
            self.crossed = set()
            self.beside |= {k.id for k in others if k.confirmed and not k.coasting
                            and overlap(k.box, target.box) < 0.05}
        self.crossed |= {k.id for k in others if overlap(k.box, target.box) >= 0.05}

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
        alone = not any(k.id != target.id and overlap(k.box, target.box) > 0.05 for k in tracks)
        if self.appearance is None or frame is None:
            self.clear_view = alone
            return True
        if any(k.id != target.id and self._near(k, target) for k in tracks):
            self._break("near")
        if not alone:
            return True                 # somebody is in front of or behind it: this view proves nothing
        sig = self.appearance.embed(frame, target.box)
        if sig is None:
            return True
        if self.template is None:
            self.template = self.sure_look = self.first_look = sig
            self.clear_view = True
            return True
        alike = self.alike = self._alike(sig)
        sure = alike >= self.cfg.min_similarity
        while len(self.recent) > 1 and self.recent[1][0] <= t - self.cfg.steady_s:
            self.recent.popleft()
        if sure or self._unbroken(sig, target, t):      # a doubtful view must not teach us a new look
            self.recent.append((t, sig, target.h, target.w))
            self.broke = ""
            self.doubt_s, self.doubt_at = 0.0, None
            self.clear_view = True
            self.template = self.template + self.cfg.template_rate * (sig - self.template)
            if sure:
                self.sure_look = self.sure_look + self.cfg.template_rate * (sig - self.sure_look)
            return True
        self.recent.clear()             # only a sure view starts it again. _unbroken said why
        if alike >= self.cfg.min_similarity - self.cfg.audit_slack:
            self.doubt_s, self.doubt_at = 0.0, None
            return True
        # a gap without any check (coasting, somebody in front) says nothing, so it counts for little
        if self.doubt_at is not None:
            self.doubt_s += min(t - self.doubt_at, self.cfg.audit_s / 2.0)
        self.doubt_at = t
        return self.doubt_s <= self.cfg.audit_s

    @staticmethod
    def _near(other: Track, target: Track) -> bool:
        """Close enough beside the target to pass in front of it before the next few pictures."""
        gap = abs(other.cx - target.cx) - (other.w + target.w) / 2.0
        return gap < NEAR_WIDTHS * target.w

    def _break(self, why: str):
        """The view is no longer unbroken. The first reason is the one that counts."""
        self.recent.clear()
        self.broke = self.broke or why

    def _unbroken(self, sig, target: Track, t: float) -> bool:
        """Whether this must be the target although its colours are not the stored ones.

        On January 2 the drone let go of a walker in plain view seven times, mostly as they had come close and it braked:
        the camera's brightness moves faster than the stored look follows. A track that was sure, was seen in every
        picture since and had nobody near it can only be somebody else if that person stepped in front undetected, and
        that changes the look or the size more within steady_s than the light or a run at the drone does.
        """
        compare = getattr(self.appearance, "same_moment", None)     # only the colour check has it, and needs it
        if compare is None or self.cfg.steady_s <= 0 or not self.recent:
            return False
        _t, before, h, w = self.recent[0]
        if compare(before, sig) < self.cfg.steady_similarity:
            self._break("look")
        elif (abs(math.log(target.h / h)) > math.log(self.cfg.steady_grow)
                or abs(math.log(target.w / w)) > math.log(self.cfg.steady_widen)):
            self._break("size")
        return bool(self.recent)

    def _alike(self, sig) -> float:
        """How much a view looks like the target, now or as it was at the lock."""
        return max(self.appearance.similarity(self.template, sig), self.appearance.similarity(self.first_look, sig))

    def _looks_different(self, frame, track: Track) -> bool:
        """Clearly somebody else by their looks. False when that cannot be told."""
        if self.appearance is None or self.template is None or frame is None:
            return False
        sig = self.appearance.embed(frame, track.box)
        return sig is not None and self._alike(sig) < self.cfg.min_similarity - self.cfg.audit_slack

    def _recognise(self, candidates: List[Track], frame, allowed: Callable[[Track], bool]) -> Optional[Track]:
        if not candidates:
            return None
        if self.appearance is not None and self.template is None:
            return None                 # lost before it was ever seen clearly: nobody can be recognised as it
        if self.appearance is None or frame is None:
            # nothing to recognise it by: only take a track that starts where the target vanished
            if self.last is None:
                return None
            size = max((self.last.w + self.last.h) / 2.0, 12.0)
            near = [(math.hypot(k.cx - self.last.cx, k.cy - self.last.cy) / size, k) for k in candidates]
            near = sorted((d, k.id, k) for d, k in near if d <= self.cfg.reacquire_gate)
            if len(near) == 1 or (len(near) > 1 and near[1][0] - near[0][0] > 0.5):
                return near[0][2] if allowed(near[0][2]) else None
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
            tied = [k for s, _i, k in scored if s >= self.cfg.min_similarity and scored[0][0] - s < self.cfg.margin]
            if self.resolve is not None and len(tied) > 1:
                chosen = self.resolve(frame, tied, self.template)
                return next((k for k in tied if k.id == chosen and allowed(k)), None)
            return None
        # one lucky view is not enough: the same candidate has to look right several times running
        best = scored[0][2]
        if not allowed(best):
            self.matched = (None, 0)
            return None
        self.matched = (best.id, self.matched[1] + 1 if self.matched[0] == best.id else 1)
        return best if self.matched[1] >= self.cfg.reacquire_checks else None
