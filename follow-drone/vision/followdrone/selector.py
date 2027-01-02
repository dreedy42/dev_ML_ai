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
       a break are the light, not another person (see _unbroken).
       With a re-identification network (reid.py) running in the background, its answer is added
       to both checks when there is one in time;
    5. gives up after `reacquire_s`. It does not then pick a new person by itself: releasing
       the lock (the pilot switching into GUIDED again) is what starts a new lock. Only re-ID, when it
       is certain, may still take the same person back, for `reid_wait_s` after the loss.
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
VOUCH_S = 0.5              # re-ID's word that this is the target stands this long against the colour check
NEAR_WIDTHS = 1.0          # somebody within this many of the target's widths could have swapped tracks with it
LOOK_ALIKE_REACH = 2.0      # somebody who looks the same makes the choice a tie within this many times those limits


class TargetSelector:
    def __init__(self, cfg: SelectorConfig, appearance=None,
                 resolve: Optional[Callable[[object, List[Track], Optional[np.ndarray]], Optional[int]]] = None,
                 reid=None):
        self.cfg = cfg
        self.appearance = appearance
        self.resolve = resolve          # called with (frame, candidates, template) when the choice is a tie
        self.reid = reid                # a reid.Reid, or None. It can only answer None, True or False, and never waits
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
        self.before = None                      # (beside, last_place, seen_at, when) the last time re-ID was sure of the target
        self.old_place = None                   # (last_place, seen_at) from then, when who was followed since is not certain
        self.vouched = -math.inf                # when re-ID last became certain that this is the target
        self.judged = (None, None, None, "")    # for the log: a track, its likeness by colour and by re-ID, why not taken
        self.alike: Optional[float] = None      # how much the followed track looked like the target when last checked
        if self.reid is not None:
            self.reid.release()

    # ------------------------------------------------------------------ the three situations
    def update(self, tracks: List[Track], frame, t: float,
               place: Optional[Callable[[Track], Optional[np.ndarray]]] = None, drone=None) -> Optional[Track]:
        """place(track) gives where a track stands on the ground, and drone is where the drone is, both in metres.
        Without them a lost target is recognised by its looks alone."""
        if self.reid is not None:
            if self.reid.notice(tracks, self.locked_id, self.alike):
                self.vouched = t
        self.judged = (None, None, None, "")
        target = self._choose(tracks, frame, t, place, drone)
        if target is not None:
            self.judged = (target.id, self.alike, (self.reid.last_score if self.reid.sure else self.reid.score(target.id)) if self.reid is not None else None, "")
        if target is not None and not target.coasting and place is not None:
            self.seen_at = t
            where = place(target)
            # a doubtful view may be of somebody else, and then the real one would be refused for standing elsewhere
            if where is not None and (self.last_place is None or self.clear_view and t - self.back_at >= SETTLE_S):
                self.last_place = (t, where, np.array(drone, dtype=float))
        if self.reid is not None:
            lost = [k for k in tracks if (k.id not in self.beside or k.id in self.reid.maybe)
                    and (self.cfg.reid_far_s > 0 or self._can_be_there(k, t, place, LOOK_ALIKE_REACH))
                    ] if self.seeking and (not self.gave_up or self.waits(t)) else []
            if target is not None or lost:
                self.reid.look(frame, target, self.clear_view, lost, t,
                               [k for k in tracks if k.id in self.beside and k.id != self.locked_id])
            if target is not None and self.reid.sure:
                self.before = (set(self.beside), self.last_place, self.seen_at, t)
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
        return any(self._within_reach(now, t, *p, reach) for p in ((self.last_place, self.seen_at), self.old_place)
                   if p is not None and p[0] is not None)

    def _within_reach(self, now, t: float, last_place, seen_at: float, reach: float) -> bool:
        then, where, drone = last_place
        away = where - drone
        far = float(np.hypot(*away))
        along = away / max(far, 1e-6)
        moved = now - where
        # while its track was there but the view was not sure, it was being followed and may have walked all that time
        walked = self.cfg.reacquire_speed * (seen_at - then + min(t - seen_at, WALK_S))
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
            same = target is not None and (target.coasting or not elsewhere and self._still_the_target(frame, target, tracks, t))
            refused = same and not target.coasting and self.reid is not None and self.reid.lets_go(target.id, self.alike)
            if same and not elsewhere and not refused:
                if target.coasting:
                    self._break("gap")
                self.last, self.lost_since = target, None
                self._note_neighbours(target, tracks)
                self.status = "coasting" if target.coasting else "locked"
                return target
            self.why = ("track ended" if target is None else "place" if elsewhere else
                        "re-ID" if refused else "colour")
            if target is not None:
                # the track is alive but has drifted on to somebody else
                self.beside -= self.crossed     # the two may have swapped, so the one it met may be the target
                self.clear_view = False
            since = t
            self.old_place = None
            if self.reid is not None and self.reid.knows() and not self.reid.sure and self.before is not None:
                # who was followed since is not certain: forget who was ruled out meanwhile
                self.beside = set(self.before[0])
                if target is None:              # and the target may be near either place
                    self.old_place = self.before[1:3]
                else:                           # somebody else was followed: go on from where the target was lost
                    self.last_place, self.seen_at = self.before[1:3]
                    since = self.before[3]
            if refused:                         # whoever stood beside that one may be the target. Re-ID can tell
                self.beside = set()
            self.matched = (None, 0)
            self.locked_id, self.seeking, self.lost_since, self.doubt_s = None, True, since, 0.0
            self.doubt_at, self.back_at, self.alike = None, -math.inf, None
            self.template = self.sure_look      # colours learned in odd light could fit somebody else as well
            self.recent.clear()

        # situation 2: the target's track is gone. Wait for a new track that looks like it,
        # for up to reacquire_s, then give up
        if self.seeking:
            if self.reid is not None:
                # When two tracks swap and the target's old one then ends, the target is among those ruled out.
                # Only re-ID can tell it from somebody who just walked in front.
                self.beside -= {i for i in self.beside & self.reid.maybe if self.reid.says(i, None, self.cfg.reid_votes)}
            # somebody seen for a moment where the target was may be it coming back: wait a little longer, once over
            if place is not None and any(not k.coasting and k.id not in self.beside and self._can_be_there(k, t, place)
                                         and not self._looks_different(frame, k) and not self._ruled_out(k)
                                         for k in tracks):
                self.glimpsed = t
            waited = t - max(self.lost_since, self.glimpsed)
            if self.gave_up or waited > self.cfg.reacquire_s or t - self.lost_since > 2 * self.cfg.reacquire_s:
                self.gave_up = True
                self.status = "waiting" if self.waits(t) else "gave up"
                if self.status == "gave up":
                    return None
            # Somebody just outside the limits is still weighed against the others, because the distance can be wrong:
            # two who look alike are a tie, not a win for the one who happens to stand inside them.
            fresh = [k for k in tracks if k.confirmed and not k.coasting
                     and k.id not in self.beside
                     and (self.reid is not None and self.cfg.reid_far_s > 0
                          or self._can_be_there(k, t, place, LOOK_ALIKE_REACH))]
            # so late the colours are no longer enough: re-ID has to be certain
            if self.gave_up and self.reid is not None and self.cfg.reid_far_s > 0:
                found = self._steady_one(fresh, frame)
            else:
                found = self._recognise(fresh, frame, lambda k: self._can_be_there(k, t, place), t, self.gave_up)
            if found is None:
                self.status = "waiting" if self.gave_up else "looking"
                return None
            self.locked_id, self.seeking, self.last, self.lost_since = found.id, False, found, None
            self.gave_up = False
            if not self._can_be_there(found, t, place):
                self.last_place = (t, place(found), np.array(drone, dtype=float))      # they have moved: go by the new place
                self.seen_at = t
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

    def waits(self, t: float) -> bool:
        """Given up on, but still taken back when re-ID is certain of them (selector.reid_wait_s). The drone holds still."""
        return (self.reid is not None and self.seeking and self.lost_since is not None
                and self.reid.knows() and t - self.lost_since <= self.cfg.reid_wait_s)

    def undecided(self, tracks: List[Track]) -> Optional[Track]:
        """Somebody in view who may be the lost target, for the drone to stop turning and look at. None: nobody."""
        if self.reid is None or not self.seeking:
            return None
        maybe = [k for k in tracks if k.confirmed and not k.coasting and k.id not in self.beside
                 and k.h >= self.cfg.reid_min_height_px and not self._ruled_out(k)]
        return max(maybe, key=lambda k: (self.reid.score(k.id) or 0.0, k.h), default=None)

    def still_there(self, track: Track, t: float, place) -> bool:
        """This one stands where the target was lost: most likely it never went away, and only the lock was dropped."""
        return self._can_be_there(track, t, place)

    # ------------------------------------------------------------------ helpers
    def _steady_one(self, candidates: List[Track], frame) -> Optional[Track]:
        """The one of them that re-ID has steadily found to be the target, wherever they stand, for when the drone may have
        turned right round since the loss. Not in clothes that are clearly others, and not while somebody else here comes near."""
        looked = [(self.reid.score(k.id), k.id, k) for k in candidates if self.reid.score(k.id) is not None]
        if not looked:
            return None
        score, number, best = max(looked)
        why = "checking"
        if self._looks_different(frame, best):
            why = "colour"
        elif any(s > score - self.cfg.reid_lead for s, i, _k in looked if i != number):
            why = "tie"
        elif self.reid.steadily(number, self.cfg.reid_far_s):
            return best
        self.judged = (number, None, score, why)
        return None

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
        if t - self.vouched < VOUCH_S:                  # the light has changed, not the person: learn the new colours
            self.doubt_s, self.doubt_at, self.clear_view = 0.0, None, True
            self.template = self.template + self.cfg.template_rate * (sig - self.template)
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

    def _ruled_out(self, track: Track, colour: Optional[float] = None, votes: int = 1) -> bool:
        """Re-ID says that this is somebody else."""
        return self.reid is not None and self.reid.says(track.id, colour, votes) is False

    def _told_apart(self, scored: list, only_certain: bool = False) -> list:
        """The candidates as re-ID sees them. Unchanged when it knows nothing; empty when nobody can be taken now."""
        said = {i: self.reid.says(i, s) for s, i, _k in scored}
        left = [x for x in scored if said[x[1]] is not False]
        sure = [x for x in left if self.reid.says(x[1], x[0], self.cfg.reid_votes)]
        if sure:                                # the colours may have changed, in the shade or from behind
            best = max(sure, key=lambda x: self.reid.score(x[1]))

            def rival(x):
                score = self.reid.score(x[1])
                if score is None:
                    return x[0] >= self.cfg.min_similarity
                return score > self.reid.score(best[1]) - self.cfg.reid_lead
            if not any(rival(x) for x in left if x is not best):
                return [(1.0,) + best[1:]]
        return [] if only_certain else left

    def _recognise(self, candidates: List[Track], frame, allowed: Callable[[Track], bool],
                   t: float = 0.0, only_certain: bool = False) -> Optional[Track]:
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

        def not_taken(why: str):
            colour, number, _k = max(scored, key=lambda x: (self.reid.score(x[1]) or -1.0, x[0])) if self.reid else scored[0]
            self.judged = (number, colour, self.reid.score(number) if self.reid else None, why)
        left = scored
        if self.reid is not None:
            left = self._told_apart(scored, only_certain)
            if not left:
                self.matched = (None, 0)
                return not_taken("re-ID")
        not_taken("colour")
        scored = left
        if scored[0][0] < self.cfg.min_similarity:
            self.matched = (None, 0)
            return None
        if len(scored) > 1 and scored[0][0] - scored[1][0] < self.cfg.margin:
            not_taken("tie")
            # two look-alikes: do not guess. A slower judge may decide, otherwise wait
            tied = [k for s, _i, k in scored if s >= self.cfg.min_similarity and scored[0][0] - s < self.cfg.margin]
            if self.resolve is not None and len(tied) > 1:
                chosen = self.resolve(frame, tied, self.template)
                return next((k for k in tied if k.id == chosen and allowed(k)), None)
            return None
        if self.reid is not None and self.reid.knows() and scored[0][1] in self.reid.touching:
            return None                 # half of what is in the box is somebody else, and what re-ID knew is gone
        # one lucky view is not enough: the same candidate has to look right several times running
        best = scored[0][2]
        if not allowed(best):
            self.matched = (None, 0)
            return not_taken("place")
        not_taken("checking")
        self.matched = (best.id, self.matched[1] + 1 if self.matched[0] == best.id else 1)
        if self.matched[1] < self.cfg.reacquire_checks or self.reid is not None and (
                self.reid.pending(best.id, t) or self.reid.unconvinced(best.id)):
            return None
        return best
