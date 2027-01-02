"""Lasting numbers for people, by re-identification: Person 1 stays Person 1 until the program ends.

people.py gives numbers by the colours of the clothes, and forgets somebody after 30 s. Here every person keeps views
in the re-ID network's terms. A new track is compared with everybody known:

    like one of them, clearly more than like the others     that person's number
    like nobody, or everybody it could be is in view        a new number
    anything between                                        None, which the page shows as "Person ?"

It uses the same background worker as reid.py, and only when that has nothing to ask. It is only for showing. Who is
followed is decided in selector.py; when that is certain of its target, the number follows the target.
"""
from __future__ import annotations

from collections import deque
from typing import Dict, List, Optional

import numpy as np

from .tracker import Track, overlap

LOOKS = 3               # looks before the first decision about a track, LOOK_S apart
LOOK_S = 0.3
REFRESH_S = 1.5         # and after it
SAME, LEAD = 0.72, 0.08     # likeness to one person, and how much more than to the next
NEW = 0.60              # less like everybody known than this: somebody new
SURE_LOOKS = 5          # looks needed for that
STAY = 0.05             # how much the number a track has counts for when there is doubt
MOST_VIEWS, MOST_PEOPLE = 12, 9
ALIKE_VIEW = 0.95
GAP_S = 0.15


class _Person:
    def __init__(self, number: int):
        self.number, self.views = number, []

    def like(self, views) -> float:
        """How much these views look like the kept ones: each against its best two."""
        if not self.views:
            return -1.0
        each = np.sort(np.asarray(views) @ np.asarray(self.views).T, axis=1)[:, -2:]
        return float(each.mean())

    def learn(self, v: np.ndarray):
        if self.views and max(float(g @ v) for g in self.views) > ALIKE_VIEW:
            return
        if len(self.views) >= MOST_VIEWS:
            del self.views[1]                   # the oldest but the very first
        self.views.append(v)


class _OnTrack:
    def __init__(self):
        self.views = deque(maxlen=6)            # since the track last touched another one
        self.asked_at = -1e9
        self.person: Optional[_Person] = None
        self.sure = False


class Roster:
    def __init__(self):
        self.people: List[_Person] = []
        self.on: Dict[int, _OnTrack] = {}
        self.target: Optional[_Person] = None
        self.touching = set()
        self.sharp = deque(maxlen=50)

    def forget_target(self):
        """A new lock: the next target may be somebody else. Nobody loses their number."""
        self.target = None

    def notice(self, tracks: List[Track]):
        """Once per picture, before asking or answering anything."""
        here = {k.id: k for k in tracks if k.confirmed}
        self.on = {i: o for i, o in self.on.items() if i in here}
        self.touching = set()
        every = list(tracks)
        for n, a in enumerate(every):
            for b in every[n + 1:]:
                if overlap(a.box, b.box) >= 0.05:
                    self.touching |= {a.id, b.id}
        for i, k in here.items():
            o = self.on.setdefault(i, _OnTrack())
            if i in self.touching or k.coasting and k.since_seen_s > GAP_S:
                o.sure = False                  # the tracker may put somebody else on this track
                o.views.clear()

    def wants(self, tracks: List[Track], t: float) -> Optional[Track]:
        """The track to look at next, or None."""
        due = []
        for k in tracks:
            o = self.on.get(k.id)
            if o is not None and not k.coasting and k.id not in self.touching:
                late = t - o.asked_at - (REFRESH_S if o.sure else LOOK_S)
                if late >= 0:
                    due.append((not o.sure, late, -k.id, k))
        return max(due, key=lambda d: d[:3])[3] if due else None

    def asked(self, track_id: int, t: float):
        if track_id in self.on:
            self.on[track_id].asked_at = t

    def seen(self, track_id: int, view: np.ndarray, sharp: float = 1.0, is_target: bool = False):
        """A view of this track has come back. is_target: the selector is certain that it shows its target."""
        o = self.on.get(track_id)
        if o is None or track_id in self.touching:
            return
        self.sharp.append(sharp)
        if sharp < 0.6 * float(np.median(self.sharp)):      # smeared by motion: proves nothing
            return
        o.views.append(view)
        if is_target:
            if self.target is None and len(o.views) >= LOOKS:
                self._decide(track_id, o)
                self.target = o.person
            elif self.target is not None:
                self._give(track_id, self.target)
                self.target.learn(view)
                return
        if len(o.views) >= LOOKS:
            self._decide(track_id, o)
            if o.sure and o.person.like([view]) >= NEW:
                o.person.learn(view)

    def _give(self, track_id: int, person: _Person):
        for i, o in self.on.items():
            if i != track_id and o.person is person:
                o.person, o.sure = None, False
                o.views.clear()
        self.on[track_id].person, self.on[track_id].sure = person, True

    def _decide(self, track_id: int, o: _OnTrack):
        taken = [q.person for i, q in self.on.items() if i != track_id and q.sure]
        free = [p for p in self.people if not any(p is x for x in taken)]
        like = sorted(((p.like(o.views) + (STAY if p is o.person else 0.0), p.number, p)
                       for p in free), reverse=True, key=lambda s: s[:2])
        elsewhere = max((p.like(o.views) for p in taken), default=-1.0)
        if like and like[0][0] >= SAME and like[0][0] - max(elsewhere, like[1][0] if len(like) > 1 else -1.0) >= LEAD:
            self._give(track_id, like[0][2])
        elif (not like or like[0][0] <= NEW and len(o.views) >= SURE_LOOKS) and len(self.people) < MOST_PEOPLE:
            p = _Person(len(self.people) + 1)
            for v in o.views:
                p.learn(v)
            self.people.append(p)
            self._give(track_id, p)
        elif o.person is not None and not o.sure and (
                any(o.person is x for x in taken) or like and like[0][2] is not o.person and like[0][0] >= SAME):
            o.person = None                     # no longer theirs, and not clear whose it is

    def everybody(self) -> List[dict]:
        """For the page: every person numbered so far. target stays true while the drone is looking for them."""
        here = [o.person for o in self.on.values() if o.sure]
        return [{"n": p.number, "here": any(p is x for x in here), "target": p is self.target} for p in self.people]

    def numbers(self) -> Dict[int, Optional[int]]:
        """{track id: number} for every confirmed track; None while it is not clear who that is."""
        return {i: o.person.number if o.person is not None and o.sure else None for i, o in self.on.items()}
