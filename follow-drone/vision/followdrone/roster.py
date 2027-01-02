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
from dataclasses import dataclass, field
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
MISTAKEN = 0.05         # likeness lost by somebody a view was wrongly taken for before, when it looks like that view
MOST_TOLD = 30          # people, when somebody watching says that there is a new one


def _drop(views: list, gone: list):
    """Take these very views out of a list."""
    views[:] = [v for v in views if not any(v is g for g in gone)]


class _Person:
    def __init__(self, number: int):
        self.number, self.views = number, []
        self.mistaken: List[np.ndarray] = []    # views of others that were taken for them, until somebody said so

    def like(self, views) -> float:
        """How much these views look like the kept ones: each against its best two."""
        if not self.views:
            return -1.0
        each = np.sort(np.asarray(views) @ np.asarray(self.views).T, axis=1)[:, -2:].mean(axis=1)
        if self.mistaken:                       # more like those than like the person: so much less like the person
            wrong = (np.asarray(views) @ np.asarray(self.mistaken).T).max(axis=1)
            each = each - np.maximum(wrong - each + MISTAKEN, 0.0)
        return float(each.mean())

    def learn(self, v: np.ndarray) -> bool:
        if self.views and max(float(g @ v) for g in self.views) > ALIKE_VIEW:
            return False
        if len(self.views) >= MOST_VIEWS:
            del self.views[1]                   # the oldest but the very first
        self.views.append(v)
        return True


@dataclass
class Correction:
    """One, with what it takes to undo it."""
    track: int
    was: Optional[_Person]
    now: _Person
    moved: List[np.ndarray] = field(default_factory=list)       # views taken out of the one's memory
    given: List[np.ndarray] = field(default_factory=list)       # and put into the other's
    had: List[np.ndarray] = field(default_factory=list)         # what the other's held before: some may have had to go
    mistaken: List[np.ndarray] = field(default_factory=list)
    undone: bool = False


class _OnTrack:
    def __init__(self):
        self.views = deque(maxlen=6)            # since the track last touched another one
        self.asked_at = -1e9
        self.person: Optional[_Person] = None
        self.sure = False
        self.told = False                       # somebody watching said who this is: no second thoughts while it lasts
        self.taught: List[np.ndarray] = []      # views this track has added to the memory of `person`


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
                o.sure = o.told = False         # the tracker may put somebody else on this track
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
                if not o.told:
                    self._decide(track_id, o)
                self.target = o.person
            elif self.target is not None:
                if not o.told:
                    self._give(track_id, self.target)
                self._learn(o, view)
                return
        if len(o.views) >= LOOKS:
            if not o.told:
                self._decide(track_id, o)
            if o.sure and o.person.like([view]) >= NEW:
                self._learn(o, view)

    def _give(self, track_id: int, person: _Person):
        for i, o in self.on.items():
            if i != track_id and o.person is person:
                o.person, o.sure, o.told = None, False, False
                o.views.clear()
        o = self.on[track_id]
        if o.person is not person:
            o.taught = []
        o.person, o.sure = person, True

    @staticmethod
    def _learn(o: _OnTrack, view: np.ndarray):
        if o.person is not None and o.person.learn(view):
            o.taught.append(view)

    # ------------------------------------------------------------------ what somebody watching says (corrections.py)
    def correct(self, track_id: int, number: Optional[int]):
        """This track is person `number`, or somebody new (None). Returns the Correction, or why not in plain words."""
        o = self.on.get(track_id)
        if o is None:
            return "that person is no longer in view"
        if track_id in self.touching:
            return "they are too close to somebody else, try again in a moment"
        was = o.person if o.sure else None
        if number is None:
            if len(self.people) >= MOST_TOLD:
                return "there is no room for another person"
            now = _Person(len(self.people) + 1)
            self.people.append(now)
        elif 1 <= number <= len(self.people):
            now = self.people[number - 1]
        else:
            return f"there is no person {number}"
        if was is now:
            return f"that is already person {number}"
        did = Correction(track_id, was, now, had=list(now.views))
        if was is not None:
            did.moved = [v for v in was.views if any(v is x for x in o.taught)]
            _drop(was.views, did.moved)
            did.mistaken = (did.moved + list(o.views))[-MOST_VIEWS:]
            was.mistaken = (was.mistaken + did.mistaken)[-2 * MOST_VIEWS:]
        followed = self.target is not None and self.target is was
        if self.target is now:                  # that number was on somebody else, who may be the one followed
            self.target = None
        self._give(track_id, now)
        o.told = True
        for v in did.moved + list(o.views):
            _drop(now.mistaken, [v])
            if now.learn(v):
                did.given.append(v)
        o.taught = list(did.given)
        if followed:                            # the same body is followed as before, by its right number
            self.target = now
        return did

    def undo(self, did: Correction):
        since = list(did.now.views)             # learned after it: kept as far as there is room
        _drop(since, did.given + did.had)
        did.now.views = (did.had + since)[:MOST_VIEWS]
        o = self.on.get(did.track)
        here = o is not None and o.person is did.now
        if did.was is not None:
            _drop(did.was.mistaken, did.mistaken)
            did.was.views = (did.was.views + did.moved)[-MOST_VIEWS:]
        if here:
            if self.target is did.now:
                self.target = did.was
            o.told = False
            if did.was is not None:
                self._give(did.track, did.was)
                o.taught = list(did.moved)
            else:
                o.person, o.sure = None, False

    def likeness(self, track_id: int) -> Dict[str, float]:
        """How much this track looks like everybody known, for the saved file."""
        o = self.on.get(track_id)
        return {} if o is None or not o.views else {str(p.number): round(p.like(o.views), 3) for p in self.people if p.views}

    def track_of(self, number) -> Optional[int]:
        return next((i for i, o in self.on.items() if o.sure and o.person is not None and o.person.number == number), None)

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
