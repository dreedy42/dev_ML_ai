"""Give the people in view short, lasting numbers: Person 1, 2, 3, 4.

The tracker numbers every track it starts, false alarms and returns included, so after a few minutes a
room with two people holds number 39. That is right for the follow code and useless for somebody watching.
Here a number belongs to a person: a confirmed track gets the lowest free one, and somebody who leaves the
picture and comes back looking the same within REMEMBER_S gets their old one back.

This is only for showing. Who is followed is decided in selector.py, from the tracks, and nothing here
changes it. People are told apart by the colours of their clothes, so two dressed alike can swap numbers.
"""
from __future__ import annotations

from typing import Dict, List, Optional

from .appearance import HsvHistogram
from .tracker import Track, overlap

REMEMBER_S = 30.0        # somebody away for longer is forgotten, and their number is free again
REFRESH_S = 0.5          # how often the stored look of somebody in view is brought up to date


class _Person:
    def __init__(self, number: int, t: float):
        self.number = number
        self.look = None
        self.t_look = -1e9
        self.t_seen = t
        self.track: Optional[int] = None       # the track they are on now; None while out of the picture


class People:
    def __init__(self, min_similarity: float = 0.6, margin: float = 0.08):
        self.model = HsvHistogram()
        self.min_similarity, self.margin = min_similarity, margin
        self.known: List[_Person] = []
        self.followed: Optional[_Person] = None

    def update(self, tracks: List[Track], target: Optional[Track], keep_followed: bool, frame, t: float) -> Dict[int, int]:
        """{track id: number} for every confirmed track.

        keep_followed: the selector is still after the same person, so whatever track it takes next is them.
        """
        here = {k.id: k for k in tracks if k.confirmed}
        for p in self.known:
            if p.track not in here:
                p.track = None
        self.known = [p for p in self.known if p.track is not None or t - p.t_seen <= REMEMBER_S]
        if not keep_followed:
            self.followed = None

        by_track = {p.track: p for p in self.known if p.track is not None}
        if target is not None and target.id in here:
            now = by_track.get(target.id)
            if self.followed is not None and now is not self.followed and self.followed in self.known:
                # the selector has recognised the followed person on another track: it knows best
                if now is not None and self.followed.track is None:
                    self.known.remove(now)          # a second number for the same person
                elif now is not None:
                    now.track = self.followed.track
                self.followed.track = target.id
                by_track = {p.track: p for p in self.known if p.track is not None}

        for k in here.values():
            p = by_track.get(k.id)
            if p is None:
                if k.coasting:
                    continue
                look = self.model.embed(frame, k.box)
                p = self._returned(look, t) or self._new(t)
                p.track, by_track[k.id] = k.id, p
            if not k.coasting:
                p.t_seen = t
                if t - p.t_look >= REFRESH_S and not any(o.id != k.id and overlap(o.box, k.box) > 0.05 for o in tracks):
                    look = self.model.embed(frame, k.box)
                    if look is not None:
                        p.look = look if p.look is None else p.look + 0.3 * (look - p.look)
                        p.t_look = t
        if target is not None:
            self.followed = by_track.get(target.id, self.followed)
        return {track: p.number for track, p in by_track.items()}

    def _returned(self, look, t: float) -> Optional[_Person]:
        """The one absent person who looks like this, or None when nobody does or two do."""
        if look is None:
            return None
        scored = sorted(((self.model.similarity(p.look, look), -p.number, p) for p in self.known
                         if p.track is None and p.look is not None), reverse=True, key=lambda s: s[:2])
        if not scored or scored[0][0] < self.min_similarity:
            return None
        if len(scored) > 1 and scored[0][0] - scored[1][0] < self.margin:
            return None
        return scored[0][2]

    def _new(self, t: float) -> _Person:
        taken = {p.number for p in self.known}
        p = _Person(next(n for n in range(1, len(taken) + 2) if n not in taken), t)
        self.known.append(p)
        return p
