"""Recognise a person by a re-identification network, in the background.

The colour check (appearance.HsvHistogram) cannot tell two people in the same clothes apart. A network
trained to recognise people can, sometimes. It runs on the AI HAT next to YOLO, and the follow loop has
about 2 ms to spare per picture, so the loop never waits for it:

    Worker      a thread that turns one crop at a time into a list of numbers. Handing it a crop and
                fetching an answer are a single step each, without any lock the loop could wait on.
    Reid        what the selector asks. It collects views of the target while that is certainly the target,
                looks at people when there is doubt, and says "same", "somebody else" or nothing.
    combine     the one place where re-ID and colour are weighed against each other.

Where it is sure it overrules the colour check, in both directions: on pictures of 40 people the colour check
refused the right person in one view of four. It never overrules the place check. No answer yet, a failed chip, too few views of the target or an
unclear score all come out as None, and with None the selector does exactly what it does without re-ID.
"""
from __future__ import annotations

import math
import queue
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, List, Optional

import cv2
import numpy as np

from .appearance import crop_box
from .config import SelectorConfig
from .roster import Roster
from .tracker import Track, overlap

SHORT_GAP_S = 0.15      # a track unseen for less than this is still the same person. A guess
TOUCH = 0.05            # boxes that overlap more than this: the two may swap tracks. The selector's own limit
ALIKE_VIEW = 0.95       # a view this much like one already kept teaches nothing new. A guess
SHARP = 0.6             # a view with less detail than this part of the kept ones is smeared, and proves nothing
WAIT_S = 0.3            # somebody about to be taken back waits at most this long for the first answer about them
STEADY_LOOKS = 6        # and this many looks at least, to take somebody back wherever they stand
RIVALS = 16             # views kept of other people, seen while it was certain who the target was
RIVAL_S = 1.0           # time between them
ALONE = 0.08            # with fewer than reid_min_views of those, this is added instead of the lead over them
BETTER = 0.06           # somebody else this much more like the first views than the one followed: that one is the target
NUMBER_S = 0.1          # looks that are only for the numbers on the page come no closer together than this
MANY_LOOKS = 5          # no verdict after this many looks: look less often


def combine(colour: Optional[float], reid: Optional[float], cfg: SelectorConfig) -> Optional[bool]:
    """True: the target. False: somebody else. None: cannot tell, so the colour check decides alone.

    colour is the colour check's similarity (0..1, None when not known), reid the cosine similarity (-1..1).
    """
    if reid is None:
        return None
    share = cfg.reid_colour_share if colour is not None else 0.0
    evidence = (1.0 - share) * reid + share * (colour or 0.0)
    if evidence >= cfg.reid_same:
        return True
    if evidence <= cfg.reid_other:
        return False
    return None


def even_out(crop: np.ndarray) -> np.ndarray:
    """The crop with the usual brightness, contrast and colour balance, whatever the light was.

    This camera's pictures are tinted, and somebody in front of a window is nearly black. Without this the network found
    two people in dark shirts about as alike as two views of one of them."""
    c = crop.astype(np.float32)
    flat = c.reshape(-1, 3)
    return np.clip((c - flat.mean(0)) / np.maximum(flat.std(0), 8.0) * 58.0 + 108.0, 0, 255).astype(np.uint8)


def likeness(gallery: List[np.ndarray], view: np.ndarray) -> float:
    """How much a view looks like the kept ones: the mean of the best two, so that one bad view cannot decide."""
    best = sorted((float(g @ view) for g in gallery), reverse=True)[:2]
    return sum(best) / len(best)


def detail(crop: np.ndarray) -> float:
    """How sharp a crop is, whatever its size and contrast. Motion smears a person, and then nobody looks like the target."""
    g = cv2.resize(crop, (24, 48), interpolation=cv2.INTER_AREA).mean(axis=2)
    return float((np.abs(np.diff(g, axis=0)).mean() + np.abs(np.diff(g, axis=1)).mean()) / max(g.std(), 1.0))


class Worker:
    """encode(crop) on its own thread, one crop at a time. The methods are for the follow loop only."""

    def __init__(self, encode: Callable[[np.ndarray], np.ndarray], clock: Callable[[], float] = time.monotonic,
                 start: bool = True):
        self.encode, self.clock = encode, clock
        self.busy = False                   # a crop is out. Only the loop writes this
        self.rest_until, self.in_a_row = -math.inf, 0
        self.asked = self.answered = self.failed = 0
        self.last_error = ""
        self.ms = deque(maxlen=1000)        # how long each crop took, on the chip and in Python
        self._in, self._out = queue.SimpleQueue(), deque()
        self._thread = None
        if start:                           # tests call work() themselves, whenever the answer should come
            self._thread = threading.Thread(target=self._run, name="re-id", daemon=True)
            self._thread.start()

    def ready(self) -> bool:
        return not self.busy and self.clock() >= self.rest_until

    def ask(self, crop: np.ndarray, about) -> None:
        self.busy = True
        self.asked += 1
        self._in.put((crop, about))

    def answer(self):
        """(about, vector, detail) when the crop is done, else None. The vector is None when it failed."""
        if not self._out:
            return None
        about, vec, sharp, ms, error = self._out.popleft()
        self.busy = False
        if vec is None:                     # rest longer each time: 1, 2, 4 ... 30 s
            self.failed += 1
            self.last_error = error
            self.rest_until = self.clock() + min(2.0 ** self.in_a_row, 30.0)
            self.in_a_row = min(self.in_a_row + 1, 10)
        else:
            self.answered += 1
            self.in_a_row = 0
            self.ms.append(ms)
        return about, vec, sharp

    def _run(self):
        while self.work():
            pass

    def work(self) -> bool:
        """One crop, on the worker's thread. False when told to stop."""
        job = self._in.get()
        if job is None:
            return False
        crop, about = job
        tic, vec, sharp, error = time.perf_counter(), None, 0.0, ""
        try:
            v = np.asarray(self.encode(crop), dtype=np.float32).ravel()
            n = float(np.linalg.norm(v))
            if 0.0 < n < math.inf:
                sharp, vec = detail(crop), v / n
            else:
                error = "the network gave no usable numbers"
        except Exception as e:              # an extra check only: it must never take the flight down
            error = f"{type(e).__name__}: {e}"
        self._out.append((about, vec, sharp, (time.perf_counter() - tic) * 1000.0, error))
        return True

    def close(self):
        self._in.put(None)
        if self._thread is not None:
            self._thread.join(timeout=0.5)

    def summary(self) -> str:
        ms = f", {np.median(self.ms):.1f} ms each (longest {max(self.ms):.1f})" if self.ms else ""
        return (f"re-ID: asked {self.asked}, answered {self.answered}, failed {self.failed}{ms}"
                + (f", last error {self.last_error}" if self.last_error else ""))


@dataclass
class Looks:
    """What re-ID saw of one track since that track last touched another."""
    scores: deque = field(default_factory=lambda: deque(maxlen=8))
    first: deque = field(default_factory=lambda: deque(maxlen=8))       # and compared with the first views alone
    n: int = 0
    asked_at: float = -math.inf
    total: float = 0.0              # the sum of all scores, and when the first and the last of those pictures were taken
    first_at: float = math.inf
    last_at: float = -math.inf


@dataclass
class About:
    """What a crop was taken for. An answer that no longer fits is thrown away."""
    lock: int                       # which lock it belongs to
    track: int
    looks: Optional[Looks] = None   # None: a view to learn from
    spell: int = 0                  # for learning: the spell of certainty it was taken in
    rival: bool = False             # a view of somebody who is certainly not the target
    number: bool = False            # only to find out which number this person has


class Reid:
    """The re-ID side of one lock. The selector calls, for every picture: notice, says (as often as it likes), look."""

    def __init__(self, cfg: SelectorConfig, worker: Worker):
        self.cfg, self.worker = cfg, worker
        self.lock = self.spell = 0
        self.roster = Roster()                  # the lasting numbers of everybody seen. A new lock does not forget those
        self.numbered_at = -math.inf
        self.release()

    def release(self):
        """Forget the target. A crop still being worked on belongs to the old lock and is not listened to."""
        self.lock += 1
        self.roster.forget_target()
        self.gallery: List[np.ndarray] = []     # views of the target, one length each
        self.sharp = deque(maxlen=self.cfg.reid_max_views)      # and how much detail they had
        self.firsts: List[np.ndarray] = []      # the views from before anything could have swapped the target
        self.first_score: Optional[float] = None        # how much the followed one looked like those, when last looked at
        self.better: Optional[int] = None       # a track that looks more like those than the followed one does
        self.rivals = deque(maxlen=RIVALS)      # views of the others
        self.looks = {}                         # track number -> Looks
        self.first = self.spell + 1             # the spell of certainty that began with the lock
        self.sure = True                        # nothing has happened since the lock that could have swapped the target
        self.last_score: Optional[float] = None         # of the target itself, when last looked at
        self.here = {}
        self.maybe = set()                      # tracks that touched the target since it was last certain
        self.touching = set()                   # tracks that touch another one in this picture
        self.learned_at = self.rival_at = -math.inf

    # ------------------------------------------------------------------ before the selector decides
    def notice(self, tracks: List[Track], target_id: Optional[int], colour: Optional[float] = None) -> bool:
        """Take in an answer, and see who touches whom: after that, what was known about them may be wrong.

        colour is what the colour check last thought of the target. True when re-ID has just become certain of it again."""
        self.roster.notice(tracks)
        by_id = self.here = {k.id: k for k in tracks}
        self._listen()
        self.looks = {i: v for i, v in self.looks.items() if i in by_id}
        self.touching = set()
        for n, a in enumerate(tracks):
            for b in tracks[n + 1:]:
                if overlap(a.box, b.box) >= TOUCH:
                    self.touching |= {a.id, b.id}
                    if target_id in (a.id, b.id):
                        self.maybe.add(b.id if a.id == target_id else a.id)
        for i in self.touching:
            self.looks.pop(i, None)
        target = by_id.get(target_id)
        if self.better is not None and (self.better not in by_id or self._is_better(target_id) is False):
            self.better = None
        if target is None or target.id in self.touching:
            self.sure = False
        elif target.coasting and target.since_seen_s > SHORT_GAP_S:
            self.sure = False                   # the tracker may put somebody else on the same track
            self.looks.pop(target.id, None)
        elif self.sure and colour is not None and colour < self.cfg.min_similarity - self.cfg.audit_slack:
            self.sure = False                   # the colours have changed: a shadow, or somebody else
        elif self.better is not None and self._is_better(target.id) is None:
            self.sure = False                   # two to choose from: compare them first
        elif (not self.sure and self.better is None and not self._unseen(target.id)
              and self._verdict(target.id, colour, self.cfg.reid_votes, 1)):
            self._certain(target.id)
            return len(self.gallery) >= self.cfg.reid_min_views
        return False

    def _certain(self, track_id: int):
        self.sure = True
        self.spell += 1
        self.maybe = set()
        self.looks.pop(track_id, None)

    def _listen(self):
        got = self.worker.answer()
        if got is None:
            return
        about, vec, sharp = got
        if vec is not None:
            sure = self.sure and about.lock == self.lock and about.spell == self.spell
            self.roster.seen(about.track, vec, sharp, sure and about.looks is None and not about.rival and not about.number
                             and self.knows() and self._evidence(vec) >= self.cfg.reid_take)
        if about.number:
            return
        if vec is None or about.lock != self.lock or self.gallery and vec.shape != self.gallery[0].shape:
            return
        if about.looks is None:
            if self.sure and about.spell == self.spell:
                if about.rival:
                    like = likeness(self.firsts, vec) if len(self.firsts) >= self.cfg.reid_min_views else -1.0
                    if self.first_score is not None and like >= self.first_score + BETTER and about.track in self.here:
                        self.better, self.sure = about.track, False     # the two have swapped, maybe: look at both
                        self.looks.pop(about.track, None)
                    elif not self.rivals or max(float(g @ vec) for g in self.rivals) <= ALIKE_VIEW:
                        self.rivals.append(vec)
                elif not self.knows():
                    self._learn(vec, sharp)
                elif sharp >= SHARP * float(np.median(self.sharp)):
                    self.last_score = score = self._evidence(vec)
                    self.first_score = likeness(self.firsts, vec)
                    if score <= self.cfg.reid_keep:
                        self.sure = False       # the tracker may have slid on to somebody else: look properly
                    elif score >= (self.cfg.reid_take if self.spell <= self.first else self.cfg.reid_same):
                        self._learn(vec, sharp)
        elif sharp < SHARP * float(np.median(self.sharp or [0.0])):
            return
        elif self.looks.get(about.track) is about.looks and self.gallery:    # else the track has gone, or has touched another
            about.looks.scores.append(self._evidence(vec))
            about.looks.first.append(likeness(self.firsts or self.gallery, vec))
            about.looks.n += 1
            about.looks.total += about.looks.scores[-1]
            about.looks.first_at = min(about.looks.first_at, about.looks.asked_at)
            about.looks.last_at = about.looks.asked_at

    def _evidence(self, vec: np.ndarray) -> float:
        """How much a view looks like the target, and how much more than like the other people seen so far."""
        own = likeness(self.gallery, vec)
        return own + (own - likeness(self.rivals, vec) if len(self.rivals) >= self.cfg.reid_min_views else ALONE)

    def _learn(self, vec: np.ndarray, sharp: float):
        enough = len(self.gallery) >= self.cfg.reid_min_views
        if enough and max(float(g @ vec) for g in self.gallery) > ALIKE_VIEW:
            return
        if len(self.gallery) >= self.cfg.reid_max_views:
            # the views from before anything could have swapped stay: those are certainly the target
            del self.gallery[min(self.cfg.reid_max_views // 2, len(self.gallery) - 1)]
        self.gallery.append(vec)
        if self.spell <= self.first and len(self.firsts) < self.cfg.reid_max_views:
            self.firsts.append(vec)
        self.sharp.append(sharp)

    # ------------------------------------------------------------------ while the selector decides
    def says(self, track_id: int, colour: Optional[float] = None, votes: int = 1) -> Optional[bool]:
        """Whether this track is the target, from at least `votes` looks. None: nothing to say."""
        return self._verdict(track_id, colour, votes, self.cfg.reid_min_views)

    def score(self, track_id: int, votes: int = 1) -> Optional[float]:
        """How much a track looks like the target, over its last looks. None before there are `votes` of them."""
        seen = self.looks.get(track_id)
        if seen is None or len(seen.scores) < max(votes, 1) or len(self.gallery) < self.cfg.reid_min_views:
            return None
        return sum(seen.scores) / len(seen.scores)

    def steadily(self, track_id: int, seconds: float) -> bool:
        """It looked like the target on average over all its looks, and for at least this long.

        Somebody else can look like the target for a moment, in one pose. A drone that turns round and round gives
        them many such moments."""
        seen = self.looks.get(track_id)
        if seen is None or seen.n < STEADY_LOOKS or not self.knows():
            return False
        looked = seen.last_at - seen.first_at
        need = float(np.interp(looked, (seconds, max(self.cfg.reid_far_long_s, seconds)), (self.cfg.reid_far, self.cfg.reid_far_long)))
        return looked >= seconds and seen.total / seen.n >= need

    def knows(self) -> bool:
        """Enough views of the target are kept to recognise it by."""
        return len(self.gallery) >= self.cfg.reid_min_views

    def unconvinced(self, track_id: int) -> bool:
        """Not enough like the target to take them back on the colours' word, or not looked at, though that was possible."""
        score = self.score(track_id)
        if score is None:
            return self.knows() and self.worker.in_a_row == 0
        return score < self.cfg.reid_take

    def _unseen(self, target_id: int) -> bool:
        """Somebody else in view has hardly been looked at. Two people can both look enough like the target alone."""
        need, mine = max(self.cfg.reid_votes, 1), self.looks.get(target_id)
        if mine is None or mine.n >= 3 * need:              # waited long enough: some people cannot be looked at
            return False
        return any(k.confirmed and not k.coasting and i != target_id and i not in self.touching
                   and k.h >= self.cfg.reid_min_height_px and (i not in self.looks or self.looks[i].n < need)
                   for i, k in self.here.items())

    def _is_better(self, target_id: Optional[int]) -> Optional[bool]:
        """Whether `better` is the target rather than the followed track. None: not enough looks at both yet."""
        lead = self._lead(target_id, self.better)
        return None if lead is None else lead <= -BETTER

    def _lead(self, target_id: Optional[int], other: Optional[int] = None) -> Optional[float]:
        """How much more the followed track looks like the first views than the other one does, or than anybody in view."""
        need = max(self.cfg.reid_votes, 1)
        mine = self.looks.get(target_id)
        rest = [float(np.mean(v.first)) for i, v in self.looks.items()
                if i != target_id and len(v.first) >= need and (other is None or i == other)]
        if mine is None or len(mine.first) < need or not rest or len(self.firsts) < self.cfg.reid_min_views:
            return None
        return float(np.mean(mine.first)) - max(rest)

    def lets_go(self, track_id: int, colour: Optional[float]) -> bool:
        """The followed track is somebody else. While it is not certain who it is, less is needed to say so."""
        votes = self.cfg.reid_drop_votes
        if votes < 1:
            return False
        lead = None if self.sure else self._lead(track_id)
        if lead is not None and lead <= -BETTER:
            # somebody else was followed for a while: what was learned from them has to go
            self.gallery, self.better = list(self.firsts), None
            self.sharp = deque(list(self.sharp)[:len(self.gallery)], maxlen=self.cfg.reid_max_views)
            self.rivals.clear()
            self.looks.clear()
            self.sure, self.first_score = False, None
            return True
        score = self.score(track_id, votes)
        return self.says(track_id, colour, votes) is False or (
            not self.sure and score is not None and score < self.cfg.reid_keep)

    def pending(self, track_id: int, t: float) -> bool:
        """A first answer about this track is on its way. Never for long, and never while the chip is failing."""
        seen = self.looks.get(track_id)
        return (self.worker.busy and self.worker.in_a_row == 0 and seen is not None and seen.n == 0
                and 0 <= t - seen.asked_at < WAIT_S)

    def _verdict(self, track_id, colour, votes, views) -> Optional[bool]:
        seen = self.looks.get(track_id)
        if seen is None or votes < 1 or len(seen.scores) < votes or len(self.gallery) < max(views, 1):
            return None
        return combine(colour, sum(seen.scores) / len(seen.scores), self.cfg)

    # ------------------------------------------------------------------ after the selector has decided
    def look(self, frame, target: Optional[Track], clear_view: bool, candidates: List[Track], t: float,
             others: List[Track] = ()):
        """Hand over at most one crop: a view of the target to keep, or somebody there is doubt about."""
        if frame is None or not self.worker.ready():
            return
        if target is not None:
            if target.coasting or target.id in self.touching:
                return
            if not self.sure and not self.gallery and clear_view:
                self.sure = True                # nothing learned yet, so there is nothing to compare with either
                self.spell += 1
            if self.sure:
                hurry = len(self.gallery) < self.cfg.reid_min_views         # the walker may be lost soon after the lock
                if clear_view and t - self.learned_at >= self.cfg.reid_learn_s * (0.3 if hurry else 1.0):
                    crop = self._crop(frame, target, whole=True)
                    if crop is not None:
                        self.learned_at = t
                        self.worker.ask(crop, About(self.lock, target.id, None, self.spell))
                        return
                if clear_view and not hurry and t - self.rival_at >= RIVAL_S:
                    there = sorted((k for k in others if not k.coasting and k.id not in self.touching), key=lambda k: -k.h)
                    crop = self._crop(frame, there[0]) if there else None
                    if crop is not None:
                        self.rival_at = t
                        self.worker.ask(crop, About(self.lock, there[0].id, None, self.spell, True))
                return
            candidates = [target] + [k for k in self.here.values() if k.confirmed and k.id != target.id]
        elif len(self.gallery) < self.cfg.reid_min_views:
            return
        due = []
        for k in candidates:
            seen = self.looks.setdefault(k.id, Looks())
            slow = target is not None and seen.n >= (MANY_LOOKS if k is target else self.cfg.reid_votes)
            if (not k.coasting and k.id not in self.touching
                    and t - seen.asked_at >= (self.cfg.reid_learn_s if slow else self.cfg.reid_doubt_s)):
                due.append((seen.asked_at, k.id, k, seen))
        for _at, _id, k, seen in sorted(due, key=lambda d: d[:2]):       # whoever has waited longest
            crop = self._crop(frame, k)
            if crop is not None:
                seen.asked_at = t
                self.worker.ask(crop, About(self.lock, k.id, seen))
                return

    def number(self, frame, tracks: List[Track], t: float):
        """{track id: the person's lasting number, None while not clear}. Uses the worker only when nothing else did."""
        if frame is not None and self.worker.ready() and t - self.numbered_at >= NUMBER_S:
            k = self.roster.wants(tracks, t)
            if k is not None:
                self.numbered_at = t
                self.roster.asked(k.id, t)
                crop = self._crop(frame, k)
                if crop is not None:
                    self.worker.ask(crop, About(self.lock, k.id, number=True))
        return self.roster.numbers()

    def _crop(self, frame, track: Track, whole: bool = False) -> Optional[np.ndarray]:
        """The person's whole box, copied: the camera writes the next picture into the same memory."""
        h, w = frame.shape[:2]
        x0, y0, x1, y1 = track.box
        if track.h < self.cfg.reid_min_height_px or whole and (x0 < 0 or y0 < 0 or x1 > w or y1 > h):
            return None
        patch = crop_box(frame, track.box, x_keep=(0.0, 1.0), y_keep=(0.0, 1.0))
        return None if patch is None or patch.mean() < self.cfg.reid_min_light else patch.copy()

    def close(self):
        self.worker.close()

    def summary(self) -> str:
        return self.worker.summary()


def make_reid(cfg: SelectorConfig, hailo=None, encode: Optional[Callable[[np.ndarray], np.ndarray]] = None):
    """The re-ID named in selector.reid, or None. encode can replace the network (the tests do)."""
    if cfg.reid in ("", "none"):
        return None
    if cfg.reid != "hailo":
        raise ValueError(f"unknown selector.reid '{cfg.reid}', choose hailo or none")
    if cfg.appearance in ("", "none"):
        raise ValueError("selector.reid only adds to the colour check: set selector.appearance to hsv")
    if not cfg.reid_other < cfg.reid_same:
        raise ValueError("selector.reid_other must be below selector.reid_same")
    if encode is None:
        if hailo is None or not hailo.reid_model:
            raise ValueError("selector.reid: hailo needs hailo.reid_model, a re-identification .hef")
        from .hailo import ReidEncoder              # only on the Pi
        encode = ReidEncoder(hailo.reid_model, hailo.timeout_ms).encode
        encode(np.zeros((256, 128, 3), np.uint8))   # the first run is the slow one: have it on the ground
    return Reid(cfg, Worker(encode))
