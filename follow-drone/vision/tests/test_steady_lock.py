"""Keeping the lock when the camera changes its brightness, and still not going along with somebody else.

On January 2 the drone let go of a walker in plain view seven times, mostly just after they had come close: the colour
check took a change of brightness for another person.
"""
import numpy as np
import pytest

from followdrone.appearance import HsvHistogram
from followdrone.config import SelectorConfig, TrackerConfig
from followdrone.detector import Detection
from followdrone.selector import TargetSelector
from followdrone.tracker import MultiTracker

# The flight of January 2 from 3 s before the loss at 467.8 s: seconds, then the person's box (middle, width, height).
# The person had run at the drone, which was braking: the box slides up the picture and shrinks.
RUN_AT_IT = [
    (0.03, 312, 302, 35, 94), (0.16, 313, 313, 37, 102), (0.3, 313, 312, 37, 102), (0.43, 313, 313, 36, 98),
    (0.56, 313, 316, 37, 106), (0.7, 314, 318, 36, 105), (0.83, 315, 319, 33, 99), (0.96, 316, 314, 34, 103),
    (1.1, 315, 305, 38, 101), (1.23, 315, 297, 38, 99), (1.36, 314, 287, 34, 96), (1.5, 313, 283, 33, 104),
    (1.63, 312, 277, 33, 96), (1.76, 313, 275, 29, 95), (1.9, 314, 263, 29, 91), (2.03, 315, 248, 29, 88),
    (2.16, 314, 234, 29, 87), (2.3, 314, 222, 28, 82), (2.43, 314, 211, 27, 80), (2.56, 315, 198, 26, 80),
    (2.7, 315, 188, 25, 77), (2.83, 315, 181, 25, 75), (2.96, 316, 176, 26, 74), (3.1, 317, 172, 26, 73),
    (3.23, 318, 171, 25, 73), (3.36, 317, 177, 26, 71), (3.5, 318, 187, 22, 72), (3.66, 317, 199, 24, 70),
    (3.8, 318, 203, 25, 74), (3.93, 317, 207, 24, 72)]
LOSS = 3.0

# darker and a little more vivid, as this camera does to a dark shirt: its likeness to itself falls under 0.5
GREY, DARKER, BLUE = (78, 76, 74), (46, 42, 38), (200, 60, 30)
CLOTH = np.random.default_rng(1).normal(0, 5, (480, 640, 1))     # cloth is never one flat colour


def draw(people):
    """people: (x, y, w, h, colour), the nearest last."""
    f = np.full((480, 640, 3), 150.0)
    for x, y, w, h, colour in people:
        part = np.s_[max(int(y - h / 2), 0):int(y + h / 2), max(int(x - w / 2), 0):int(x + w / 2)]
        f[part] = np.array(colour) + CLOTH[part]
    return np.clip(f, 0, 255).astype(np.uint8)


def darken(t):
    """The target's grey clothes while the camera lowers its brightness in the 0.3 s after t = 0."""
    return tuple(np.interp(t, (0, 0.3), (a, b)) for a, b in zip(GREY, DARKER))


class Run:
    def __init__(self, **k):
        self.tracker, self.selector = MultiTracker(TrackerConfig()), TargetSelector(SelectorConfig(**k), HsvHistogram())

    def step(self, t, drawn, seen):
        """The x of the one followed, or None. drawn: what the camera shows; seen: what the detector found."""
        tracks = self.tracker.update([Detection(*p[:4], 0.9, None, "person") for p in seen], t)
        got = self.selector.update(tracks, draw(drawn), t)
        return None if got is None else got.cx


def run_at_it(**k):
    """The flight's boxes while the picture gets darker. When and why the lock was lost, or None."""
    run, at = Run(**k), np.array(RUN_AT_IT, dtype=float)
    for t in np.arange(0, at[-1, 0], 1 / 30):
        me = (*(np.interp(t, at[:, 0], at[:, i]) for i in range(1, 5)), darken(t - LOSS + 0.85))
        if run.step(t, [me], [me]) is None and t > 0.5:
            return t, run.selector.why
    return None


def test_the_lock_is_kept_after_running_at_the_drone():
    assert run_at_it() is None


def test_that_case_is_the_one_that_was_lost_in_flight():
    """Without the new rule the same pictures lose it, about when the flight did, and the log says why."""
    when, why = run_at_it(steady_s=0.0)
    assert abs(when - LOSS) < 0.5 and why == "colour"


def held_by_somebody_in_front(slide_s, seen_coming=False):
    """Somebody slides in front of the target in slide_s seconds and stays there. Are they followed at the end?"""
    run, got = Run(), None
    for i in range(180):
        t = i / 30
        x = np.interp(t - 2, (-4, slide_s), (320 - 26 * (4 + slide_s) / slide_s, 320))
        target, front = (320, 240, 26, 76, GREY), (x, 240, 26, 76, BLUE)
        inside = bool(x > 20)
        seen = [front] if x > 307 else [target] + [front] * (seen_coming and inside)
        got = run.step(t, [target] + [front] * inside, seen)
    return got is not None


@pytest.mark.parametrize("slide_s", [0.15, 0.25, 0.35])
def test_somebody_never_detected_who_steps_in_front_is_let_go(slide_s):
    assert not held_by_somebody_in_front(slide_s)


@pytest.mark.parametrize("slide_s", [0.35, 0.7, 1.5])
def test_somebody_seen_coming_who_stops_in_front_is_let_go_however_slowly(slide_s):
    assert not held_by_somebody_in_front(slide_s, seen_coming=True)


@pytest.mark.parametrize("light", [False, True])
def test_two_people_crossing(light):
    """The target stands and the other walks past in front. Never followed instead, also when the light changes first."""
    run, wrong, end = Run(), 0, None
    for i in range(240):
        t = i / 30
        me, other = (320, 240, 26, 76, darken(t - 1) if light else GREY), (120 + 50 * t, 240, 26, 76, BLUE)
        hidden = abs(other[0] - 320) < 13
        end = run.step(t, [me, other], [other] if hidden else [me, other] if i > 15 else [me])
        wrong += end is not None and abs(end - other[0]) < 8 and abs(other[0] - 320) > 26
    assert wrong == 0 and end is not None and abs(end - 320) < 10


def test_after_a_loss_only_the_sure_look_counts():
    """What was learned while the light changed could fit somebody in darker clothes as well."""
    run, sel = Run(template_rate=0.02), None
    for i in range(75):
        me = (320, 240, 26, 76, darken(i / 30 - 2))
        run.step(i / 30, [me], [me])
    sel = run.selector
    like = sel.appearance.similarity
    assert sel.status == "locked" and like(sel.template, sel.first_look) < like(sel.sure_look, sel.first_look)
    for i in range(75, 100):
        run.step(i / 30, [], [])
    assert sel.seeking and sel.template is sel.sure_look


def test_a_gap_ends_the_unbroken_view():
    """Out of sight for a moment, and somebody else may be on the same track: the colours decide again."""
    run, got = Run(), None
    for i in range(150):
        t = i / 30
        me = (320, 240, 26, 76, GREY if t < 2 else BLUE)
        got = run.step(t, [me], [] if 2 <= t < 2.2 else [me])
    assert got is None


def broken_by(change):
    """The target's colours go off at 2 s, for good, and `change` happens with them. What ended the view, and is the lock kept?"""
    run, why, got = Run(), "", None
    for i in range(120):
        t = i / 30
        me = (320, 240, 26, 76, darken(t - 2))
        drawn, seen = change(t, me)
        got = run.step(t, drawn, seen)
        why = why or run.selector.broke
    return why, got is not None


@pytest.mark.parametrize("why, kept, change", [
    ("", True, lambda t, me: ([me], [me])),
    ("gap", False, lambda t, me: ([me], [] if 2.15 < t < 2.2 else [me])),
    ("near", False, lambda t, me: ([me], [me] + [(365, 240, 26, 76)] * (t > 2.1))),
    ("look", False, lambda t, me: ([(*me[:4], BLUE if t > 2 else GREY)], [me])),
    ("size", False, lambda t, me: ([me], [(*me[:2], 26, 140 if t > 2.1 else 76)])),
    ("size", False, lambda t, me: ([me], [(*me[:2], 70 if t > 2.1 else 26, 76)])),      # two people in one box
    ("", True, lambda t, me: ([me], [(*me[:2], 44 if t > 2.1 else 26, 76)])),           # arms out, or turned round
])
def test_what_ends_the_unbroken_view_is_said(why, kept, change):
    assert broken_by(change) == (why, kept)
