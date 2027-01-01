"""Somebody goes out of sight while another person is about. The drone must not take the other one for them."""
import math
import pathlib

import numpy as np
import pytest

from followdrone.behaviour import HOLD, SEARCH, Behaviour, VehicleState
from followdrone.config import load_config
from followdrone.controller import Command
from followdrone.selector import TargetSelector
from followdrone.tracker import Track

CFG = load_config(pathlib.Path(__file__).parents[1] / "config/pi5.yaml")
FRAME = np.zeros((480, 640, 3), np.uint8)


class SameClothes:
    """Everybody looks alike, so only the place can tell them apart."""
    def embed(self, frame, box):
        return np.ones(1)

    def similarity(self, a, b):
        return 1.0


def person(i, x=320.0):
    return Track(x, 240.0, 0, 0, 20, 60, 10.0, False, 9.0, id=i, label="person", confirmed=True)


def taken(ahead, side, gap, far=10.0, clothes=SameClothes):
    """Follow number 1 at `far` metres. After `gap` seconds number 2 stands this much farther and to the side."""
    s, places = TargetSelector(CFG.selector, clothes()), {1: np.array([far, 0.0]), 2: np.array([far + ahead, side])}
    for i in range(20):
        assert s.update([person(1)], FRAME, i * .03, lambda k: places[k.id], np.zeros(2)).id == 1
    t, got = 19 * .03 + .03, None
    while t < 19 * .03 + gap:
        got = s.update([], FRAME, t, lambda k: places[k.id], np.zeros(2))
        t += .03
    for i in range(10):
        got = s.update([person(2)], FRAME, t + i * .03, lambda k: places[k.id], np.zeros(2))
    return got is not None


# measured in the flight of January 1 (the fifth was 3.0 s, of which 0.7 on the old track): the distance before, and how far away the new track stood, same person
@pytest.mark.parametrize("far, gap, ahead, side", [
    (16.4, .75, -4.1, -.4), (8.8, .75, 4.6, 2.5), (8.7, 1.23, 2.9, -3.0), (9.4, 2.58, .4, -1.2), (8.8, 2.3, .3, -1.0),
    (9.0, .75, 1.6, 2.4), (15.1, .75, -4.0, .7)])
def test_the_same_person_is_taken_back(far, gap, ahead, side):
    assert taken(ahead, side, gap, far)


# the first is where it chased somebody else: 19 m away, then 6 m away on the other side
@pytest.mark.parametrize("far, gap, ahead, side", [(19.3, 2.9, -24.7, -.4), (17.4, .75, -11.0, .4), (8.5, 1.3, -5.5, 2.0),
                                                   (10.0, 1.5, 0.0, 6.0)])
def test_somebody_too_far_from_there_is_not(far, gap, ahead, side):
    assert not taken(ahead, side, gap, far)


def test_somebody_gone_for_longer_stays_lost():
    assert taken(0, 0, 2.5)
    assert not taken(0, 0, 3.5)


def test_a_glimpse_where_they_were_keeps_it_waiting_but_not_for_ever():
    """January 1: the walker was seen again for under a second, and then not for a while."""
    def back_at(seconds, glimpse, where):
        s, places = TargetSelector(CFG.selector, SameClothes()), {1: np.array([19.0, 0.0]), 2: np.array(where), 3: np.array([19.0, 1.0])}
        now = [0.0]

        def look(tracks):
            now[0] += .03
            return s.update(tracks, FRAME, now[0], lambda k: places[k.id], np.zeros(2))
        for _ in range(20):
            look([person(1)])
        start = now[0]
        while now[0] - start < seconds:
            seen = person(2)
            seen.confirmed = False                      # too short to be sure of
            look([seen] if glimpse[0] < now[0] - start < glimpse[1] else [])
        return any(look([person(3)]) is not None for _ in range(10))
    assert back_at(4.0, (1.3, 2.1), (20.0, 1.0))
    assert not back_at(4.0, (1.3, 2.1), (6.0, 1.0))         # a glimpse of somebody else
    assert not back_at(6.5, (1.0, 6.5), (20.0, 1.0))


def test_lost_straight_ahead_it_does_not_turn():
    b, state = Behaviour(CFG.behaviour), VehicleState("GUIDED", 4.0, 90.0, True, 24.0)
    b.step(Command(1.0), True, False, math.radians(-2), state, 0.0, 1 / 30)
    assert all(b.step(Command(), False, i / 30 > 3.0, None, state, i / 30, 1 / 30).is_zero for i in range(1, 300))


def test_it_turns_a_little_towards_them_and_then_holds_still():
    b, state = Behaviour(CFG.behaviour), VehicleState("GUIDED", 4.0, 90.0, True, 24.0)
    b.step(Command(1.0), True, False, math.radians(25), state, 0.0, 1 / 30)
    turned, seen = 0.0, set()
    for i in range(1, 300):
        c = b.step(Command(), False, i / 30 > 3.0, None, state, i / 30, 1 / 30)
        assert c.vx == c.vy == 0
        turned += c.yaw_rate / 30
        seen.add(b.state)
    assert 40 < math.degrees(turned) < 50 and seen == {SEARCH, HOLD} and b.state == HOLD


class Clothes:
    """Number 9 wears other clothes. Everybody else looks the same. The box's width says who it is."""
    def embed(self, frame, box):
        return np.array([round(box[2] - box[0])])

    def similarity(self, a, b):
        return 1.0 if (a[0] == 29) == (b[0] == 29) else 0.0


def seen(i, who, coasting=False, x=320.0):
    return Track(x, 240.0, 0, 0, 20 + who, 60, 10.0, coasting, 9.0, id=i, label="person", confirmed=True)


class Scene:
    """Followed at 12 m for a second, and then whatever the test shows. Places are given per track number."""
    def __init__(self, clothes=Clothes):
        self.s, self.places, self.t = TargetSelector(CFG.selector, clothes()), {1: np.array([12.0, 0.0])}, 0.0
        self.show([seen(1, 1)], 1.0)
        assert self.s.locked_id == 1

    def show(self, tracks, seconds):
        for _ in range(round(seconds * 30)):
            self.t += 1 / 30
            got = self.s.update(tracks, FRAME, self.t, lambda k: self.places[k.id], np.zeros(2))
        return got


def test_a_track_that_slid_far_away_in_a_gap_is_dropped():
    """The walker vanishes, and the tracker puts somebody in the same clothes, much farther off, on the same track."""
    a = Scene()
    a.show([seen(1, 1, coasting=True)], .2)
    for far in np.linspace(14, 21, 10):             # the tracker smooths the distance, so it does not jump there
        a.places[1] = np.array([far, 0.3])
        a.show([seen(1, 2)], 1 / 30)
    assert a.show([seen(1, 2)], 1.0) is None


def test_a_track_that_comes_back_where_it_was_is_kept():
    a = Scene()
    a.show([seen(1, 1, coasting=True)], .5)
    a.places[1] = np.array([14.0, 1.0])
    assert a.show([seen(1, 1)], 1.0).id == 1


def test_somebody_else_on_the_track_does_not_move_the_place_to_look_at():
    """Crossing flight 2: the look check dropped the passer-by, and then the walker beside them was refused."""
    a = Scene()
    a.places.update({1: np.array([12.0, -5.5]), 4: np.array([12.0, 0.6])})
    got = a.show([seen(1, 9), seen(4, 1, x=420)], 3.0)
    assert got is not None and got.id == 4


def test_a_long_doubtful_walk_widens_where_they_can_be():
    """Followed past other people for 4 s without one sure view, and then lost: they are not where they were 4 s ago."""
    a = Scene()
    for i in range(120):
        a.places[1] = np.array([12.0, 1.4 * i / 30])
        a.show([seen(1, 1), seen(5, 2)], 1 / 30)    # one right in front of the other
    a.places[6] = np.array([12.0, 6.5])
    a.show([], 1.0)
    assert a.show([seen(6, 1)], .5).id == 6


def test_a_look_alike_just_outside_is_still_a_tie():
    """The distance can be wrong, so somebody just outside the limits must not hand the lock to a look-alike inside."""
    def after(other):
        a = Scene()
        a.places.update({2: np.array([12.0, 1.0]), 3: np.array(other)})
        a.show([], 1.0)
        return a.show([seen(2, 2), seen(3, 1, x=420)], .5)
    assert after([20.0, 2.0]) is None
    assert after([-6.0, 2.0]).id == 2                   # far outside: it cannot be them


def test_somebody_in_other_clothes_does_not_keep_it_waiting():
    a = Scene()
    a.places.update({2: np.array([12.0, 1.0]), 3: np.array([12.0, 0.5])})
    a.show([], .1)
    a.show([seen(2, 9)], 3.2)
    assert a.show([seen(3, 1)], .5) is None


def test_hidden_legs_do_not_move_where_they_stand():
    """Half a person looks twice as far away by the size of the box. The top of the head says otherwise."""
    from functools import partial

    from followdrone.camera import Intrinsics
    from followdrone.controller import FollowController
    from followdrone.geometry import LEVEL, GroundPlaces, project
    cfg = load_config(pathlib.Path(__file__).parents[1] / "config/pi5_backyard_follow.yaml")
    intr, tilt, alt = Intrinsics.from_config(cfg.camera), cfg.camera.tilt_down_deg, 4.0
    metres = partial(FollowController(cfg.follow, cfg.camera).measured_m, intr=intr, frame_h=480, attitude=LEVEL, alt_m=alt)

    def place(hidden):
        top, low = (project([9.0, 0.0, alt - z], intr, tilt, LEVEL) for z in (1.7, hidden))
        h = low[1] - top[1]
        k = Track(top[0], (top[1] + low[1]) / 2, 0, 0, h / 3, h, intr.fy * 1.7 / h, False, 9.0, id=1, label="person")
        return GroundPlaces().of(k, intr, tilt, LEVEL, metres)
    assert np.hypot(*(place(0.8) - place(0.0))) < 0.5
