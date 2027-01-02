"""Turning round on the spot to find somebody who ran past: which way, when it stops, and who is taken back."""
import math
import pathlib

import numpy as np
import pytest

from followdrone.behaviour import FOLLOW, HOLD, IDLE, SEARCH, Behaviour, VehicleState
from followdrone.config import load_config
from followdrone.controller import Command

from followdrone.reid import Looks

from test_reid import TWIN, WALKER, Scene
from test_tracking import BLUE

CONFIG = pathlib.Path(__file__).parents[1] / "config"
CFG = load_config(CONFIG / "pi5_backyard_search.yaml")
DT = 1 / 30


class Drone:
    """Turns as it is told, and knows its heading."""

    def __init__(self, azimuth=0.1, range_m=8.0, cfg=CFG.behaviour):
        self.b, self.t, self.heading, self.mode, self.volts = Behaviour(cfg), 0.0, 3.0, "GUIDED", 24.0
        self.step(target=True, azimuth=azimuth, range_m=range_m)
        assert self.b.state == FOLLOW

    def step(self, target=False, azimuth=None, range_m=None, can_return=True, maybe=None, expected=None):
        c = self.b.step(Command(1.0) if target else Command(), target, not target and self.t > 3.0, azimuth,
                        VehicleState(self.mode, 3.5, None, True, self.volts), self.t, DT, range_m,
                        can_return and not target, maybe, self.heading, expected)
        if not target:
            assert c.vx == c.vy == c.vz == 0                # on the spot, whatever happens
            self.heading = math.remainder(self.heading + c.yaw_rate * DT, 2 * math.pi)
        self.t += DT
        return c.yaw_rate

    def go(self, seconds, **k):
        return [self.step(**k) for _ in range(round(seconds / DT))]


def degrees(rates):
    return math.degrees(sum(rates) * DT)


@pytest.mark.parametrize("azimuth, way", [(0.3, 1), (-0.3, -1)])
def test_somebody_who_went_past_is_looked_for_at_once_on_the_side_they_left(azimuth, way):
    d = Drone(azimuth, range_m=3.0)
    assert d.step() * way == CFG.behaviour.search_round_rate and d.b.state == SEARCH
    assert degrees(d.go(8)) * way > 200                     # today: no farther than 45


def test_lost_far_ahead_it_waits_first_because_they_may_come_back_there():
    d = Drone()
    assert set(d.go(7.5)) == {0.0}
    assert min(d.go(5)[30:]) > 0


def test_after_a_full_turn_it_rests_where_they_were_lost():
    d = Drone(range_m=3.0)
    rates = d.go(14)
    rest = rates.index(0.0)
    assert 355 < degrees(rates[:rest]) < 365 and not any(rates[rest:rest + 30])
    assert d.go(3)[-1] > 0                                  # and then goes round again


def test_it_faces_where_they_are_predicted_to_be_and_then_goes_round():
    d, place = Drone(), 5.0                                 # a fixed direction, 115 degrees to the right of the nose
    for _ in range(round(7 / DT)):
        d.step(expected=math.remainder(place - d.heading, 2 * math.pi))
    assert abs(math.remainder(place - d.heading, 2 * math.pi)) < 0.05
    d.go(1.1, expected=0.0)
    assert min(d.go(5, expected=0.0)) == CFG.behaviour.search_round_rate


def test_it_faces_somebody_who_may_be_them_but_not_for_ever():
    d = Drone(range_m=3.0)
    d.go(1)
    assert d.step(maybe=(5, -0.4, False)) < 0 and d.step(maybe=(5, 0.0, False)) == 0
    assert set(d.go(CFG.behaviour.search_look_s - 0.3, maybe=(5, 0.0, False))) == {0.0}
    assert d.go(1, maybe=(5, 0.0, False))[-1] > 0


def test_it_never_turns_away_from_somebody_where_it_lost_them():
    """January 2: somebody ran at the drone, and it dropped them while they were in plain view."""
    d = Drone(range_m=3.0)
    assert set(d.go(20, maybe=(5, 0.0, True))) == {0.0}


def test_it_stops_when_the_pilot_takes_over_when_the_wait_ends_and_when_the_battery_is_low():
    for name, state in (("mode", IDLE), ("wait", HOLD), ("battery", HOLD)):
        d = Drone(range_m=3.0)
        assert d.go(4)[-1] > 0
        if name == "mode":
            d.mode = "LOITER"
        if name == "battery":
            d.volts = 20.0
            d.go(CFG.behaviour.battery_low_s + 0.1)
        assert set(d.go(3, can_return=name != "wait")) == {0.0} and d.b.state == state, name


def test_without_the_setting_nothing_changes():
    d = Drone(range_m=3.0, cfg=load_config(CONFIG / "pi5_backyard_backoff_medium.yaml").behaviour)
    assert set(d.go(20)) == {0.0} and d.b.state == HOLD


def test_it_is_refused_without_re_id():
    with pytest.raises(ValueError, match="search_round"):
        load_config(CONFIG / "pi5_backyard_backoff_medium.yaml", {"behaviour": {"search_round": True}})


def test_the_file_differs_only_in_re_id_and_the_turn():
    mine, back = load_config(CONFIG / "pi5_backyard_search.yaml"), load_config(CONFIG / "pi5_backyard_backoff_medium.yaml")
    reid = load_config(CONFIG / "pi5_backyard_follow_reid.yaml")
    assert mine.behaviour.search_round and mine.selector.reid_far_s > 0 and mine.hailo == reid.hailo
    mine.behaviour.search_round, mine.selector.reid_far_s, mine.hailo = False, 0.0, back.hailo
    assert mine.selector == reid.selector
    mine.selector = back.selector
    assert mine == back


# ---------------------------------------------------------------- who is taken back
def behind(colour, far_s=1.5, likeness=None, seconds=3.0):
    """Lost 3 m ahead, and ten seconds later somebody stands 9 m behind."""
    a = Scene(reid_wait_s=30.0, reid_far_s=far_s, **({"encode": likeness} if likeness else {}))
    where = {1: np.array([3.0, 0.0]), 7: np.array([-9.0, 0.0])}
    update = a.sel.update
    a.sel.update = lambda tracks, frame, t: update(tracks, frame, t, lambda k: where[k.id], np.zeros(2))
    a.show(40, (1, 320, WALKER))
    a.show(300)
    assert a.sel.gave_up
    return a, a.show(round(seconds * 30), (7, 320, colour))


def test_the_walker_is_taken_back_behind_the_drone_but_not_on_a_short_look():
    a, out = behind(WALKER)
    assert out[-1] == 7 and 45 <= out.index(7) < 75 and a.sel.last_place[1][0] == -9.0
    assert a.show(60, (7, 320, WALKER))[-1] == 7            # and kept
    assert set(behind(WALKER, far_s=0.0)[1]) == {None}      # today


@pytest.mark.parametrize("colour", [TWIN, BLUE])
def test_nobody_else_is(colour):
    assert set(behind(colour)[1]) == {None}


def test_other_clothes_are_refused_even_when_re_id_is_sure():
    alike = lambda crop: np.array([1.0, 0.1, 0.1])
    assert behind(WALKER, likeness=alike)[1][-1] == 7 and set(behind(BLUE, likeness=alike)[1]) == {None}


def test_who_only_looked_like_them_for_a_moment_is_refused():
    """A drone that goes round and round gives a stranger many moments."""
    looks = []

    def moody(crop):
        who = int(crop[crop.shape[0] // 2, crop.shape[1] // 2, 0])
        if who == WALKER[0]:
            return np.array([1.0, 0.0])
        looks.append(who)
        return np.array([1.0, 0.0]) if len(looks) % 20 < 6 else np.array([0.3, 1.0])
    a, out = behind(TWIN, likeness=moody, seconds=6.0)
    assert len(looks) > 30 and set(out) == {None}


def test_a_longer_look_needs_less():
    a = Scene(reid_far_s=1.5)
    a.reid.gallery = [np.zeros(4)] * 3
    sure = lambda mean, seconds: (a.reid.looks.update({5: Looks(n=10, total=10 * mean, first_at=2.0, last_at=2.0 + seconds)})
                                  or a.reid.steadily(5, 1.5))
    assert not sure(0.99, 1.4) and sure(0.89, 1.6)
    assert not sure(0.82, 1.6) and sure(0.82, 4.0) and not sure(0.79, 30.0)


def test_nobody_is_taken_while_somebody_else_looks_nearly_as_much_like_them():
    a, _out = behind(WALKER, seconds=0.0)
    a.sel.update = type(a.sel).update.__get__(a.sel)
    assert set(a.show(150, (7, 200, WALKER), (8, 440, WALKER))) == {None} and a.sel.judged[3] == "tie"
