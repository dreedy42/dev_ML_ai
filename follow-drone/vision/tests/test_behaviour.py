"""The layer above the controller: when to follow, search, hold, and the hard limits."""
import math

import pytest

from followdrone.behaviour import FOLLOW, HOLD, IDLE, SEARCH, WAITING, Behaviour, VehicleState
from followdrone.config import BehaviourConfig
from followdrone.controller import Command

GO = Command(1.0, 0.0, 0.3, 0.2)        # what the follow controller would like to do


def guided(alt_m=5.0, **kw):
    return VehicleState(mode="GUIDED", alt_m=alt_m, **kw)


def test_outside_guided_nothing_moves():
    b = Behaviour(BehaviourConfig())
    assert b.step(GO, True, False, 0.1, VehicleState(mode="LOITER"), 0.0, 0.05).is_zero
    assert b.state == IDLE


def test_follows_while_the_target_is_locked():
    b = Behaviour(BehaviourConfig())
    assert b.step(GO, True, False, 0.1, guided(), 0.0, 0.05) == GO
    assert b.state == FOLLOW


def test_without_a_lock_it_waits():
    b = Behaviour(BehaviourConfig())
    assert b.step(GO, False, False, None, guided(), 0.0, 0.05).is_zero
    assert b.state == WAITING


def test_lost_target_turns_towards_where_it_was_then_holds():
    cfg = BehaviourConfig(search_s=2.0, search_yaw_rate=0.5)
    b = Behaviour(cfg)
    b.step(GO, True, False, -0.4, guided(), 0.0, 0.05)              # last seen to the left
    cmd = b.step(GO, False, False, None, guided(), 0.1, 0.05)
    assert b.state == SEARCH and cmd.yaw_rate == -0.5 and cmd.vx == 0 and cmd.vz == 0
    cmd = b.step(GO, False, False, None, guided(), 2.5, 0.05)
    assert b.state == HOLD and cmd.is_zero


def test_search_never_turns_more_than_once_round():
    b = Behaviour(BehaviourConfig(search_s=100.0, search_yaw_rate=1.0))
    b.step(GO, True, False, 0.2, guided(), 0.0, 0.05)
    t, turned = 0.0, 0.0
    for _ in range(400):
        t += 0.05
        turned += abs(b.step(GO, False, False, None, guided(), t, 0.05).yaw_rate) * 0.05
    assert turned <= 2 * math.pi + 0.06 and b.state == HOLD


def test_never_descends_below_the_floor_or_climbs_above_the_ceiling():
    cfg = BehaviourConfig(min_alt_m=2.5, max_alt_m=30.0)
    b = Behaviour(cfg)
    down = Command(0.0, 0.0, 0.5, 0.0)               # z is down
    up = Command(0.0, 0.0, -0.5, 0.0)
    assert b.step(down, True, False, 0.0, guided(alt_m=2.4), 0.0, 0.05).vz == 0.0
    assert b.step(up, True, False, 0.0, guided(alt_m=2.4), 0.0, 0.05).vz == -0.5   # climbing away is fine
    assert b.step(up, True, False, 0.0, guided(alt_m=31.0), 0.0, 0.05).vz == 0.0
    assert b.step(down, True, False, 0.0, guided(alt_m=10.0), 0.0, 0.05).vz == 0.5


def test_climbs_back_when_a_gust_has_pushed_it_to_the_floor():
    b = Behaviour(BehaviourConfig(min_alt_m=3.0, floor_margin_m=0.3, floor_climb_rate=0.5))

    def vz(alt, asked=0.0, locked=True, t=0.0):
        return b.step(Command(0.0, 0.0, asked, 0.0), locked, False, 0.0, guided(alt_m=alt), t, 0.05).vz

    assert vz(2.0) == -0.5                             # well under: climb at the full rate
    assert vz(3.1) == pytest.approx(-0.2)              # just over the floor: ease back up to the margin
    assert vz(3.5, asked=1.0) == pytest.approx(0.2)    # coming down: slower as the floor nears
    assert vz(10.0) == 0.0                             # well above: nothing added
    assert vz(2.0, locked=False, t=0.1) == -0.5        # and while looking for a lost target
    assert vz(0.5) == 0.0                              # but following never becomes a take-off


def test_low_battery_and_lost_link_hold():
    b = Behaviour(BehaviourConfig(battery_min_pct=20))
    assert b.step(GO, True, False, 0.0, guided(battery_pct=15.0), 0.0, 0.05).is_zero and b.state == HOLD
    b = Behaviour(BehaviourConfig())
    assert b.step(GO, True, False, 0.0, guided(link_ok=False), 0.0, 0.05).is_zero and b.state == HOLD


def test_entering_guided_is_noticed_once():
    b = Behaviour(BehaviourConfig())
    assert not b.entered_guided(VehicleState(mode="LOITER"))
    assert b.entered_guided(guided())
    assert not b.entered_guided(guided())
    b.entered_guided(VehicleState(mode="LOITER"))
    assert b.entered_guided(guided())


def test_low_battery_stays_latched_until_the_pilot_takes_over():
    b = Behaviour(BehaviourConfig(battery_min_pct=20))
    b.step(GO, True, False, 0.0, guided(battery_pct=19.0), 0.0, 0.05)
    # the reading recovers a little once the load drops: still holding
    assert b.step(GO, True, False, 0.0, guided(battery_pct=23.0), 0.1, 0.05).is_zero and b.state == HOLD
    b.reset()                                                  # even a fresh lock does not clear it
    assert b.step(GO, True, False, 0.0, guided(battery_pct=23.0), 0.2, 0.05).is_zero and b.state == HOLD
    # the pilot switches to LOITER and back: following is allowed again
    b.step(GO, True, False, 0.0, VehicleState(mode="LOITER", battery_pct=23.0), 0.3, 0.05)
    assert b.step(GO, True, False, 0.0, guided(battery_pct=23.0), 0.4, 0.05) == GO


def test_low_voltage_holds_only_when_it_lasts():
    cfg = BehaviourConfig(battery_min_pct=0, battery_min_v=21.4, battery_low_s=5.0)
    b = Behaviour(cfg)

    def step(t, volts, mode="GUIDED"):
        return b.step(GO, True, False, 0.0, VehicleState(mode=mode, alt_m=5.0, battery_v=volts, battery_pct=90.0), t, 0.05)

    assert step(0.0, 22.5) == GO
    assert step(1.0, 21.0) == GO                    # a dip under hard throttle
    assert step(3.0, 22.0) == GO                    # it recovers, so the wait starts again
    assert step(4.0, 21.3) == GO
    assert step(8.9, 21.3) == GO
    assert step(9.0, 21.3).is_zero and b.state == HOLD
    assert step(10.0, 22.0).is_zero                 # latched, even though the reading recovers
    step(11.0, 21.3, "LOITER")
    step(17.0, 21.3, "LOITER")
    assert step(17.1, 21.3).is_zero                 # handing over again with a low pack: no new wait


def test_unknown_voltage_does_not_stop_the_follow():
    b = Behaviour(BehaviourConfig(battery_min_v=21.4))
    assert b.step(GO, True, False, 0.0, guided(), 0.0, 0.05) == GO
    assert b.step(GO, True, False, 0.0, guided(), 60.0, 0.05) == GO


def test_holds_still_when_the_height_is_unknown_and_carries_on_when_it_returns():
    b = Behaviour(BehaviourConfig())
    assert b.step(GO, True, False, 0.0, guided(alt_m=None), 0.0, 0.05).is_zero
    assert b.state == HOLD and "height" in b.reason
    assert b.step(GO, True, False, 0.0, guided(), 0.1, 0.05) == GO


def test_warns_once_when_the_voltage_stop_is_on_but_no_voltage_arrives(capsys):
    b = Behaviour(BehaviourConfig(battery_min_v=21.4, battery_low_s=5.0))
    for t in (0.0, 4.0):
        b.step(GO, True, False, 0.0, guided(), t, 0.05)
    assert capsys.readouterr().err == ""
    for t in (5.1, 6.0, 20.0):
        b.step(GO, True, False, 0.0, guided(), t, 0.05)
    assert capsys.readouterr().err.count("no battery voltage") == 1
    quiet = Behaviour(BehaviourConfig(battery_min_v=21.4))
    for t in (0.0, 60.0):
        quiet.step(GO, True, False, 0.0, guided(battery_v=23.0), t, 0.05)
    assert capsys.readouterr().err == ""


FLOOR = BehaviourConfig(min_alt_m=3.0, floor_climb_rate=0.5, battery_min_v=21.4, search_s=1.0)


def waiting(b, v):
    return b.step(GO, False, False, None, v, 10.0, 0.05)


def search_over(b, v):
    b.step(GO, True, False, 0.1, v, 0.0, 0.05)
    b.step(GO, False, False, None, v, 0.1, 0.05)
    return b.step(GO, False, False, None, v, 10.0, 0.05)


def gave_up(b, v):
    return b.step(GO, False, True, None, v, 10.0, 0.05)


def low_battery(b, v):
    v.battery_v = 20.0
    b.step(GO, True, False, 0.1, v, 0.0, 0.05)
    return b.step(GO, True, False, 0.1, v, 10.0, 0.05)


@pytest.mark.parametrize("situation, state", [(waiting, WAITING), (search_over, HOLD), (gave_up, HOLD), (low_battery, HOLD)])
def test_the_floor_is_kept_while_holding_still_too(situation, state):
    for alt_m, vz in ((2.0, -0.5), (0.5, 0.0), (5.0, 0.0)):
        b = Behaviour(FLOOR)
        assert situation(b, guided(alt_m)) == Command(0.0, 0.0, vz, 0.0)
        assert b.state == (HOLD if alt_m <= 1.0 else state)


def test_a_voltage_that_goes_missing_has_not_recovered():
    b = Behaviour(FLOOR)
    b.step(GO, True, False, 0.1, guided(battery_v=20.0), 0.0, 0.05)
    b.step(GO, True, False, 0.1, guided(battery_v=None), 2.0, 0.05)
    b.step(GO, True, False, 0.1, guided(battery_v=None), 6.0, 0.05)
    assert b.state == HOLD


GAPS = [dict(link_ok=False), dict(alt_m=None), dict(attitude_ok=False)]


@pytest.mark.parametrize("gap", GAPS)
def test_a_gap_in_the_telemetry_holds_and_then_the_search_goes_on(gap):
    b = Behaviour(BehaviourConfig())
    b.step(GO, True, False, -0.5, guided(), 0.0, 0.05)
    assert b.step(GO, True, False, -0.5, guided(**gap), 0.1, 0.05).is_zero and b.state == HOLD
    assert b.step(GO, False, False, None, guided(), 1.2, 0.05).yaw_rate < 0 and b.state == SEARCH


def test_a_gap_is_forgotten_when_the_pilot_takes_over():
    b = Behaviour(BehaviourConfig())
    b.step(GO, True, False, -0.5, guided(), 0.0, 0.05)
    b.step(GO, True, False, -0.5, guided(link_ok=False), 0.1, 0.05)
    b.step(GO, False, False, None, VehicleState(mode="LOITER"), 0.2, 0.05)
    b.step(GO, False, False, None, guided(), 0.3, 0.05)
    assert b.state == WAITING


@pytest.mark.parametrize("alt", [0.0, 0.8, 1.0])
def test_handed_over_below_a_metre_it_holds_still_even_with_the_target_in_view(alt):
    b = Behaviour(FLOOR)
    up = Command(1.0, 0.0, -0.5, 0.2)                   # the controller wants to climb and go forward
    assert b.step(up, True, False, 0.1, guided(alt_m=alt), 0.0, 0.05).is_zero
    assert b.state == HOLD and "1 m" in b.reason
    assert b.step(up, True, False, 0.1, guided(alt_m=1.2), 0.1, 0.05).vz == -0.5     # higher up it climbs to the floor
    assert b.state == FOLLOW


@pytest.mark.parametrize("situation", [waiting, search_over, gave_up, low_battery])
def test_never_asks_for_a_climb_on_the_ground_when_the_height_reading_has_crept_up(situation):
    assert situation(Behaviour(FLOOR), guided(1.75, on_ground=True)).is_zero
    up = Command(1.0, 0.0, -0.5, 0.2)
    assert Behaviour(FLOOR).step(up, True, False, 0.1, guided(1.75, on_ground=True), 0.0, 0.05) == Command(1.0, 0.0, 0.0, 0.2)
