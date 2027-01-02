"""The planner (model predictive control): what it promises, and that nothing bad happens when it fails or is late."""
import copy
import math
import pathlib
import types

import numpy as np
import pytest

import test_chase
from followdrone.camera import Intrinsics
from followdrone.config import PlannerConfig, load_config
from followdrone.controller import FollowController
from followdrone.planner import Planner
from followdrone.tracker import Track

CONFIG = pathlib.Path(__file__).parents[1] / "config"
FLOWN = load_config(CONFIG / "pi5_backyard_plan_medium.yaml")
CFG = load_config(CONFIG / "pi5_backyard_plan_medium.yaml", {"follow": {"forward": {"limit": 3.0}}})     # the hardest case for it
CHASE = load_config(CONFIG / "pi5_backyard_chase_medium.yaml")
DT = 1 / 30


def planner(**k):
    return Planner(PlannerConfig(enabled=True, **k), 8.0, 4.0, 3.0, 3.0, 2.0, 3.0)


def ask(p, gap=8.0, away=0.0, v=0.0, now=0.0, **room):
    return p.step(gap, gap, away, away, v, now, DT, **room)


def settle(gap, away, v, **k):
    """The first planned command (0.2 s ahead) when the same question is asked until the answer stands still."""
    p = planner(**k)
    for _ in range(20):
        ask(p, gap, away, v, v)
    return p


def test_it_differs_from_the_backoff_settings_by_the_planner_alone():
    other, backoff = copy.deepcopy(FLOWN), load_config(CONFIG / "pi5_backyard_backoff_medium.yaml")
    other.follow.planner = backoff.follow.planner
    assert other == backoff and CFG.follow.planner.enabled and not CHASE.follow.planner.enabled


@pytest.mark.parametrize("path", sorted(CONFIG.glob("*.yaml")))
def test_every_other_settings_file_leaves_it_off(path):
    assert load_config(path).follow.planner.enabled == (
        path.name.startswith("pi5_backyard_plan_") or path.name == "pi5_backyard_all_watch.yaml")


def test_the_file_with_both_differs_from_the_planners_by_re_id_alone():
    both, reid = load_config(CONFIG / "pi5_backyard_plan_reid.yaml"), load_config(CONFIG / "pi5_backyard_follow_reid.yaml")
    assert both.follow == FLOWN.follow and both.selector == reid.selector and both.hailo == reid.hailo
    both.selector, both.hailo = FLOWN.selector, FLOWN.hailo
    assert both == FLOWN


def test_settings_it_cannot_work_with_are_refused():
    for wrong in ({"pace_slack": 0.0}, {"feed_forward": 0.0}, {"planner": {"steps": 2}}, {"planner": {"lag_s": 0.0}},
                  {"planner": {"late_times": 0}}, {"planner": {"late_ms": -1.0}}, {"planner": {"distance_weight": -5.0}},
                  {"planner": {"deadband_m": -1.0}}):
        with pytest.raises(ValueError, match="planner"):
            load_config(CONFIG / "pi5_backyard_plan_medium.yaml", {"follow": wrong})


def test_it_rests_at_the_wanted_distance_and_closes_a_gap():
    assert abs(ask(planner())) < 0.01
    assert ask(planner(), gap=14.0, away=2.0) > 0.05
    assert ask(planner(), gap=6.0, away=-1.0) < -0.05


def test_the_model_matches_a_drone_with_that_delay_and_lag():
    """A planned set of commands is flown by a finely stepped drone: it must end up where the plan said."""
    p = planner(iterations=1)
    c = p.cfg
    rng = np.random.default_rng(1)
    plan, now, v = rng.uniform(-2, 2, c.steps), 0.7, -0.4
    for u in (1.0, 0.2, 0.7):                       # commands on their way
        p.clock += 0.08
        p.flown(u)
    sent = [(t, u) for t, u in p.sent]
    gone, v1 = p._when_it_works(v, now)
    said = gone + p.free @ np.array([v1, now]) + p.place @ plan
    knots = np.r_[now, plan]
    def command(t):                                 # t from now
        if t < 0:
            return ([sent[0][1]] + [u for when, u in sent if when <= p.clock + t + 1e-9])[-1]
        return np.interp(t, c.step_s * np.arange(c.steps + 1), knots)
    x, fine = 0.0, 0.001
    for i in range(round((c.delay_s + c.steps * c.step_s) / fine)):
        v += (command(i * fine - c.delay_s) - v) / c.lag_s * fine
        x += v * fine
    assert x == pytest.approx(said[-1], abs=0.02)


@pytest.mark.parametrize("gap, away, v", [(8, 0, 0), (12, 1.4, 1.4), (16, 3, 2.5), (10, -3, 1), (6, -3, -1), (30, 3, 3), (5, 0, -2)])
def test_the_command_keeps_every_hard_limit(gap, away, v):
    p, now = planner(), v
    for _ in range(40):
        new = ask(p, gap, away, v, now)
        assert -3.0 <= new <= 3.0
        assert -3.0 * DT - 1e-9 <= new - now <= (3.0 if now < 0 else 2.0) * DT + 1e-9
        now = new


@pytest.mark.parametrize("gap, away, v", [(8, 0, 0), (12, 1.4, 1.4), (15, 3, 2), (9, 1.4, 1.0), (7, -1, 0), (9, -3, 2)])
def test_one_answer_is_close_to_that_of_a_hundred_times_the_work(gap, away, v):
    """From nothing, and right after another question."""
    exact = planner(iterations=5000)
    ask(exact, gap, away, v, v)
    for before in (None, (16.0, 3.0, 3.0)):
        p = planner() if before is None else settle(*before)
        p.fast = 0.0
        ask(p, gap, away, v, v)
        assert p.plan[0] == pytest.approx(exact.plan[0], abs=0.15)


def test_it_flies_fast_only_where_it_can_still_get_out_of_the_way():
    """Steady behind a runner: the nearer, the slower it may fly."""
    first = [settle(gap, 3.0, 3.0).plan[0] for gap in (20.0, 14.0, 10.0)]
    assert first[0] > 2.9 and first[2] < first[0] - 0.3
    assert settle(20.0, 3.0, 3.0).turned_nearest_m > 4.4


def test_somebody_who_stands_near_is_not_fled_from_just_because_they_could_run():
    assert abs(ask(planner(), gap=7.8)) < 0.02


@pytest.mark.parametrize("room, gap, away", [({"room_ahead_m": 2.0}, 16.0, 2.0), ({"room_behind_m": 2.0}, 5.0, -2.0)])
def test_it_slows_down_in_time_for_something_in_its_way(room, gap, away):
    p, v, x, now, sent = planner(), 0.0, 0.0, 0.0, [0.0] * 8
    for i in range(300):
        left = {k: r - (x if k == "room_ahead_m" else -x) for k, r in room.items()}
        p.clock += DT
        now = ask(p, gap, away, v, now, **left)
        p.flown(now)
        sent.append(now)
        v += (sent[-8] - v) / 0.34 * DT
        x += v * DT
    assert 1.0 < abs(x) < 2.3


def fly(speed, **k):
    """tests/test_chase.py's drone with these settings."""
    old, test_chase.CFG = test_chase.CFG, CFG
    try:
        return test_chase.fly(speed, **k)
    finally:
        test_chase.CFG = old


@pytest.mark.parametrize("height_error", [0.0, 1.0])
@pytest.mark.parametrize("out, back", [(4.0, 4.0), (5.0, 5.0)])
def test_somebody_who_runs_out_and_straight_back_stays_farther_off_than_with_the_chase(out, back, height_error):
    def run(t):
        return 0.0 if t < 3 else 3.0 if t < 3 + out else -3.0 if t < 3 + out + back else 0.0
    mine, _ = fly(run, height_error=height_error)
    chase, _ = test_chase.fly(run, height_error=height_error)
    assert mine.min() > chase.min() + 0.2
    assert mine.max() < chase.max() + 0.7           # the price: it lets a runner get a little farther ahead


def controller(cfg=CFG):
    return FollowController(copy.deepcopy(cfg.follow), cfg.camera)


def see(c, gap=12.0, n=30, v=0.0, **k):
    lens = Intrinsics.from_config(CFG.camera)
    h = lens.fy * 1.7 / gap
    cmds = []
    for _ in range(n):
        y = lens.cy + lens.fy * (math.tan(math.atan2(3.5, gap) - math.radians(15)) + math.tan(math.atan2(1.8, gap) - math.radians(15))) / 2
        cmds.append(c.step(Track(lens.cx, y, 0, 0, 20, h, lens.fy * 1.7 / h, False, 1, label="person"), 640, 480, DT,
                           intr=lens, velocity=(v, 0.0, 0.0), alt_m=3.5, **k).vx)
    return cmds


def test_when_it_fails_the_chase_flies_on(monkeypatch, capsys):
    usual = see(controller(CHASE), n=90)
    c = controller()
    monkeypatch.setattr(c.planner, "step", lambda *a: 1 / 0)
    assert see(c, n=90) == usual                    # the same commands as without a planner
    assert capsys.readouterr().err.count("planner failed") == 1 and c.plan_ms is None
    c.reset()                                       # the pilot hands over again
    monkeypatch.undo()
    see(c)
    assert c.plan_ms is not None


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_a_plan_that_is_not_a_number_is_never_flown(monkeypatch, bad):
    c = controller()
    monkeypatch.setattr(c.planner, "step", lambda *a: bad)
    assert see(c, n=60) == see(controller(CHASE), n=60)


def test_when_it_is_late_again_and_again_the_chase_takes_over_without_a_jump(monkeypatch, capsys):
    c = controller()
    before = see(c, n=40)[-1]
    clock = types.SimpleNamespace(now=0.0)
    def slow():
        clock.now += 0.02
        return clock.now
    monkeypatch.setattr("followdrone.controller.time", types.SimpleNamespace(perf_counter=slow))
    after = see(c, n=40)
    assert capsys.readouterr().err.count("too slow") == 1 and c.plan_ms is None
    assert max(abs(np.diff([before] + after))) <= 3.0 * DT + 1e-9


def test_old_plans_do_not_survive_a_lost_target():
    c = controller()
    first = see(c, n=40)
    c.step(None, 640, 480, DT)
    assert not c.planner.sent and c.gap_m is None
    assert see(c, n=40) == pytest.approx(first)


def test_it_never_closes_in_on_somebody_inside_the_minimum_range():
    assert max(see(controller(), gap=3.8, n=60)) <= 0.0


def back_over(c, speed, n, dt=0.1, yaw=0.0):
    """Fly along north at this speed (None: not known) and return how fast it may back away after each step."""
    out = []
    for _ in range(n):
        c._look_back(None if speed is None else (speed, 0.0, 0.0), yaw, dt)
        out.append(c.way_back)
    return out


def test_it_backs_away_fast_only_over_ground_it_has_just_flown_over():
    c = controller()
    assert back_over(c, 0.0, 1) == [0.0]
    assert back_over(c, 2.0, 50)[-1] == 3.0         # 10 m of its own way behind it
    slower = back_over(c, -2.0, 45)
    assert slower == sorted(slower, reverse=True) and slower[-1] < 1.4        # 1 m left
    assert back_over(c, -2.0, 20)[-1] == 0.0        # past where it began: nobody has looked there
    back_over(c, 2.0, 50)
    assert back_over(c, 0.0, 1, yaw=math.pi / 2) == [0.0]                     # it has turned: that is not behind it now


@pytest.mark.parametrize("speed, n, dt", [(None, 1, 0.1), (float("nan"), 1, 0.1), (-2.0, 1, 0.6)])
def test_after_a_gap_it_does_not_count_on_the_way_it_came(speed, n, dt):
    c = controller()
    back_over(c, 2.0, 50)
    assert c.way_back == 3.0
    back_over(c, speed, n, dt)
    assert back_over(c, 0.0, 3)[-1] == 0.0


def test_the_way_it_came_is_used_up_while_the_person_is_hidden():
    c, lens = controller(), Intrinsics.from_config(CFG.camera)
    see(c, n=90, v=2.0)
    before = float(c.came[0])
    for i in range(20):
        c.step(Track(lens.cx, lens.cy, 0, 0, 20, 80, 12.0, True, 1, since_seen_s=i * DT, label="person"), 640, 480, DT,
               intr=lens, velocity=(-3.0, 0.0, 0.0), alt_m=3.5)
    assert c.came[0] == pytest.approx(before - 19 * DT * 3.0 - DT * 0.5)


@pytest.mark.parametrize("speed, backs", [(-3.0, True), (0.0, False)])
def test_it_goes_on_backing_away_while_somebody_who_runs_at_it_is_out_of_the_picture(speed, backs):
    """Braking tips the camera over their head, just when they are near."""
    c, lens, gap, v = controller(), Intrinsics.from_config(CFG.camera), 8.0, 1.5
    see(c, gap=gap, n=60, v=2.0)                    # 4 m of its own way behind it
    for _ in range(45 if speed else 5):
        last = see(c, gap=gap, n=1, v=v)[-1]
        v += (last - v) * DT / 0.34
        gap += (speed - v) * DT
    before = last
    for i in range(20):
        last = c.step(Track(lens.cx, lens.cy, 0, 0, 20, 80, 12.0, True, 1, since_seen_s=(i + 1) * DT, label="person"), 640, 480,
                      DT, intr=lens, velocity=(v, 0.0, 0.0), alt_m=3.5).vx
        v += (last - v) * DT / 0.34
    assert (before < -1.0 and last < -1.0) if backs else abs(last) < 0.3
    c.step(None, 640, 480, DT)
    assert c.coming is None                         # lost for good: it stops and holds still


def test_somebody_off_to_the_side_does_not_slow_it_more_with_every_picture():
    lens = Intrinsics.from_config(CFG.camera)
    def steady(cfg, degrees):
        c, v = controller(cfg), 0.0
        side = lens.fx * math.tan(math.radians(degrees))
        for _ in range(150):
            h = lens.fy * 1.7 / 16.0
            v = c.step(Track(lens.cx + side, lens.cy, 0, 0, 20, h, 16.0, False, 1, label="person"), 640, 480, DT,
                       intr=lens, velocity=(v, 0.0, 0.0), alt_m=None).vx
        return v
    assert steady(CFG, 20.0) > 0.8 * steady(CFG, 0.0) > 1.0


def test_a_command_that_was_slowed_down_is_what_it_plans_on_from():
    c = controller()
    assert see(c, gap=16.0, n=60)[-1] > 1.0
    c.sent_vx = 0.1                                 # something was in the way
    see(c, gap=16.0, n=1)
    assert c.planner.sent[-2][1] == 0.1


def test_mostly_late_is_late_too(monkeypatch, capsys):
    c, calls = controller(), []
    clock = types.SimpleNamespace(now=0.0)
    def slow():
        calls.append(1)
        clock.now += 0.02 if len(calls) % 10 else 0.0      # every fifth plan is in time
        return clock.now
    monkeypatch.setattr("followdrone.controller.time", types.SimpleNamespace(perf_counter=slow))
    see(c, n=40)
    assert "too slow" in capsys.readouterr().err and c.plan_ms is None


def test_one_late_plan_now_and_then_is_no_reason_to_stop_planning(monkeypatch):
    c, calls = controller(), []
    clock = types.SimpleNamespace(now=0.0)
    def slow():
        calls.append(1)
        clock.now += 0.02 if len(calls) % 20 == 0 else 0.0
        return clock.now
    monkeypatch.setattr("followdrone.controller.time", types.SimpleNamespace(perf_counter=slow))
    see(c, n=300)
    assert c.plan_ms is not None


def test_when_it_fails_in_mid_flight_the_speed_does_not_jump(monkeypatch):
    c = controller()
    before = see(c, gap=16.0, n=60)[-1]
    monkeypatch.setattr(c.planner, "step", lambda *a: 1 / 0)
    after = see(c, gap=16.0, n=60)
    assert before > 1.0 and max(abs(np.diff([before] + after))) <= 3.0 * DT + 1e-9


@pytest.mark.parametrize("speed", [-1.0, -3.0])
def test_it_stops_in_time_for_something_behind_it_also_when_somebody_comes_at_it(speed):
    def run(room_m, broken):
        c = controller()
        if broken:
            c.planner.step = lambda *a: 1 / 0
        gap, x, v, sent = 7.0, 0.0, 0.0, [0.0] * 8
        for _ in range(90):
            room = types.SimpleNamespace(room_ahead_m=None, room_behind_m=None if room_m is None else max(room_m + x, 0.0), t=0.0)
            sent += see(c, gap=max(gap - x, 1.5), n=1, v=v, room=room)
            v += (sent[-8] - v) / 0.34 * DT
            x, gap = x + v * DT, gap + speed * DT
        return x
    assert run(None, False) < -2.0
    assert -1.3 < run(1.0, False) and -1.3 < run(1.0, True)


@pytest.mark.parametrize("bad", [float("nan"), None])
def test_room_that_is_not_known_changes_nothing(bad):
    room = types.SimpleNamespace(room_ahead_m=bad, room_behind_m=bad, t=0.0)
    c = controller()
    assert see(c, n=40, room=room) == see(controller(), n=40) and c.plan_ms is not None


def test_the_room_reaches_the_planner():
    room = types.SimpleNamespace(room_ahead_m=0.0, room_behind_m=None, t=0.0)
    assert see(controller(), gap=16.0, n=60)[-1] > 1.0
    assert abs(see(controller(), gap=16.0, n=60, room=room)[-1]) < 0.15
