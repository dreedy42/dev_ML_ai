"""Where the person is going (predict.py)."""
import math

import numpy as np
import pytest

from followdrone.camera import Intrinsics
from followdrone.config import CameraConfig, FollowConfig, PredictConfig, load_config
from followdrone.controller import FollowController, TargetMotion
from followdrone.predict import Predictor
from followdrone.tracker import Track

DT = 1 / 25
CAM = CameraConfig()
L = Intrinsics.from_config(CAM)


def predictor(**settings):
    cfg = PredictConfig(**settings)
    return Predictor(cfg, TargetMotion(cfg.accel))


def watch(p, place, seconds, drone_v=(0.0, 0.0), start=0.0):
    """place(t): where the person is over the ground. The drone flies straight from the origin."""
    v = np.array(drone_v)
    for i in range(int(seconds / DT)):
        t = start + i * DT
        p.seen(np.array(place(t)) - v * t, v, DT, 0.3)
    return start + (int(seconds / DT) - 1) * DT


def test_nobody_seen_yet_has_no_direction():
    assert predictor().azimuth(0.0) is None


@pytest.mark.parametrize("drone_v", [(0.0, 0.0), (1.0, -0.5)])
def test_keeps_going_the_way_they_went(drone_v):
    p = predictor()
    walk = lambda t: (8.0, 1.4 * t)
    t = watch(p, walk, 3.0, drone_v)
    for _ in range(25):                                     # out of sight for 1 s, and the drone flies on
        p.unseen(np.array(drone_v), DT)
        t += DT
    there = np.array(walk(t)) - np.array(drone_v) * t
    assert np.hypot(*(p.place() - there)) < 0.4
    assert p.azimuth(0.3) == pytest.approx(math.atan2(there[1], there[0]) - 0.3, abs=0.06)


def test_somebody_who_ran_past_is_expected_behind():
    p = predictor()
    watch(p, lambda t: (8.0 - 3.0 * t, 1.5), 2.2)
    for _ in range(50):
        p.unseen(np.zeros(2), DT)
    assert math.radians(120) < p.azimuth(0.0) < math.pi     # behind it, on the right


def test_slows_down_when_unseen_for_long():
    p = predictor(slow_s=4.0)
    watch(p, lambda t: (8.0, 2.0 * t), 3.0)
    a = p.place()
    for _ in range(25 * 60):
        p.unseen(None, DT)
    assert np.hypot(*(p.place() - a)) == pytest.approx(8.0, abs=1.0)     # 2 m/s times 4 s, not 120 m


def test_a_short_gap_does_not_bend_the_speed():
    """The drone flew on during the gap. Forgetting that looks like a jump of the person."""
    p = predictor()
    v = np.array([1.5, 0.0])
    t = watch(p, lambda t: (8.0 + 1.5 * t, 0.0), 3.0, v)
    for _ in range(15):
        p.unseen(v, DT)
    watch(p, lambda t: (8.0 + 1.5 * t, 0.0), 2 * DT, v, t + 16 * DT)
    assert p.motion.x[2:] == pytest.approx([1.5, 0.0], abs=0.1)


def test_found_again_somewhere_else_starts_afresh():
    p = predictor()
    watch(p, lambda t: (8.0, 0.0), 2.0)
    for _ in range(50):
        p.unseen(np.zeros(2), DT)
    p.seen(np.array([0.0, 9.0]), np.zeros(2), DT, 0.3)
    assert np.hypot(*p.motion.x[2:]) == 0 and p.place() == pytest.approx([0.0, 9.0])


def track(x):
    return Track(x, 240, 0, 0, 20, 80, 8.0, False, 1, label="person")


def crossing(c, n=40):
    for i in range(n):                                      # somebody crosses to the right
        c.step(track(L.cx + 4 * i), 640, 480, DT, intr=L, velocity=(0.0, 0.0, 0.0), alt_m=3.5)


def test_the_guess_outlives_the_loss_but_not_the_hand_over():
    c = FollowController(FollowConfig(), CAM)
    assert c.expected_azimuth(0.0) is None
    crossing(c)
    seen = c.expected_azimuth(0.0)
    for _ in range(25):
        c.step(None, 640, 480, DT, velocity=(0.0, 0.0, 0.0))
    assert c.expected_azimuth(0.0) > seen + 0.05
    c.reset()
    assert c.expected_azimuth(0.0) is None


def test_settings_it_cannot_work_with_are_refused():
    with pytest.raises(ValueError, match="predict"):
        load_config(None, {"follow": {"predict": {"slow_s": 0.0}}})
