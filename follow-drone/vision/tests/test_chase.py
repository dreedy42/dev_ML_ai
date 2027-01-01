"""The fast chase: quick while the person gets away, and never up to somebody who stops or turns back."""
import copy
import math
import pathlib

import numpy as np
import pytest

from followdrone.camera import Intrinsics
from followdrone.config import load_config
from followdrone.controller import FollowController
from followdrone.geometry import Attitude, project
from followdrone.tracker import Track

CFG = load_config(pathlib.Path(__file__).parents[1] / "config/pi5_backyard_follow.yaml")
LENS, TILT, DT, HEIGHT = Intrinsics.from_config(CFG.camera), CFG.camera.tilt_down_deg, 1 / 30, 3.5


def fly(speed, chase=True, height_error=0.0, seconds=18.0, start=8.0, low=lambda t: 0.0):
    """The drone follows somebody whose speed away from it is speed(t). Returns gaps and drone speeds.

    The drone brakes and speeds up at 2.5 m/s2 at most, as the flight controller does, 0.2 s after the command."""
    cfg = copy.deepcopy(CFG.follow)
    if not chase:
        cfg.chase.near_limit = cfg.chase.back_limit = cfg.chase.brake = 0.0
    c, person, drone, v, acc = FollowController(cfg, CFG.camera), start, 0.0, 0.0, 0.0
    asked, gaps, speeds = [0.0] * 6, [], []
    for i in range(int(seconds / DT)):
        lean = Attitude(pitch=-math.atan2(acc, 9.81))
        pts = [project((person - drone, 0.0, HEIGHT - z), LENS, TILT, lean) for z in (low(i * DT), 1.7)]
        gaps.append(person - drone)
        speeds.append(v)
        if None in pts or gaps[-1] < 1.0:
            return np.array(gaps), np.array(speeds)
        bottom, top = min(pts[0][1], 479.0), max(pts[1][1], 0.0)
        h = bottom - top
        track = Track(LENS.cx, (top + bottom) / 2, 0, 0, 20, h, LENS.fy * 1.7 / h, False, 1, label="person")
        asked.append(c.step(track, 640, 480, DT, lean, LENS, (v, 0.0, 0.0), HEIGHT + height_error).vx)
        acc = max(-2.5, min(2.5, (asked[-7] - v) / 0.4))
        v += acc * DT
        drone += v * DT
        person += speed(i * DT) * DT
    return np.array(gaps), np.array(speeds)


def test_it_speeds_up_for_a_runner_and_settles_at_the_wanted_distance():
    gaps, speeds = fly(lambda t: 3.0 if 3 < t < 9 else 0.0)
    assert 2.5 < speeds.max() < 3.1
    assert gaps.min() > 7.0 and abs(gaps[-1] - 8.0) < 1.0


@pytest.mark.parametrize("back, closest", [(1.5, 5.0), (3.0, 3.5)])
@pytest.mark.parametrize("height_error", [0.0, 1.0])
def test_somebody_who_turns_back_is_not_met_halfway(back, closest, height_error):
    def run(t):
        return 0.0 if t < 3 else 3.0 if t < 8 else -back if t < 11 else 0.0
    gaps, _ = fly(run, height_error=height_error)
    plain, _ = fly(run, chase=False, height_error=height_error)
    assert gaps.min() > closest
    assert gaps.min() > plain.min() + 1.0


def test_the_top_speed_falls_with_the_gap_and_with_the_persons_speed():
    c = FollowController(CFG.follow, CFG.camera)

    def top(nearest, away):
        c.nearest_m, c.turning_away, c.box_away = nearest, away, away
        return c._top_speed()
    assert top(20.0, 3.0) == 3.0
    assert top(8.0, 3.0) == top(5.0, 3.0) == 1.5
    assert top(8.0, 0.0) == pytest.approx(0.6)
    assert top(8.0, -3.0) < -2.0                        # somebody running at it: back away
    assert top(None, 0.0) == pytest.approx(0.6)


HIDDEN = {"all along": lambda t: 0.9, "from 6 s": lambda t: 0.9 if t > 6 else 0.0,
          "slowly": lambda t: 0.9 * min(max(t - 4, 0) / 5, 1), "on and off": lambda t: 0.9 * (int(t) % 2)}


@pytest.mark.parametrize("legs", HIDDEN)
def test_legs_that_go_out_of_sight_move_it_little(legs):
    gaps, _ = fly(lambda t: 0.0, seconds=14, low=HIDDEN[legs])
    assert gaps.min() > 7.0 and gaps.max() < 9.0


@pytest.mark.parametrize("legs", HIDDEN)
def test_somebody_walking_at_it_with_hidden_legs_is_kept_away(legs):
    gaps, _ = fly(lambda t: -1.4 if 4 < t < 9.7 else 0.0, seconds=14, low=HIDDEN[legs])
    assert gaps.min() > 5.5
