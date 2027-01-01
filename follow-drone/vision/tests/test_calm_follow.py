"""The speed the drone matches must not come from its own rocking. See FollowController._pace."""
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


def fly(speed, calm=True, seconds=18.0, low=lambda t: 0.0, lean_error=lambda t: 0.0):
    """The drone follows somebody whose speed away from it is speed(t). Returns gaps and the speeds asked for.

    lean_error is how far (radians) the lean the program knows is from the lean in the picture. Motion as the flight
    controller makes it: 2.5 m/s2 at most, 0.2 s after the command."""
    cfg = copy.deepcopy(CFG.follow)
    if not calm:
        cfg.pace_slack = 0.0
    c, person, drone, v, acc = FollowController(cfg, CFG.camera), 8.0, 0.0, 0.0, 0.0
    asked, gaps = [0.0] * 6, []
    for i in range(int(seconds / DT)):
        t, pitch = i * DT, -math.atan2(acc, 9.81)
        pts = [project((person - drone, 0.0, HEIGHT - z), LENS, TILT, Attitude(pitch=pitch)) for z in (low(t), 1.7)]
        gaps.append(person - drone)
        bottom, top = min(pts[0][1], 479.0), max(pts[1][1], 0.0)
        h = bottom - top
        track = Track(LENS.cx, (top + bottom) / 2, 0, 0, 20, h, LENS.fy * 1.7 / h, False, 1, label="person")
        asked.append(c.step(track, 640, 480, DT, Attitude(pitch=pitch + lean_error(t)), LENS, (v, 0.0, 0.0), HEIGHT).vx)
        acc = max(-2.5, min(2.5, (asked[-7] - v) / 0.4))
        v += acc * DT
        drone += v * DT
        person += speed(t) * DT
    return np.array(gaps), np.array(asked[6:])


def test_a_wrong_lean_rocks_it_less():
    """January 1: about 1 degree of lean error, once a second, while the person stood still."""
    wobble = dict(seconds=20.0, lean_error=lambda t: math.radians(1.2) * math.sin(2 * math.pi * t))
    calm, before = (fly(lambda t: 0.0, calm=c, **wobble)[1][150:].std() for c in (True, False))
    assert calm < 0.7 * before


def test_it_still_keeps_up_with_a_walker_and_backs_away_from_one():
    gaps, asked = fly(lambda t: 1.3 if 3 < t < 13 else 0.0)
    assert gaps.max() < 10.0 and gaps.min() > 6.5 and asked.max() > 1.2
    gaps, asked = fly(lambda t: -1.4 if 4 < t < 9.7 else 0.0)
    assert gaps.min() > 5.5 and asked.min() < -1.2


HIDDEN = {"all along": lambda t: 0.9, "from 6 s": lambda t: 0.9 if t > 6 else 0.0,
          "slowly": lambda t: 0.9 * min(max(t - 4, 0) / 5, 1), "on and off": lambda t: 0.9 * (int(t) % 2)}


@pytest.mark.parametrize("legs", HIDDEN)
def test_hidden_legs_neither_draw_it_in_nor_drive_it_off(legs):
    gaps, _ = fly(lambda t: 0.0, seconds=14, low=HIDDEN[legs])
    assert gaps.min() > 7.0 and gaps.max() < 9.0
    gaps, _ = fly(lambda t: -1.4 if 4 < t < 9.7 else 0.0, seconds=14, low=HIDDEN[legs])
    assert gaps.min() > 5.5
