"""The forward speed around hidden legs, gaps, holds and the minimum range."""
import math

import numpy as np
import pytest

from followdrone.camera import Intrinsics
from followdrone.config import CameraConfig, load_config
from followdrone.controller import FollowController
from followdrone.detector import Detection
from followdrone.geometry import LEVEL, project
from followdrone.tracker import MultiTracker, Track

W, H, DT, TILT = 640, 480, 1 / 30, 15.0
CAM = CameraConfig(tilt_down_deg=TILT)
INTR = Intrinsics.from_config(CAM)
CFG = load_config("config/pi5_yolo.yaml")
STEP = CFG.follow.forward.slew * DT


def marker(range_m, since=0.0):
    return Track(320, 300, 0, 0, 60, 60, range_m, since > 0, 1.0, label="marker 0", since_seen_s=since)


def go(c, track, v=0.0, dt=DT):
    return c.step(track, W, H, dt, LEVEL, INTR, (v, 0.0, 0.0), 3.0).vx


def at_speed(range_m=14.0):
    """A controller that has been closing in on a standing target for a while."""
    c, v, d = FollowController(CFG.follow, CAM), 0.0, range_m + 4.0
    for _ in range(60):
        v = go(c, marker(d), v)
        d -= v * DT
    assert v > 1.8
    return c, v, d


def test_a_person_who_stops_with_hidden_legs_is_not_run_into():
    tracker, c, v, d, low = MultiTracker(CFG.tracker), FollowController(CFG.follow, CAM), 0.0, 8.0, []
    for i in range(25 * 30):
        t = i * DT
        lowest = 0.7 if t > 8 else 0.0
        top, bottom = (project(np.array([d, 0, 3.0 - z]), INTR, TILT)[1] for z in (1.7, lowest))
        h = min(bottom, H) - max(top, 0)
        det = Detection(W / 2, max(top, 0) + h / 2, 0.4 * h, h, 0.9, INTR.fy * 1.7 / h, "person")
        k = next((k for k in tracker.update([det], t) if k.confirmed), None)
        v += (go(c, k, v) - v) * DT / 0.4
        d += ((1.4 if t < 10 else 0.0) - v) * DT
        low.append(d)
    assert min(low) > 6.0                                     # was 3.5 m
    assert abs(c.target_velocity[0]) < 0.3


def test_really_inside_the_minimum_range_stops_at_once():
    c, v, _ = at_speed()
    assert go(c, marker(3.5), v) <= 0


def test_a_far_person_cut_off_by_the_edge_is_braked_for_gently():
    """A gust tips the camera and the box touches the edge: a hard stop would swing the camera off them."""
    c, v, d = at_speed()
    k = Track(320, 440, 0, 0, 30, 80, d, False, 1.0, label="person")
    last = c.sent_vx
    vx = c.step(k, W, H, DT, LEVEL, INTR, (v, 0.0, 0.0), None).vx
    assert last - STEP - 1e-6 <= vx < last


def test_a_box_that_ends_just_short_of_the_edge_counts_as_cut_off():
    k = Track(320, 435, 0, 0, 30, 80, 12.0, False, 1.0, label="person")     # ends at 475 of 480
    assert FollowController(CFG.follow, CAM).step(k, W, H, DT, LEVEL, INTR, None, None).vx <= 0


def test_one_missed_picture_of_a_standing_target_does_not_stop_the_drone_dead():
    c, v, d = at_speed()
    last = c.sent_vx
    vx = go(c, marker(d, since=DT), v)
    assert last - vx < 2 * STEP
    c.nearest_m = 4.5                                          # close to it: still at once
    assert go(c, marker(4.5, since=2 * DT), v) == 0


@pytest.mark.parametrize("v, dt", [(0.0, DT), (0.0, 0.5), (1.2, 0.5)])
def test_after_a_hold_the_speed_builds_up_from_what_the_drone_really_does(v, dt):
    c, _, d = at_speed()
    c.held()
    vx = go(c, marker(d), v, dt)
    assert vx <= v + CFG.follow.forward.slew * 0.1 + 1e-6      # was the full 2 m/s
    assert vx >= min(v, 1.0)                                   # and does not brake a drone that is still moving


def test_a_hold_that_ends_on_a_missed_picture_does_not_restart_the_old_speed():
    c, _, d = at_speed()
    c.held()
    assert go(c, marker(d, since=DT), 0.0) == 0
