"""Pairing each picture with the lean it was taken at, and what that does for the tracker and the controller."""
import math
from functools import partial
from types import SimpleNamespace

import numpy as np
import pytest

from followdrone.behaviour import SEARCH, Behaviour, VehicleState
from followdrone.camera import Intrinsics
from followdrone.config import BehaviourConfig, DetectorConfig, FollowConfig, TrackerConfig, YoloConfig, load_config
from followdrone.controller import Command, FollowController
from followdrone.detector import Detection, letterbox, make_detector
from followdrone.geometry import Attitude, AttitudeHistory, pixel_after_turn, project, rot_z
from followdrone.mavlink_io import ClockMatch, MavlinkVehicle
from followdrone.tracker import MultiTracker, Track

INTR = Intrinsics(530.0, 530.0, 320.0, 240.0)


def test_attitude_history_interpolates_and_takes_the_short_way_round_north():
    h = AttitudeHistory()
    h.add(1.0, Attitude(0.0, 0.10, math.radians(179)))
    h.add(1.1, Attitude(0.2, 0.30, math.radians(-179)))
    mid = h.at(1.05)
    assert (mid.roll, mid.pitch) == pytest.approx((0.1, 0.2))
    assert abs(math.degrees(mid.yaw)) == pytest.approx(180.0)
    assert h.at(5.0) == h.at(1.1) == h.at(0.2)              # not covered: the newest


def test_pixel_after_turn_agrees_with_drawing_the_point_again():
    point = np.array([8.0, 1.0, 2.3])                       # metres, in the level frame of `before`
    before, after = Attitude(0.05, -0.1, 0.3), Attitude(-0.1, 0.15, 0.5)
    u, v = project(point, INTR, 15.0, before)
    seen_again = project(rot_z(before.yaw - after.yaw) @ point, INTR, 15.0, after)
    assert pixel_after_turn(u, v, INTR, 15.0, before, after) == pytest.approx(seen_again)


@pytest.mark.parametrize("compensate", [True, False])
def test_a_gust_that_tips_the_camera_does_not_change_the_targets_number(compensate):
    point, tr, last, ids = np.array([10.0, 0.0, 2.3]), MultiTracker(TrackerConfig()), None, set()
    for i in range(20):
        att = Attitude(pitch=0.0 if i < 10 else math.radians(12))
        u, v = project(point, INTR, 15.0, att)
        moved = partial(pixel_after_turn, intr=INTR, tilt_down_deg=15.0, before=last, after=att) if compensate and last else None
        tracks = tr.update([Detection(u, v, 24, 24, label="marker 0")], i / 30, moved)
        ids |= {k.id for k in tracks if k.confirmed and not k.coasting}
        last = att
    assert len(ids) == (1 if compensate else 2)


def test_clock_match_ignores_time_spent_waiting_and_follows_drift():
    clock, rng, err = ClockMatch(), np.random.default_rng(0), []
    for i in range(3000):                                   # 100 s; the local clock gains 1 ms every second
        true = 50.0 + i / 30 * 1.001
        t, restarted = clock.local(i / 30, true + rng.uniform(0, 0.033))
        assert not restarted
        err.append(t - true)
    assert max(abs(e) for e in err[100:]) < 0.008
    assert clock.local(0.0, 200.0) == (200.0, True)         # the flight controller restarted


def test_a_picture_stamp_that_cannot_be_right_is_not_used(monkeypatch):
    v = object.__new__(MavlinkVehicle)
    v.history, v.attitude = AttitudeHistory(), Attitude(pitch=0.3)
    v.history.add(99.0, Attitude(pitch=0.1))
    v.history.add(100.0, v.attitude)
    monkeypatch.setattr("followdrone.mavlink_io.time.monotonic", lambda: 100.0)
    assert v.attitude_at(99.9).pitch == pytest.approx(0.28) and v.picture_age(99.9) == pytest.approx(0.1)
    for bad in (99.2, 0.0, 101.0):
        assert v.attitude_at(bad) is v.attitude and v.picture_age(bad) == 0.0


def person(range_m, coasting=False, since=0.0):
    return Track(320, 240, 0, 0, 24, 24, range_m, coasting, 1.0, 1, 9, True, "marker 0", since)


def test_speed_never_jumps_when_the_target_comes_back_after_a_gap():
    cfg = FollowConfig()
    c, dt, last = FollowController(cfg), 1 / 30, 0.0
    for i in range(150):
        gap = 90 <= i < 108
        cmd = c.step(person(14.0, gap, (i - 89) * dt if gap else 0.0), 640, 480, dt)
        if i == 108:
            assert last < 1.0                               # it had faded
        if not gap:
            assert cmd.vx - last <= cfg.forward.slew * dt + 1e-6
        last = cmd.vx
    assert last == pytest.approx(3.0, abs=0.2)              # and it does pick up speed again


def test_the_drone_does_not_keep_turning_by_an_old_angle():
    c = FollowController(FollowConfig())
    # the picture showed the target 10 degrees right, and the drone has since turned those 10 degrees
    u = 320 + 530 * math.tan(math.radians(10))
    trk = Track(u, 240, 0, 0, 24, 24, 8.0, False, 1.0, label="marker 0")
    cmd = c.step(trk, 640, 480, 1 / 30, Attitude(yaw=1.0), INTR, None, None, 1.0 + math.radians(10))
    assert cmd.yaw_rate == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize("azimuth, turns_at_once", [(math.radians(2), False), (math.radians(28), True)])
def test_search_waits_only_when_the_target_was_ahead(azimuth, turns_at_once):
    b, state = Behaviour(BehaviourConfig()), VehicleState("GUIDED", 5.0)
    b.step(Command(1.0), True, False, azimuth, state, 0.0, 0.03)
    first = b.step(Command(), False, False, None, state, 0.1, 0.03)
    later = b.step(Command(), False, False, None, state, 2.0, 0.03)
    assert b.state == SEARCH and (first.yaw_rate > 0) == turns_at_once and later.yaw_rate > 0


def test_letterbox_can_swap_the_colours_on_the_way():
    frame = np.random.default_rng(1).integers(0, 255, (480, 640, 3), np.uint8)
    for size in (640, 320):
        assert np.array_equal(letterbox(frame, size, rgb=True)[0], letterbox(frame, size)[0][:, :, ::-1])


def test_the_hailo_timeout_setting_reaches_the_person_detector(monkeypatch):
    seen = {}
    monkeypatch.setattr("followdrone.hailo.HailoNetwork", lambda model, timeout_ms, setting: seen.update(ms=timeout_ms)
                        or SimpleNamespace(input_shape=(640, 640, 3)))
    make_detector(DetectorConfig(type="hailo_yolo", yolo=YoloConfig(model="x.hef")), INTR, 250)
    assert seen["ms"] == 250


def test_the_small_network_config_only_changes_the_model_and_the_sensor_speed():
    small, medium = load_config("config/pi5_yolo_small.yaml"), load_config("config/pi5_yolo.yaml")
    assert small.detector.yolo.model.endswith("yolov8s_h10.hef")
    assert small.camera.sensor_bit_depth == 8 and small.camera.sensor_size == medium.camera.sensor_size
    small.detector.yolo.model = medium.detector.yolo.model
    small.camera.sensor_bit_depth = medium.camera.sensor_bit_depth
    assert small == medium
