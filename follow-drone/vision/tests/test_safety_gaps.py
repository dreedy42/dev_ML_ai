"""Gaps found in the December review: a frozen camera, and a person who is only partly visible."""
import sys
import time
import types

import numpy as np
import pytest

from followdrone import app
from followdrone.camera import Intrinsics, open_source
from followdrone.config import CameraConfig, FollowConfig, load_config
from followdrone.controller import FollowController
from followdrone.detector import Detection
from followdrone.geometry import LEVEL, project
from followdrone.mavlink_io import DryRunVehicle
from followdrone.tracker import MultiTracker, Track

W, H, DT, TILT = 640, 480, 1 / 30, 15.0
CAM = CameraConfig(tilt_down_deg=TILT)
INTR = Intrinsics.from_config(CAM)


class Recorder(DryRunVehicle):
    def __init__(self):
        super().__init__()
        self.log = []

    def send(self, cmd):
        self.log.append((time.monotonic(), cmd))
        return True


# ---------------------------------------------------------------------- the camera
@pytest.fixture
def stalling_pi_camera(monkeypatch):
    """A stand-in for picamera2 whose pictures stop after `good`, and come back if `resume` is set."""
    state = types.SimpleNamespace(good=5, resume=False, out=0, jobs=0)

    class Job:
        def get_result(self, timeout=None):
            assert timeout is not None, "waiting without a limit freezes the loop"
            if state.good <= 0 and not state.resume:
                time.sleep(timeout)
                raise TimeoutError
            time.sleep(0.005)
            state.good -= 1
            state.out += 1
            return types.SimpleNamespace(make_array=lambda name: np.zeros((H, W, 3), np.uint8),
                                         get_metadata=lambda: {}, release=lambda: setattr(state, "out", state.out - 1))

    class Cam:
        camera_controls = {}
        create_video_configuration = configure = start = stop = close = lambda self, *a, **k: None

        def capture_request(self, wait=None):
            assert wait is False
            state.jobs += 1
            return Job()

    monkeypatch.setitem(sys.modules, "picamera2", types.SimpleNamespace(Picamera2=Cam))
    return state


def test_a_frozen_camera_holds_the_drone_still_at_once_and_then_ends_the_run(stalling_pi_camera, capsys):
    cfg = load_config(None, {"camera": {"source": "picamera2"}, "log": {"csv": False}})
    vehicle = Recorder()
    t0 = time.monotonic()
    stats = app.run(cfg, display=False, vehicle=vehicle)
    assert stats.frames == 5 and time.monotonic() - t0 < 3.0
    times = [t for t, _ in vehicle.log]
    assert max(np.diff(times)) < 0.4                          # never silent for long
    assert stats.dropped >= 3 and all(c.is_zero for _, c in vehicle.log[5:])
    assert "no picture" in capsys.readouterr().err


def test_a_missed_picture_does_not_use_up_the_cameras_buffers(stalling_pi_camera):
    src = open_source(CameraConfig(source="picamera2", read_timeout_s=0.01))
    stalling_pi_camera.good = 0
    assert all(src.read()[0] is None for _ in range(10))
    assert stalling_pi_camera.jobs == 1                       # still waiting for the same picture
    stalling_pi_camera.resume = True
    assert src.read()[0] is not None and stalling_pi_camera.out == 0


# ---------------------------------------------------------------------- the partly hidden person
def seen(d, alt, lowest=0.0, ground=0.0, tall=1.7):
    """The box a detector would draw round a person d metres ahead, visible from `lowest` metres up."""
    top, bottom = (project(np.array([d, 0, alt - ground - z]), INTR, TILT)[1] for z in (tall, lowest))
    top, bottom = max(top, 0), min(bottom, H)
    h = bottom - top
    if h < 25:
        return None
    return Detection(W / 2, (top + bottom) / 2, 0.4 * h, h, 0.9, INTR.fy * 1.7 / h, "person")


def fly(alt, d, lowest=0.0, slope=0.0, walk=0.0, seconds=25):
    """Closed loop with the real tracker and controller. Returns the distances, one per frame."""
    cfg = load_config("config/pi5_yolo.yaml").follow
    tracker, c, v, out = MultiTracker(load_config("config/pi5_yolo.yaml").tracker), FollowController(cfg, CAM), 0.0, []
    for i in range(int(seconds * 30)):
        t = i * DT
        det = seen(d, alt, lowest if t > 1 else 0.0, ground=-slope * d)
        k = next((k for k in tracker.update([det] if det else [], t) if k.confirmed), None)
        cmd = c.step(k, W, H, DT, LEVEL, INTR, (v, 0.0, 0.0), alt)
        v += (cmd.vx - v) * DT / 0.4
        d += (walk - v) * DT
        out.append(d)
    return out


@pytest.mark.parametrize("hidden_below", [0.5, 0.7, 0.9])
def test_a_person_whose_legs_are_hidden_is_not_approached(hidden_below):
    assert min(fly(3.0, 8.0, lowest=hidden_below)) > 7.0       # was 3.6 m with 0.9 m hidden


def test_a_person_cut_off_by_the_picture_edge_is_not_approached():
    k = Track(320, 440, 0, 0, 30, 80, 12.0, False, 1.0, label="person")     # the box ends at the bottom edge
    c = FollowController(FollowConfig(), CAM)
    assert c.step(k, W, H, DT, LEVEL, INTR, None, None).vx <= 0


def test_a_person_in_full_view_is_still_followed():
    d = fly(3.0, 12.0, walk=1.2)
    assert d[-1] == pytest.approx(8.0, abs=1.0)


def test_a_downhill_slope_does_not_send_the_drone_backwards():
    assert max(fly(3.0, 8.0, slope=0.12)) < 9.5


def test_a_marker_is_not_affected():
    k = Track(320, 440, 0, 0, 80, 80, 12.0, False, 1.0, label="marker 0")
    assert FollowController(FollowConfig(), CAM).step(k, W, H, DT, LEVEL, INTR, None, 3.0).vx > 0
