"""Camera model, lens geometry, the Pi camera source and the calibration, all without hardware."""
import math
import sys
import types

import cv2
import numpy as np
import pytest

from followdrone.calibration import board_image, calibrate, find_corners
from followdrone.camera import Intrinsics, open_source
from followdrone.config import CameraConfig
from followdrone.geometry import Attitude, ground_range, pixel_bearing, project


def test_calibrated_numbers_win_over_the_field_of_view_guess_and_scale_with_the_frame():
    cfg = CameraConfig(width=640, height=480, fx=500.0, fy=502.0, cx=318.0, cy=241.0, dist=[0.1, -0.2, 0, 0, 0])
    full = Intrinsics.from_config(cfg)
    assert (full.fx, full.fy, full.cx, full.cy) == (500.0, 502.0, 318.0, 241.0) and full.dist[0] == 0.1
    half = Intrinsics.from_config(cfg, 320, 240)
    assert half.fx == pytest.approx(250.0) and half.cy == pytest.approx(120.5)
    guess = Intrinsics.from_config(CameraConfig(hfov_deg=90.0))
    assert guess.fx == pytest.approx(320.0)


@pytest.mark.parametrize("dist", [(), (-0.28, 0.09, 0.001, -0.001, 0.0)])
def test_pixel_and_direction_round_trip_with_tilt_lean_and_distortion(dist):
    intr = Intrinsics(510.0, 508.0, 322.0, 236.0, dist)
    rng = np.random.default_rng(3)
    for _ in range(50):
        att = Attitude(roll=rng.uniform(-0.4, 0.4), pitch=rng.uniform(-0.4, 0.4))
        tilt = rng.uniform(0, 30)
        point = np.array([rng.uniform(4, 20), rng.uniform(-3, 3), rng.uniform(-2, 4)])
        uv = project(point, intr, tilt, att)
        if uv is None or not (0 <= uv[0] < 640 and 0 <= uv[1] < 480):
            continue
        b = pixel_bearing(*uv, intr, tilt, att)
        assert b.azimuth == pytest.approx(math.atan2(point[1], point[0]), abs=2e-4)
        assert b.elevation == pytest.approx(-math.atan2(point[2], math.hypot(point[0], point[1])), abs=2e-4)


def test_a_tilted_camera_sees_the_horizon_above_the_middle():
    intr = Intrinsics.from_fov(640, 480, 62.0)
    u, v = project(np.array([50.0, 0.0, 0.0]), intr, tilt_down_deg=15.0)
    assert u == pytest.approx(320) and v < 240
    b = pixel_bearing(320, 240, intr, tilt_down_deg=15.0)
    assert math.degrees(b.depression) == pytest.approx(15.0)


def test_ground_range_takes_the_height_out():
    b = pixel_bearing(320, 240, Intrinsics.from_fov(640, 480, 62.0), tilt_down_deg=30.0)
    assert ground_range(10.0, b) == pytest.approx(10.0 * math.cos(math.radians(30)))


def test_picamera2_source_configures_the_camera_and_locks_focus(monkeypatch):
    calls = {}

    class FakeRequest:
        def make_array(self, name):
            calls.setdefault("copied", []).append(name)
            w, h = calls[name]["size"]
            return np.zeros((h, w, 3), np.uint8)

        def get_metadata(self):
            return {"SensorTimestamp": 2_500_000_000}

        def acquire(self):
            calls["held"] = calls.get("held", 1) + 1

        def release(self):
            calls["released"] = True
            calls["held"] = calls.get("held", 1) - 1

    class FakeCam:
        def __init__(self, tuning=None):
            calls["tuning"] = tuning

        @staticmethod
        def load_tuning_file(name):
            return {"version": 2.0, "algorithms": [{"rpi.awb": {}}, {"rpi.alsc": {}}, {"rpi.ccm": {}}]}

        camera_controls = {"AfMode": None, "LensPosition": None}

        def create_video_configuration(self, main, controls, buffer_count, sensor=None, lores=None):
            calls.update(main=main, controls=controls, sensor=sensor, lores=lores)
            return "config"

        def configure(self, c):
            calls["configured"] = c

        def set_controls(self, c):
            calls["set"] = c

        def start(self):
            calls["started"] = True

        def capture_request(self, wait=None):
            assert wait is False                    # waiting without a limit could freeze the loop
            return types.SimpleNamespace(get_result=lambda timeout: FakeRequest())

        def stop(self):
            calls["stopped"] = True

        def close(self):
            calls["closed"] = True

    AfModeEnum = types.SimpleNamespace(Manual="manual")
    monkeypatch.setitem(sys.modules, "picamera2", types.SimpleNamespace(Picamera2=FakeCam))
    monkeypatch.setitem(sys.modules, "libcamera", types.SimpleNamespace(controls=types.SimpleNamespace(AfModeEnum=AfModeEnum)))
    src = open_source(CameraConfig(source="picamera2", width=640, height=480, fps=30, focus_dioptres=0.1))
    frame, t = src.read()
    src.release()
    assert calls["main"] == {"size": (640, 480), "format": "RGB888"}
    assert calls["controls"] == {"FrameRate": 30.0}
    assert calls["set"] == {"AfMode": "manual", "LensPosition": 0.1}
    assert frame.shape == (480, 640, 3) and t == pytest.approx(2.5) and calls["released"] and calls["closed"]
    assert calls["tuning"] is None                 # the stock colours
    assert calls["sensor"] is None                 # nothing asked for: picamera2 picks the mode
    open_source(CameraConfig(source="picamera2", sensor_size=[1640, 1232], sensor_bit_depth=8)).release()
    assert calls["sensor"] == {"output_size": (1640, 1232), "bit_depth": 8}

    open_source(CameraConfig(source="picamera2", lens_shading=False)).release()
    assert calls["tuning"]["algorithms"] == [{"rpi.awb": {}}, {"rpi.ccm": {}}]

    # with a bigger picture for the live page: the follow code's own stays the same size, and the big
    # one is only copied when somebody wants it
    src = open_source(CameraConfig(source="picamera2", width=640, height=480, view_size=[1280, 960]))
    assert calls["main"]["size"] == (1280, 960) and calls["lores"] == {"size": (640, 480), "format": "RGB888"}
    calls["copied"] = []
    assert src.read()[0].shape == (480, 640, 3) and src.view is None and calls["copied"] == ["lores"]
    src.want_view = True
    calls["held"] = 1                              # the camera hands a request over with one hold on it
    assert src.read()[0].shape == (480, 640, 3) and calls["copied"] == ["lores", "lores"]
    assert calls["held"] == 1                      # the loop has let go, the big picture has not
    big = src.view
    assert big.take().shape == (960, 1280, 3) and calls["held"] == 0
    assert big.take() is None
    big.drop()
    assert calls["held"] == 0                      # handed back once, not twice
    calls["held"] = 1
    src.read()
    src.view.drop()
    assert calls["held"] == 0 and src.view.take() is None


def test_calibration_recovers_a_known_camera_from_chessboard_pictures():
    """Draw a printed chessboard as a known camera would see it from 15 angles, then calibrate."""
    inner, square = (9, 6), 0.025
    true = Intrinsics(600.0, 600.0, 330.0, 235.0)
    board = cv2.cvtColor(board_image(inner, square_px=60, margin_px=40), cv2.COLOR_GRAY2BGR)
    bh, bw = board.shape[:2]
    m_per_px = square / 60.0
    rng = np.random.default_rng(7)
    sets = []
    while len(sets) < 15:
        rvec = rng.uniform(-0.45, 0.45, 3)
        tvec = np.array([rng.uniform(-0.06, 0.02), rng.uniform(-0.05, 0.0), rng.uniform(0.35, 0.55)])
        corners = np.array([[0, 0, 0], [bw, 0, 0], [bw, bh, 0], [0, bh, 0]], np.float64) * m_per_px
        corners[:, :2] -= np.array([40, 40]) * m_per_px        # board coordinates start at the first inner corner
        img_pts, _ = cv2.projectPoints(corners, rvec, tvec, true.K, np.zeros(5))
        H = cv2.getPerspectiveTransform(np.float32([[0, 0], [bw, 0], [bw, bh], [0, bh]]), img_pts.reshape(4, 2).astype(np.float32))
        view = cv2.warpPerspective(board, H, (640, 480), borderValue=(200, 200, 200))
        found = find_corners(view, inner)
        if found is not None:
            sets.append(found)
    result = calibrate(sets, (640, 480), inner, square)
    assert result.fx == pytest.approx(600.0, rel=0.02)
    assert result.cx == pytest.approx(330.0, abs=8) and result.cy == pytest.approx(235.0, abs=8)
    assert result.rms_px < 0.5
    assert "fx:" in result.yaml()


def test_the_wide_lens_gives_sensible_directions_right_into_the_corners():
    """Without a limit, OpenCV put the picture's corners 40 degrees out: nearer the middle than the edge beside them."""
    from pathlib import Path
    from followdrone.config import load_config
    intr = Intrinsics.from_config(load_config(Path(__file__).resolve().parents[1] / "config" / "pi5.yaml").camera)
    away = lambda u, v: math.degrees(math.atan(math.hypot(*intr.normalize(u, v))))
    assert away(0, intr.cy) + away(639, intr.cy) == pytest.approx(103, abs=2)
    assert away(intr.cx, 0) + away(intr.cx, 479) == pytest.approx(75, abs=2)
    for corner in ((0, 0), (639, 0), (0, 479), (639, 479)):
        assert away(*corner) > 50
    for u, v in ((40, 60), (320, 20), (600, 100), (560, 440)):
        assert intr.pixel(*intr.normalize(u, v)) == pytest.approx((u, v), abs=4)
    # far outside the picture stays outside it, instead of coming back in on the way to the middle
    assert intr.pixel(3.0, 0.0)[0] > 639
