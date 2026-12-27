"""The Pi settings: camera options that reach picamera2, and which models each config needs."""
import pathlib
import sys
import types

import numpy as np
import pytest

from followdrone.appearance import HsvHistogram, make_appearance
from followdrone.camera import Intrinsics, open_source
from followdrone.config import CameraConfig, load_config
from followdrone.judge import make_judge

CONFIG = pathlib.Path(__file__).resolve().parents[1] / "config"


@pytest.fixture
def fake_pi(monkeypatch):
    """Stand-ins for picamera2 and libcamera. Like the real one, setting a missing control is an error."""
    calls = {"controls": {"AfMode": None, "LensPosition": None}}

    class FakeCam:
        @property
        def camera_controls(self):
            return calls["controls"]

        def create_video_configuration(self, **kw):
            calls["config"] = kw
            return kw

        def configure(self, c):
            pass

        def set_controls(self, c):
            missing = set(c) - set(calls["controls"])
            if missing:
                raise RuntimeError(f"Control {missing} is not advertised by libcamera")
            calls["set"] = c

        def start(self):
            calls["started"] = True

    libcamera = types.SimpleNamespace(
        controls=types.SimpleNamespace(AfModeEnum=types.SimpleNamespace(Manual="manual")),
        Transform=lambda hflip=0, vflip=0: ("transform", hflip, vflip))
    monkeypatch.setitem(sys.modules, "picamera2", types.SimpleNamespace(Picamera2=FakeCam))
    monkeypatch.setitem(sys.modules, "libcamera", libcamera)
    return calls


def test_pi5_settings_read_the_full_sensor_and_lock_the_focus(fake_pi):
    open_source(load_config(CONFIG / "pi5.yaml").camera)
    assert fake_pi["config"]["main"]["size"] == (640, 480)
    assert fake_pi["config"]["sensor"] == {"output_size": (1640, 1232)}
    assert "transform" not in fake_pi["config"]
    assert fake_pi["set"] == {"AfMode": "manual", "LensPosition": 0.1}


def test_rotation_turns_the_picture_round(fake_pi):
    open_source(CameraConfig(source="picamera2", rotation=180))
    assert fake_pi["config"]["transform"] == ("transform", 1, 1)
    with pytest.raises(ValueError, match="rotation"):
        open_source(CameraConfig(source="picamera2", rotation=45))


@pytest.mark.parametrize("rotation, corner", [(90, (0, -1)), (270, (-1, 0))])
def test_a_camera_on_its_side_gives_a_tall_upright_picture(fake_pi, rotation, corner):
    src = open_source(CameraConfig(source="picamera2", rotation=rotation, width=480, height=640))
    assert fake_pi["config"]["main"]["size"] == (640, 480) and "transform" not in fake_pi["config"]
    picture = np.zeros((480, 640, 3), np.uint8)
    picture[0, 0] = 255                                         # top left as the sensor sees it
    request = types.SimpleNamespace(make_array=lambda name: picture, release=lambda: None,
                                    get_metadata=lambda: {"SensorTimestamp": 10 ** 9})
    src.job = types.SimpleNamespace(get_result=lambda timeout: request)
    frame, _t = src.read()
    assert frame.shape == (640, 480, 3) and frame[corner].min() == 255


@pytest.mark.parametrize("upright, base", [("pi5_upright", "pi5"), ("pi5_yolo_upright", "pi5_yolo")])
def test_the_upright_settings_only_turn_the_camera_and_hold_the_floor(upright, base):
    up, flat = load_config(CONFIG / f"{upright}.yaml"), load_config(CONFIG / f"{base}.yaml")
    a, b = Intrinsics.from_config(up.camera), Intrinsics.from_config(flat.camera)
    assert a.fx == pytest.approx(b.fx, rel=0.01)                # the same lens, turned
    for name in ("rotation", "width", "height", "hfov_deg"):
        setattr(up.camera, name, getattr(flat.camera, name))
    up.behaviour.floor_climb_rate = flat.behaviour.floor_climb_rate
    assert up == flat


def test_a_camera_without_its_focus_motor_driver_warns_and_still_starts(fake_pi, capsys):
    fake_pi["controls"] = {}
    open_source(CameraConfig(source="picamera2", focus_dioptres=0.1))
    assert fake_pi["started"] and "set" not in fake_pi
    assert "vcm" in capsys.readouterr().err


def test_the_yolo_only_config_needs_no_clip_or_vlm_file():
    cfg = load_config(CONFIG / "pi5_yolo.yaml")
    assert cfg.detector.type == "hailo_yolo" and cfg.camera.source == "picamera2" and cfg.follow.min_range_m == 4.0
    assert make_judge(cfg.selector.judge, cfg.hailo) is None
    assert isinstance(make_appearance(cfg.selector.appearance, cfg.hailo), HsvHistogram)


def test_the_drone_stops_following_by_voltage_before_the_flight_controllers_failsafe():
    for name in ("pi5.yaml", "pi5_yolo.yaml", "pi5_hailo.yaml"):
        b = load_config(f"config/{name}").behaviour
        assert b.battery_min_v == 21.4 and b.battery_min_pct == 0
