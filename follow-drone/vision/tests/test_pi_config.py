"""The Pi settings: camera options that reach picamera2, and which models each config needs."""
import pathlib
import sys
import types

import pytest

from followdrone.appearance import HsvHistogram, make_appearance
from followdrone.camera import open_source
from followdrone.config import CameraConfig, load_config
from followdrone.judge import make_judge

CONFIG = pathlib.Path(__file__).resolve().parents[1] / "config"


@pytest.fixture
def fake_pi(monkeypatch):
    """Stand-ins for picamera2 and libcamera. Like the real one, setting a missing control is an error."""
    calls = {"controls": {"AfMode": None, "LensPosition": None}}

    class FakeCam:
        def __init__(self, tuning=None):
            calls["tuning"] = tuning

        @staticmethod
        def load_tuning_file(name):
            return {"version": 2.0, "algorithms": [{"rpi.awb": {}}, {"rpi.alsc": {}}]}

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
    assert fake_pi["config"]["transform"] == ("transform", 1, 1)          # mounted upside down
    assert fake_pi["tuning"]["algorithms"] == [{"rpi.awb": {}}]           # not the stock lens
    assert fake_pi["set"] == {"AfMode": "manual", "LensPosition": 0.1}


def test_rotation_turns_the_picture_round(fake_pi):
    open_source(CameraConfig(source="picamera2", rotation=180))
    assert fake_pi["config"]["transform"] == ("transform", 1, 1)
    with pytest.raises(ValueError, match="rotation"):
        open_source(CameraConfig(source="picamera2", rotation=90))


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


@pytest.mark.parametrize("path", sorted(CONFIG.glob("pi5*.yaml")), ids=lambda p: p.name)
def test_every_drone_config_keeps_the_limits(path):
    cfg = load_config(path)
    # the backyard files alone may go lower, to stay below a one-storey roof; the reasons are in the first
    lowest = 2.0 if path.name in ("pi5_backyard_follow.yaml", "pi5_backyard_follow_medium.yaml", "pi5_backyard_chase_medium.yaml",
                                    "pi5_backyard_backoff_medium.yaml", "pi5_backyard_follow_reid.yaml", "pi5_backyard_chase_reid.yaml", "pi5_bench_people.yaml") else 3.0
    assert (cfg.behaviour.min_alt_m, cfg.behaviour.max_alt_m, cfg.follow.min_range_m) == (lowest, 20.0, 4.0)
    assert cfg.mavlink.heartbeat_timeout_s <= 2.5 and cfg.mavlink.height_timeout_s <= 1.0
    assert cfg.mavlink.live is False and cfg.hailo.timeout_ms <= 200
    assert cfg.mavlink.rate_hz >= cfg.camera.fps


def test_the_backyard_file_changes_only_the_distance_the_lowest_height_and_the_calmer_follow():
    yard, first = load_config(CONFIG / "pi5_backyard_follow.yaml"), load_config(CONFIG / "pi5_first_follow.yaml")
    assert yard.follow.target_range_m == 8.0 and yard.follow.hold_altitude and yard.follow.forward.limit == 1.5
    yard.follow.target_range_m, yard.behaviour.min_alt_m = first.follow.target_range_m, first.behaviour.min_alt_m
    assert yard.follow.pace_slack > 0                   # the calmer follow, tried in the yard first
    yard.follow.pace_slack, yard.follow.pace_check_accel = first.follow.pace_slack, first.follow.pace_check_accel
    assert yard.height.min_seen_m == 3.0                # the camera's check on the height reading, the same
    yard.height.min_seen_m = first.height.min_seen_m
    assert yard == first


def test_the_medium_backyard_file_changes_only_the_network_and_its_rate():
    small, medium = load_config(CONFIG / "pi5_backyard_follow.yaml"), load_config(CONFIG / "pi5_backyard_follow_medium.yaml")
    assert medium.detector.yolo.model.endswith("/yolov8m_h10.hef")
    assert medium.camera.fps == medium.mavlink.rate_hz == 30
    medium.detector.yolo.model = small.detector.yolo.model
    medium.camera.fps, medium.mavlink.rate_hz = small.camera.fps, small.mavlink.rate_hz
    assert medium == small


def test_the_re_id_backyard_file_changes_only_re_id():
    medium, reid = load_config(CONFIG / "pi5_backyard_follow_medium.yaml"), load_config(CONFIG / "pi5_backyard_follow_reid.yaml")
    assert medium.selector.reid == "none" and reid.selector.reid == "hailo" and reid.hailo.reid_model
    assert medium.selector.reid_wait_s == 0 and reid.selector.reid_wait_s == 30
    reid.selector.reid_wait_s = 0.0
    reid.selector.reid, reid.hailo.reid_model = medium.selector.reid, medium.hailo.reid_model
    assert reid == medium


def test_the_faster_chase_is_a_file_of_its_own():
    """Starting the usual file must never turn it on."""
    slow, fast = load_config(CONFIG / "pi5_backyard_follow_medium.yaml"), load_config(CONFIG / "pi5_backyard_chase_medium.yaml")
    assert slow.follow.forward.limit == 1.5 and slow.follow.chase.near_limit == slow.follow.chase.back_limit == 0
    c = fast.follow.chase
    assert fast.follow.forward.limit == 3.0 and 0 < c.near_limit <= 1.5 and c.closing_limit <= 0.6 and c.back_limit == 3.0
    fast.follow.forward.limit, fast.follow.chase = slow.follow.forward.limit, slow.follow.chase
    assert fast == slow


def test_the_backoff_settings_are_the_chase_with_the_speed_limit_of_the_slow_one():
    slow, fast, off = (load_config(CONFIG / f"pi5_backyard_{n}_medium.yaml") for n in ("follow", "chase", "backoff"))
    assert off.follow.forward.limit == slow.follow.forward.limit == 1.5 and off.follow.chase == fast.follow.chase
    off.follow.forward.limit = fast.follow.forward.limit
    assert off == fast


def test_the_chase_with_re_id_is_the_chase_file_and_nothing_but_re_id():
    chase, both = load_config(CONFIG / "pi5_backyard_chase_medium.yaml"), load_config(CONFIG / "pi5_backyard_chase_reid.yaml")
    twin = load_config(CONFIG / "pi5_backyard_follow_reid.yaml")
    assert both.selector == twin.selector and both.hailo == twin.hailo and both.selector.reid == "hailo"
    both.selector, both.hailo = chase.selector, chase.hailo
    assert both == chase and both.follow.forward.limit == 3.0 and twin.follow.forward.limit == 1.5


def test_the_bench_file_cannot_fly(capsys):
    from followdrone import app
    for path in CONFIG.glob("*.yaml"):
        assert load_config(path).bench == (path.name == "pi5_bench_people.yaml")
    args = ["--config", str(CONFIG / "pi5_bench_people.yaml"), "--mavlink", "udp:127.0.0.1:1", "--live", "--no-display"]
    assert app.main(args) == 2 and "bench only" in capsys.readouterr().err
