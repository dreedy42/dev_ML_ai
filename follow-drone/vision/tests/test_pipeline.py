"""End to end on the synthetic scene: the detector finds the target where it really is,
and the whole loop runs without a camera, a screen or a flight controller."""
import csv
import math

import pytest

from followdrone.app import run
from followdrone.camera import Intrinsics, SyntheticSource
from followdrone.config import Config, load_config
from followdrone.controller import Command
from followdrone.detector import make_detector
from followdrone.mavlink_io import VELOCITY_YAWRATE_MASK, DryRunVehicle


@pytest.mark.parametrize("detector,target", [("aruco", "aruco"), ("color", "ball")])
def test_detector_finds_the_synthetic_target(detector, target):
    cfg = Config()
    cfg.camera.synthetic_target = target
    cfg.detector.type = detector
    source = SyntheticSource(cfg.camera)
    intr = Intrinsics.from_fov(cfg.camera.width, cfg.camera.height, cfg.camera.hfov_deg)
    det = make_detector(cfg.detector, intr)
    found, worst = 0, 0.0
    for _ in range(120):
        frame, _t = source.read()
        d = det.detect(frame)
        if d is not None:
            found += 1
            cx, cy, _size = source.truth
            worst = max(worst, math.hypot(d.cx - cx, d.cy - cy))
    assert found >= 114                    # at least 95 % of frames
    assert worst < 3.0                     # within 3 pixels of the true centre


def test_aruco_range_matches_the_pinhole_model():
    cfg = Config()
    source = SyntheticSource(cfg.camera)
    intr = Intrinsics.from_fov(cfg.camera.width, cfg.camera.height, cfg.camera.hfov_deg)
    det = make_detector(cfg.detector, intr)
    frame, _t = source.read()
    d = det.detect(frame)
    _cx, _cy, side_px = source.truth
    expected = intr.fx * cfg.detector.aruco.marker_size_m / side_px
    assert d.range_m == pytest.approx(expected, rel=0.05)


def test_full_loop_runs_headless_and_steers_towards_the_target(tmp_path):
    cfg = Config()
    cfg.camera.source = "synthetic"
    cfg.log.dir = str(tmp_path)
    agree = []

    def check(source, det, track, cmd):
        if track is not None and not track.coasting:
            offset = source.truth[0] - cfg.camera.width / 2
            if abs(offset) > 40:                       # clearly off centre
                agree.append((cmd.yaw_rate > 0) == (offset > 0))

    stats = run(cfg, connect=False, display=False, max_frames=150, on_frame=check)
    assert stats.frames == 150
    assert stats.tracked >= 135                        # target locked after lock_after_s
    assert stats.sent == 0                             # dry run never sends
    assert len(agree) > 50 and sum(agree) / len(agree) > 0.95
    logs = list(tmp_path.glob("run_*.csv"))
    rows = logs[0].read_text().splitlines()
    assert len(logs) == 1 and len(rows) == 151
    header = rows[0].split(",")
    for column in ("target_id", "azimuth_deg", "roll_deg", "state", "lock"):
        assert column in header


def test_dry_run_vehicle_never_sends():
    v = DryRunVehicle()
    assert v.send(Command(1.0, 0.0, 0.0, 0.5)) is False


def test_velocity_mask_uses_velocity_and_yaw_rate_only():
    ignore_position, use_velocity, ignore_accel = 0b111, 0b111000, 0b111000000
    ignore_yaw, use_yaw_rate = 1 << 10, 1 << 11
    assert VELOCITY_YAWRATE_MASK & ignore_position == ignore_position
    assert VELOCITY_YAWRATE_MASK & use_velocity == 0
    assert VELOCITY_YAWRATE_MASK & ignore_accel == ignore_accel
    assert VELOCITY_YAWRATE_MASK & ignore_yaw
    assert VELOCITY_YAWRATE_MASK & use_yaw_rate == 0


def test_config_files_load_and_reject_typos(tmp_path):
    cfg = load_config("config/default.yaml")
    assert cfg.detector.type == "aruco" and cfg.mavlink.live is False
    pi5 = load_config("config/pi5.yaml")
    assert pi5.camera.source == "picamera2" and pi5.mavlink.live is False
    bad = tmp_path / "bad.yaml"
    bad.write_text("camera:\n  widht: 640\n")
    with pytest.raises(KeyError):
        load_config(bad)


class FlakyCamera:
    """A live camera that misses some pictures: None for reads in `gaps`, None for ever after `last`."""
    live = True

    def __init__(self, cfg, gaps=(), last=None):
        self.inner = SyntheticSource(cfg)
        self.gaps, self.last, self.reads = set(gaps), last, 0

    def read(self):
        self.reads += 1
        if self.reads in self.gaps or (self.last is not None and self.reads > self.last):
            return None, 0.0
        return self.inner.read()

    def release(self):
        pass


def test_a_live_camera_missing_a_few_pictures_does_not_end_the_run(tmp_path):
    cfg = Config()
    cfg.log.dir = str(tmp_path)
    vehicle = DryRunVehicle()
    stats = run(cfg, display=False, max_frames=60, source=FlakyCamera(cfg.camera, gaps=range(20, 26)),
                vehicle=vehicle)
    assert stats.frames == 60 and stats.dropped == 6


def test_a_live_camera_that_stops_ends_the_run_and_holds_still(tmp_path):
    cfg = Config()
    cfg.log.dir = str(tmp_path)
    cfg.camera.dropout_s = 0.2
    vehicle = DryRunVehicle()
    stats = run(cfg, display=False, max_frames=500, source=FlakyCamera(cfg.camera, last=30), vehicle=vehicle)
    assert stats.frames == 30 and stats.dropped > 0
    assert vehicle.last.is_zero                     # while waiting it asked the drone to hold still


class PilotFlying(DryRunVehicle):
    """The pilot is flying by hand and the code rides along."""

    def __init__(self):
        super().__init__()
        self.mode = "STABILIZE"


def test_watch_only_run_logs_what_following_would_ask_for(tmp_path):
    cfg = Config()
    cfg.camera.source = "synthetic"
    cfg.log.dir = str(tmp_path)
    vehicle = PilotFlying()
    stats = run(cfg, display=False, max_frames=150, vehicle=vehicle)
    assert stats.sent == 0
    with next(tmp_path.glob("run_*.csv")).open() as f:
        rows = list(csv.DictReader(f))
    assert {r["state"] for r in rows} == {"IDLE"}
    assert all(float(r[c]) == 0 for r in rows for c in ("vx", "vy", "vz", "yaw_rate"))
    turning = [r for r in rows if r["azimuth_deg"] and abs(float(r["azimuth_deg"])) > 5]
    agree = [float(r["want_yaw_rate"]) * float(r["azimuth_deg"]) > 0 for r in turning]
    assert len(agree) > 30 and sum(agree) / len(agree) > 0.95


def test_after_a_stall_the_row_says_so_and_the_speed_builds_up_again(tmp_path, monkeypatch):
    """The vehicle puts zero speed in place of the first command after a stall."""
    from followdrone.controller import FollowController
    held = []
    monkeypatch.setattr(FollowController, "held", lambda self: held.append(len(vehicle.seen)))

    class Stalled(DryRunVehicle):
        overrode, seen = False, []

        def send(self, cmd):
            self.seen.append(cmd)
            self.overrode = len(self.seen) == 30
            return True
    vehicle = Stalled()
    cfg = Config()
    cfg.camera.source = "synthetic"
    cfg.log.dir = str(tmp_path)
    run(cfg, display=False, max_frames=40, vehicle=vehicle)
    rows = list(csv.DictReader(next(tmp_path.glob("run_*.csv")).open()))
    assert [i for i, r in enumerate(rows) if r["stalled"] == "1"] == [29]
    assert float(rows[29]["vx"]) == float(rows[29]["yaw_rate"]) == 0.0
    assert 30 in held
    parts = sum(float(rows[35][k]) for k in ("poll_ms", "detect_ms", "steer_ms"))
    assert abs(parts - float(rows[35]["work_ms"])) < 0.1
