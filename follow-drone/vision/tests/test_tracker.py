import pytest

from followdrone.config import TrackerConfig
from followdrone.detector import Detection
from followdrone.tracker import Tracker


def test_no_track_before_first_detection():
    assert Tracker(TrackerConfig()).update(None, 0.0) is None


def test_follows_a_moving_target_and_learns_its_velocity():
    tr = Tracker(TrackerConfig())
    track = None
    for i in range(60):                       # 2 s at 30 fps, moving 100 px/s to the right
        t = i / 30.0
        track = tr.update(Detection(100 + 100 * t, 200, 40, 40), t)
    assert track.cx == pytest.approx(100 + 100 * (59 / 30.0), abs=3)
    assert track.vx == pytest.approx(100, abs=10)
    assert abs(track.vy) < 10
    assert not track.coasting


def test_coasts_through_a_short_gap_then_drops_the_target():
    cfg = TrackerConfig(max_coast_s=0.5)
    tr = Tracker(cfg)
    for i in range(30):
        tr.update(Detection(100 + 3 * i, 200, 40, 40), i / 30.0)       # 90 px/s
    t0 = 29 / 30.0
    track = tr.update(None, t0 + 0.2)
    assert track is not None and track.coasting
    assert track.cx > 100 + 3 * 29                                     # kept moving on prediction
    assert tr.update(None, t0 + 0.6) is None                           # past max_coast_s
    assert tr.update(None, t0 + 0.7) is None


def test_range_is_smoothed():
    tr = Tracker(TrackerConfig())
    tr.update(Detection(100, 100, 40, 40, range_m=3.0), 0.0)
    track = tr.update(Detection(100, 100, 40, 40, range_m=4.0), 0.033)
    assert 3.0 < track.range_m < 4.0
