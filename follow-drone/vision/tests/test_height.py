"""The camera's check on the height reading: see followdrone/height.py."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from followdrone.camera import Intrinsics
from followdrone.config import CameraConfig, HeightConfig, load_config
from followdrone.controller import Command
from followdrone.geometry import Attitude, project
from followdrone.height import HeightCheck

CAM = CameraConfig(tilt_down_deg=15.0)
INTR = Intrinsics.from_config(CAM, 640, 480)
CFG = HeightConfig(min_seen_m=3.0)


def person(height, away=8.0, tall=1.7, hidden=0.0, pitch=0.0, **k):
    a = Attitude(0.0, pitch, 0.0)
    top = project(np.array([away, 0.0, height - tall]), INTR, CAM.tilt_down_deg, a)[1]
    feet = project(np.array([away, 0.0, height - hidden]), INTR, CAM.tilt_down_deg, a)[1]
    return SimpleNamespace(**{**dict(cx=INTR.cx, cy=(top + feet) / 2, h=feet - top, label="person", coasting=False), **k})


def fly(check, height, reading, secs=12.0, t0=0.0, sinks=0.0, pitch=0.0, climb=True, **k):
    """The drone answers every climb. Returns its real height and the last command."""
    cmd = Command()
    for i in range(int(secs * 30)):
        check.look(person(height, pitch=pitch, **k), INTR, 480, Attitude(0.0, pitch, 0.0), reading, t0 + i / 30)
        cmd = check.climb(Command(0.4, 0.0, 0.0, 0.1), 1 / 30) if climb else cmd
        height += -cmd.vz / 30 - sinks / 30
        reading += -cmd.vz / 30
    return height, cmd


def make(cfg=CFG):
    said = []
    return HeightCheck(cfg, CAM.tilt_down_deg, 1.7, said.append), said


@pytest.mark.parametrize("height", [2.2, 3.0, 5.0])
@pytest.mark.parametrize("away", [6.0, 8.0, 11.0])
def test_sees_the_height_without_the_reading(height, away):
    if person(height, away).cy + person(height, away).h / 2 >= 474:
        pytest.skip("the feet are below the picture")
    check, _ = make(HeightConfig())
    fly(check, height, height + 1.5, away=away)
    assert check.seen_m == pytest.approx(height, abs=0.05) and check.reads_high_m == pytest.approx(1.5, abs=0.05)


def test_climbs_back_when_the_drone_has_sunk_and_then_stops():
    check, _ = make()
    height, cmd = fly(check, 2.2, 3.7, secs=25)
    assert 2.95 < height < 3.3 and cmd.vz == 0.0 and cmd.vx == 0.4 and cmd.yaw_rate == 0.1


def test_keeps_its_height_while_the_air_pressure_falls():
    check, _ = make()
    height, _ = fly(check, 3.5, 3.5, secs=600, sinks=1.5 / 600)
    assert height > 2.75


def test_never_climbs_when_it_is_high_enough_or_switched_off():
    assert fly(make()[0], 3.2, 5.0, secs=20)[0] == 3.2
    assert fly(make(HeightConfig())[0], 2.0, 3.7, secs=20)[0] == 2.0


def test_hidden_legs_and_children_never_make_it_climb():
    assert fly(make()[0], 3.2, 3.2, hidden=0.9)[0] == 3.2
    assert fly(make()[0], 3.2, 3.2, tall=1.2)[0] == 3.2


def test_never_climbs_by_more_than_the_limit_until_handed_over_again():
    check, _ = make()
    climbed = 0.0
    for i in range(30 * 30):                # a height that looks stuck at 2 m, whatever the drone does
        check.look(person(2.0), INTR, 480, Attitude(0.0, 0.0, 0.0), 3.5, i / 30)
        climbed -= check.climb(Command(), 1 / 30).vz / 30
    assert climbed == pytest.approx(2.0, abs=0.05)
    check.reset()
    assert check.climb(Command(), 1 / 30).vz == 0.0       # and it has to look again first
    assert fly(check, 2.0, 3.5, t0=100, secs=12)[0] > 2.5


@pytest.mark.parametrize("bad", [dict(coasting=True), dict(label="marker"), dict(away=30.0)])
def test_says_nothing_when_it_cannot_tell(bad):
    check, _ = make()
    assert fly(check, 2.0, 3.5, **bad)[0] == 2.0 and check.seen_m is None


def test_ignores_pictures_taken_while_tipped_and_a_missing_reading():
    check, _ = make()
    assert fly(check, 2.2, 3.5, pitch=math.radians(9))[0] == 2.2
    for i in range(300):
        check.look(person(2.2), INTR, 480, Attitude(0.0, 0.0, 0.0), None, i / 30)
    assert check.seen_m is None


def test_an_old_look_is_forgotten():
    check, _ = make()
    fly(check, 2.2, 3.5, secs=10, climb=False)
    assert check.seen_m is not None
    check.look(None, INTR, 480, Attitude(0.0, 0.0, 0.0), 3.5, 30.0)
    assert check.seen_m is None and check.climb(Command(), 1 / 30).vz == 0.0


def test_warns_once():
    check, said = make(HeightConfig())
    fly(check, 3.0, 3.5)
    assert not said
    fly(check, 2.3, 3.8, t0=50)
    fly(check, 2.3, 3.8, t0=100)
    assert len(said) == 1 and "3.8" in said[0]


def test_on_in_the_backyard_and_only_watching_everywhere_else():
    for name, least in (("pi5_backyard_follow_medium", 3.0), ("pi5_backyard_chase_medium", 3.0), ("pi5_first_follow", 0.0)):
        assert load_config(f"config/{name}.yaml").height.min_seen_m == least
