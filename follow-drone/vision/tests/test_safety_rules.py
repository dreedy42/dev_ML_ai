"""The safety rules in CODE_GUIDE.md, each checked where it takes effect. Break the rule and one of these fails."""
from types import SimpleNamespace

import numpy as np
import pytest

from followdrone.app import run
from followdrone.config import Config, FollowConfig, MavlinkConfig, load_config
from followdrone.controller import Command, FollowController
from followdrone.mavlink_io import DryRunVehicle, MavlinkVehicle
from followdrone.detector import Detection
from followdrone.tracker import Track

from test_mavlink import GUIDED, PretendVehicle, free_port, wait_for


def person(d, coasting=False, since=0.0, cy=240, h=100):
    return Track(320, cy, 0, 0, 40, h, d, coasting, 1.0, since_seen_s=since, label="person")


def walk_in(c, speed=3.0):
    """The person overtakes a drone that stands still, then walks on: seen going away inside 4 m."""
    d, out = 2.0, None
    for i in range(20):
        out = c.step(person(d), 640, 480, 1 / 30, velocity=(0.0, 0.0, 0.0))
        d += speed / 30
    return d - speed / 30, out


def test_feed_forward_does_not_close_in_inside_the_minimum():
    c = FollowController(load_config("config/pi5.yaml").follow)
    d, cmd = walk_in(c)
    assert d < 4.0 and c.target_velocity[0] > 2.0
    assert cmd.vx <= 0


def test_a_person_cut_off_at_the_top_is_not_approached():
    c = FollowController(FollowConfig())
    assert c.step(person(12.0, cy=60, h=120), 640, 480, 1 / 30).vx <= 0


class Flying(DryRunVehicle):
    def __init__(self, **kw):
        super().__init__()
        self.mode, self.alt_m, self.velocity, self.battery_v, self.log = "GUIDED", 5.0, (0., 0., 0.), 24.0, []
        self.__dict__.update(kw)

    def send(self, cmd):
        self.log.append(cmd)
        return True

    def close(self):
        self.log.append("closed")


@pytest.mark.parametrize("bad", [dict(mode="LOITER"), dict(link_ok=False), dict(alt_m=None), dict(battery_v=20.0)])
def test_app_sends_the_checked_command(bad):
    cfg = Config()
    cfg.camera.source, cfg.log.csv = "synthetic", False
    cfg.behaviour.battery_min_v, cfg.behaviour.battery_low_s = 21.4, 0.0
    good, v = Flying(), Flying(**bad)
    run(cfg, display=False, max_frames=60, vehicle=good)
    run(cfg, display=False, max_frames=60, vehicle=v)
    assert any(not c.is_zero for c in good.log[:-1])           # the scene does ask for movement
    assert v.log[-1] == "closed" and all(c.is_zero for c in v.log[:-1])


def test_live_never_arms_or_changes_mode_and_ends_with_a_zero():
    port = free_port()
    fake = PretendVehicle(port)
    fake.custom_mode = GUIDED
    try:
        v = MavlinkVehicle(MavlinkConfig(url=f"tcp:127.0.0.1:{port}", live=True, rate_hz=1), heartbeat_timeout_s=3)
        assert wait_for(lambda: (v.poll(), v.mode == "GUIDED")[1])
        assert v.send(Command(1.0, 0, 0, 0.5))
        # Closing a TCP socket with unread telemetry in it throws away what was just sent. The serial port
        # does not do that, so let the stop arrive before the socket goes.
        really_close = v.conn.close
        v.conn.close = lambda: (wait_for(lambda: len(fake.received) == 2), really_close())
        v.close()                              # straight after: the rate limit must not swallow the stop
        assert len(fake.received) == 2, fake.state(v)
        assert (fake.received[-1].vx, fake.received[-1].yaw_rate) == (0, 0)
        assert set(fake.commands) == {511} and set(fake.seen) <= {"COMMAND_LONG", "SET_POSITION_TARGET_LOCAL_NED",
                                                                    "PARAM_REQUEST_READ"}
    finally:
        fake.stop()


class Script:
    """Blank pictures, 30 a second, with the mode set by frame number."""
    live = False

    def __init__(self, vehicle, modes, n):
        self.v, self.modes, self.n, self.i = vehicle, modes, n, -1

    def read(self):
        self.i += 1
        self.v.mode = self.modes(self.i)
        return (None if self.i >= self.n else np.zeros((480, 640, 3), np.uint8)), self.i / 30

    def release(self):
        pass


def ids(monkeypatch, modes, people, n):
    cfg = Config()
    cfg.log.csv = False
    cfg.selector.appearance, cfg.selector.reacquire_s = "none", 1.0
    v = Flying()
    src = Script(v, modes, n)
    monkeypatch.setattr("followdrone.app.make_detector", lambda *a: SimpleNamespace(
        detect_all=lambda f: [Detection(x, 240, 60, 150, 0.9, 8.0, "person") for x in people(src.i)]))
    out = []
    run(cfg, display=False, vehicle=v, source=src, on_frame=lambda s, d, k, c: out.append(k.cx if k else None))
    return out


def test_switching_into_guided_picks_the_target_afresh(monkeypatch):
    # locked on the one in the middle; the pilot takes over while they walk off centre and back into GUIDED
    out = ids(monkeypatch, lambda i: "LOITER" if 60 <= i < 160 else "GUIDED",
              lambda i: [320 + 2 * max(0, min(i - 60, 90)), 60 + 2 * max(0, min(i - 60, 90)) + 60], 200)
    assert abs(out[50] - 320) < 20 and out[159] > 480 and out[199] < 320


def test_in_guided_a_lost_person_is_never_replaced_by_somebody_else(monkeypatch):
    out = ids(monkeypatch, lambda i: "GUIDED", lambda i: [320] if i < 40 else ([60] if i > 120 else []), 240)
    assert out[35] is not None and all(x is None for x in out[120:])


def coast(d, towards):
    """Following somebody d metres away, then a gap: the speed asked for during the gap."""
    c = FollowController(load_config("config/pi5.yaml").follow)
    for i in range(20):
        c.step(person(d - towards * i / 30), 640, 480, 1 / 30, velocity=(0.0, 0.0, 0.0))
    c.last_vx = 1.0                                     # whatever the last speed was
    return c.step(person(d - towards * 20 / 30, coasting=True, since=0.1), 640, 480, 1 / 30, velocity=(0.0, 0.0, 0.0)).vx


def test_a_gap_keeps_the_speed_only_when_the_person_is_far_and_not_coming_closer():
    assert coast(12.0, -1.5) > 0.5
    assert coast(4.0, -1.0) <= 0                         # 4.7 m at the end: inside min_range_m + 1
    assert coast(12.0, 2.0) <= 0                         # coming towards the drone
