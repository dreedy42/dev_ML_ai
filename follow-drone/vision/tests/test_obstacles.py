"""Staying out of walls and trees: metres from the depth network, the map, and the last check on the speed."""
import importlib.util
import math
import pathlib
import time
import types

import numpy as np
import pytest

from followdrone import app
from followdrone.camera import Intrinsics
from followdrone.config import ObstacleConfig, load_config
from followdrone.controller import Command
from followdrone.geometry import Attitude, body_from_camera, level_from_body
from followdrone.hailo import ChipError, HailoDepth
from followdrone.obstacles import COLS, ROWS, Guard, Room, Sight, SpaceMap, top_speed
from followdrone.sim import SimCamera, SimConfig, SimVehicle, World, sim_config

CONFIG = pathlib.Path(__file__).resolve().parents[1] / "config"
CAMERA = load_config(CONFIG / "pi5.yaml").camera
TILT = CAMERA.tilt_down_deg
INTR = Intrinsics.from_config(CAMERA)
TRUE = dict(squash_gain=1.0, squash_power=1.0)          # for answers that are not squeezed together


def answer(height, wall=None, att=Attitude(), a=0.09, b=0.0, squash=None, half=math.inf):
    """What a network would say, in its own unit, over level ground with a wall across the way this far ahead."""
    u, v = np.meshgrid((np.arange(COLS) + 0.5) * 640 / COLS, (np.arange(ROWS) + 0.5) * 480 / ROWS)
    rays = np.array([[*INTR.normalize(x, y), 1.0] for x, y in zip(u.ravel(), v.ravel())])
    d = rays @ (level_from_body(att) @ body_from_camera(TILT)).T
    inverse = np.maximum(d[:, 2] / height, 0.002)
    if wall is not None:
        on = (d[:, 0] > 0.05) & (d[:, 0] / wall > inverse) & (np.abs(d[:, 1]) * wall < half * np.maximum(d[:, 0], 0.05))
        far = np.full(len(d), float(wall))
        if squash:
            far = height * squash[0] * (wall / height) ** squash[1]
        inverse = np.where(on, d[:, 0] / far, inverse)
    return ((inverse - b) / a).reshape(ROWS, COLS)


def ahead(found):
    way, far = found
    return float(far[np.abs(way) < math.radians(6)].min())


@pytest.mark.parametrize("wall", [4.0, 6.0, 9.0])
@pytest.mark.parametrize("att", [Attitude(), Attitude(roll=0.1, pitch=-0.12, yaw=2.0), Attitude(pitch=0.1)])
def test_a_wall_is_measured_in_metres_by_the_ground_in_front_of_it(wall, att):
    sight = Sight(ObstacleConfig(**TRUE), INTR, 640, 480, TILT)
    sight.look(answer(3.5, 9.0, att, b=0.01), att, 3.5)                    # near a wall it needs the scale from before
    assert ahead(sight.look(answer(3.5, wall, att, b=0.01), att, 3.5)) == pytest.approx(wall, rel=0.12)


def test_a_pole_that_fills_part_of_a_cell_is_not_read_as_far_away():
    far, pole = answer(3.5), answer(3.5, 4.0)
    picture = far.copy()
    picture[:, 39:41] = 0.45 * pole[:, 39:41] + 0.55 * far[:, 39:41]        # a pole 4 m ahead, mixed with what is behind it
    read = {}
    for gain in (0.0, 1.0):
        sight = Sight(ObstacleConfig(thin_gain=gain, **TRUE), INTR, 640, 480, TILT)
        sight.look(far, Attitude(), 3.5)
        read[gain] = ahead(sight.look(picture, Attitude(), 3.5))
    assert read[0.0] > 7.0 and 3.5 < read[1.0] < 5.5


def test_a_wall_reads_the_same_with_and_without_the_help_for_thin_things():
    one, two = (Sight(ObstacleConfig(thin_gain=g, **TRUE), INTR, 640, 480, TILT).look(answer(3.5, 6.0), Attitude(), 3.5)[1] for g in (0.0, 1.0))
    np.testing.assert_allclose(one, two, rtol=0.02)


def test_level_ground_alone_is_not_an_obstacle():
    sight = Sight(ObstacleConfig(), INTR, 640, 480, TILT)
    for height in (2.0, 3.5, 6.0):
        _, far = sight.look(answer(height), Attitude(), height)
        assert not (far < ObstacleConfig().range_m).any()


def test_the_way_the_network_squeezes_distances_is_undone():
    cfg = ObstacleConfig()
    for wall in (3.0, 5.0, 7.0):
        sight = Sight(cfg, INTR, 640, 480, TILT)
        sight.look(answer(3.5), Attitude(), 3.5)
        got = ahead(sight.look(
            answer(3.5, wall, squash=(cfg.squash_gain, cfg.squash_power)), Attitude(), 3.5))
        assert 0.6 * wall < got < 1.2 * wall         # reading it too near is the safe side


def test_a_better_network_only_makes_it_more_careful():
    """If the real one does not squeeze distances, the correction must read a near wall too near, never too far."""
    for wall in (2.0, 4.0, 6.0):
        sight = Sight(ObstacleConfig(), INTR, 640, 480, TILT)
        sight.look(answer(3.5), Attitude(), 3.5)
        assert ahead(sight.look(answer(3.5, wall), Attitude(), 3.5)) <= wall * 1.05


def test_the_remembered_scale_still_works_right_in_front_of_a_wall():
    sight = Sight(ObstacleConfig(**TRUE), INTR, 640, 480, TILT)
    sight.look(answer(3.5, 8.0), Attitude(), 3.5)
    # so near that the wall fills the picture, where the ground is looked for too
    assert ahead(sight.look(answer(3.5, 1.5), Attitude(), 3.5)) < 2.5


def test_nothing_is_measured_without_a_height_or_from_nonsense():
    sight = Sight(ObstacleConfig(), INTR, 640, 480, TILT)
    assert sight.look(answer(3.5), Attitude(), None) is None
    assert sight.look(answer(3.5), Attitude(), 0.4) is None
    assert sight.look(np.full((ROWS, COLS), np.nan), Attitude(), 3.5) is None


def test_the_person_being_followed_is_not_an_obstacle_but_what_is_beside_them_is():
    sight = Sight(ObstacleConfig(**TRUE), INTR, 640, 480, TILT)
    thing = answer(3.5, 5.0, half=0.3)
    assert ahead(sight.look(thing, Attitude(), 3.5)) == pytest.approx(5.0, rel=0.15)
    way, far = sight.look(thing, Attitude(), 3.5, person=(270.0, 40.0, 360.0, 420.0))
    assert not (far < 9.0).any()
    way, far = sight.look(answer(3.5, 5.0), Attitude(), 3.5, person=(270.0, 40.0, 360.0, 420.0))
    assert (far < 7.0).any()


def test_the_map_remembers_a_wall_behind_after_turning_round():
    m = SpaceMap(ObstacleConfig())
    way = np.radians(np.arange(-40, 41, 2.0))
    for i in range(4):
        m.add(np.zeros(2), 0.0, way, 4.0 / np.cos(way), 0.1 * i)
    # up to an eighth nearer than it was seen, and half a cell (SpaceMap.SPREAD)
    assert 3.2 < m.nearest(np.zeros(2), 0.0, 1.0) < 4.3
    assert 5.2 < m.nearest(np.array([-2.0, 0.0]), 0.0, 1.0) < 6.3
    assert m.nearest(np.zeros(2), math.pi, 1.0) is None
    assert m.nearest(np.zeros(2), 0.0, 500.0) is None                      # forgotten


def test_one_odd_look_is_not_believed_and_a_thing_that_has_gone_is_cleared():
    m = SpaceMap(ObstacleConfig())
    way, none = np.radians(np.arange(-20, 21, 1.0)), np.full(41, np.inf)
    m.add(np.zeros(2), 0.0, way, np.full(41, 3.0), 0.0)
    assert m.nearest(np.zeros(2), 0.0, 0.1) is None
    for i in range(3):
        m.add(np.zeros(2), 0.0, way, np.full(41, 3.0), 0.1 * i)
    assert m.nearest(np.zeros(2), 0.0, 0.5) is not None
    for i in range(12):
        m.add(np.zeros(2), 0.0, way, none, 1.0 + 0.1 * i)
    assert m.nearest(np.zeros(2), 0.0, 3.0) is None


def test_the_map_moves_along_without_mixing_up_places():
    m = SpaceMap(ObstacleConfig())
    way = np.radians(np.arange(-5, 6, 1.0))
    for i in range(3):
        m.add(np.zeros(2), 0.0, way, np.full(11, 5.0), 0.0)
    for north in np.arange(0.0, -40.0, -1.0):                              # flies away backwards, farther than the map is wide
        m.add(np.array([north, 0.0]), math.pi, way, np.full(11, np.inf), 1.0)
        found = m.nearest(np.array([north, 0.0]), 0.0, 1.0)
        assert found is None or 4.1 - north < found < 5.4 - north
    assert m.nearest(np.array([-39.0, 0.0]), 0.0, 1.0) is None


def test_top_speed_always_leaves_room_to_stop():
    assert top_speed(0.0, 0.6, 1.5) == 0.0 and top_speed(-1.0, 0.6, 1.5) == 0.0
    for room in (0.5, 2.0, 8.0):
        v = top_speed(room, 0.6, 1.5)
        assert v * 0.6 + v * v / 3.0 == pytest.approx(room)


class Net:
    """Stands in for the chip: answers on the picture after next."""

    def __init__(self, say):
        self.say, self.busy, self.started, self.closed = say, None, 0, False

    def start(self, frame):
        self.started, self.busy = self.started + 1, 1

    def ready(self):
        if self.busy is None:
            return None
        if self.busy:
            self.busy -= 1
            return None
        self.busy = None
        return self.say()

    def close(self):
        self.closed = True


def guard_with(say, **settings):
    return Guard(ObstacleConfig(**{**TRUE, **settings}), INTR, 640, 480, TILT, Net(say))


def fly(guard, seconds, t0=0.0, place=(0.0, 0.0), heading=0.0):
    for i in range(int(seconds * 30)):
        guard.start(None)
        guard.update(t0 + i / 30, Attitude(yaw=heading), 3.5, np.array(place, float), heading)


def test_it_slows_then_stops_in_front_of_a_wall_and_never_speeds_up_or_backs_away():
    guard = guard_with(lambda: answer(3.5, 5.0), margin_m=2.0)
    fly(guard, 1.0)
    assert 2.1 < guard.room.room_ahead_m < 3.3
    slowed = guard.limit(Command(3.0, 0.0, 0.1, 0.4))
    assert 1.0 < slowed.vx < 2.9 and guard.slowing and (slowed.vz, slowed.yaw_rate) == (0.1, 0.4)
    assert guard.limit(Command(0.3)).vx == 0.3 and not guard.slowing
    assert guard.limit(Command(-0.5)).vx == -0.5
    near = guard_with(lambda: answer(3.5, 5.0), margin_m=6.0)
    fly(near, 1.0)
    assert near.room.room_ahead_m == 0.0 and near.limit(Command(1.5)).vx == 0.0


def beside(guard, *walls, looked=True):
    """Let the map hold walls along the way north, this far to the right (left when negative) of a drone at the origin."""
    m = guard.map
    m._move(np.zeros(2))
    if looked:
        m.score[:] = -1.0
    for side in walls:
        for north in np.arange(-3.0, 3.1, 0.2):
            row, col = m._cells(np.array([north, side]))
            m.score[row, col], m.seen_at[row, col] = m.MOST, 0.0


def test_it_moves_away_from_a_wall_beside_it_over_free_ground_only():
    for side, way in ((0.9, -1.0), (-0.9, 1.0)):
        guard = guard_with(lambda: answer(3.5))
        beside(guard, side)
        guard.update(0.1, Attitude(), 3.5, np.zeros(2), 0.0)
        got = guard.limit(Command(0.4, 0.0, 0.1, 0.2))
        assert np.sign(got.vy) == way and 0.1 < abs(got.vy) <= guard.cfg.side_speed and guard.pushing
        assert (got.vx, got.vz, got.yaw_rate) == (0.4, 0.1, 0.2)
        assert guard.limit(Command()).is_zero                       # told to stay put, it stays put
    unseen = guard_with(lambda: answer(3.5))
    beside(unseen, 0.9, looked=False)
    unseen.update(0.1, Attitude(), 3.5, np.zeros(2), 0.0)
    assert unseen.limit(Command(0.4)).vy == 0.0


def test_between_two_walls_it_goes_to_the_middle_and_far_from_any_it_does_nothing():
    guard = guard_with(lambda: answer(3.5))
    beside(guard, 1.0, -1.8)
    guard.update(0.1, Attitude(), 3.5, np.zeros(2), 0.0)
    assert guard.limit(Command(0.4)).vy == pytest.approx(-0.4, abs=0.25)
    for walls in ((1.3, -1.3), (2.6,)):
        guard = guard_with(lambda: answer(3.5))
        beside(guard, *walls)
        guard.update(0.1, Attitude(), 3.5, np.zeros(2), 0.0)
        assert abs(guard.limit(Command(0.4)).vy) < 0.15
    off = guard_with(lambda: answer(3.5), side_speed=0.0)
    beside(off, 0.9)
    off.update(0.1, Attitude(), 3.5, np.zeros(2), 0.0)
    assert off.limit(Command(0.4)).vy == 0.0


def test_a_nose_that_tips_up_does_not_make_far_things_look_near():
    """The network's answer hardly changes with the lean, so its scale does: about 1.8 per radian (measured)."""
    sight = Sight(ObstacleConfig(**TRUE), INTR, 640, 480, TILT)
    sight.look(answer(3.5), Attitude(), 3.5)
    level = sight.scale
    up = Attitude(pitch=0.2)
    sight.scale, high = level, answer(3.5, 9.0, up)
    with_tilt = ahead(sight.look(high * math.exp(0.7 * 0.2), up, 3.5))
    assert with_tilt == pytest.approx(9.0, rel=0.2)


def test_not_measured_is_not_free():
    guard = guard_with(lambda: answer(3.5))
    assert guard.limit(Command(1.5)).vx == guard.cfg.blind_speed            # nothing has been measured yet
    fly(guard, 1.0)
    assert guard.limit(Command(1.5)).vx == 1.5
    guard.net.say = lambda: np.full((ROWS, COLS), np.nan)
    fly(guard, 2.0, t0=1.0)
    assert guard.room.room_ahead_m is None and guard.limit(Command(1.5)).vx == 0.0


def test_it_does_not_creep_into_a_wall_it_has_faced_from_the_start():
    guard = guard_with(lambda: answer(3.5, 2.0))
    fly(guard, 1.0)
    assert guard.limit(Command(1.5)).vx == 0.0


def test_a_chip_that_fails_slows_the_drone_and_does_not_end_the_flight():
    def fail():
        raise ChipError("no")
    guard = guard_with(fail)
    fly(guard, 1.0)
    assert guard.failed > 1 and guard.limit(Command(1.5)).vx == guard.cfg.blind_speed


def test_it_backs_only_so_far_into_what_it_has_not_seen():
    guard = guard_with(lambda: answer(3.5), back_blind_m=1.5)
    fly(guard, 1.0)
    north = 0.0
    for i in range(300):
        vx = guard.limit(Command(-1.5)).vx
        north += vx / 30 + 0.01 * (-1) ** i                                 # never quite still
        fly(guard, 1 / 30, t0=1.0 + i / 30, place=(north, 0.0))
    assert -2.2 < north < -1.2


def test_it_backs_freely_along_the_way_it_came():
    guard = guard_with(lambda: answer(3.5), back_blind_m=1.5)
    for i in range(150):
        fly(guard, 1 / 30, t0=i / 30, place=(0.05 * i, 0.0))
    assert guard.room.room_behind_m > 6.0


def test_the_room_says_when_it_was_measured_and_stays_unknown_behind():
    guard = guard_with(lambda: answer(3.5, 6.0), back_blind_m=0.0)
    fly(guard, 1.0)
    assert 0.6 < guard.room.t < 1.0 and guard.room.room_behind_m is None
    assert Room() == Room(None, None, -1e9)


def follow_towards_a_wall(monkeypatch, enabled, act=True, config="pi5_backyard_follow_medium.yaml"):
    """The whole loop: somebody walks away past a wall 9 m ahead, which the (pretended) network sees."""
    cfg = sim_config(load_config(CONFIG / config))
    cfg.follow.planner.late_ms = 1e9                    # a slow test machine must not switch the planner off
    cfg.obstacles.enabled, cfg.obstacles.act = enabled, act
    cfg.obstacles.squash_gain = cfg.obstacles.squash_power = 1.0
    world = World(cfg, SimConfig(path="jog", gust=0.0))
    nets = []

    def see():
        return answer(-world.pos[2], max(1.0 - world.pos[0], 0.3), world.attitude)
    monkeypatch.setattr(app, "make_depth", lambda *a: nets.append(Net(see)) or nets[0])
    seen = []
    app.run(cfg, display=False, max_frames=480, source=SimCamera(world), vehicle=SimVehicle(world),
            on_frame=lambda s, d, track, cmd: seen.append(cmd.vx))
    return world.pos[0], nets, seen


def test_the_loop_stops_at_a_wall_and_without_the_setting_it_does_not(monkeypatch):
    north, nets, _ = follow_towards_a_wall(monkeypatch, True)
    assert -4.0 < north < -0.8 and nets[0].closed and nets[0].started > 40
    north, nets, off = follow_towards_a_wall(monkeypatch, False)
    assert north > 0.2 and not nets
    north, nets, watching = follow_towards_a_wall(monkeypatch, True, act=False)
    assert watching == off and nets[0].started > 40


def test_the_planner_hears_of_the_room_only_when_it_acts_and_watching_changes_no_command(monkeypatch):
    heard = []
    step = app.FollowController.step

    def listen(self, *a, **k):
        heard.append(a[10] if len(a) > 10 else k.get("room"))
        return step(self, *a, **k)
    monkeypatch.setattr(app.FollowController, "step", listen)
    plan = "pi5_backyard_plan_medium.yaml"
    _, _, off = follow_towards_a_wall(monkeypatch, False, config=plan)
    _, nets, watching = follow_towards_a_wall(monkeypatch, True, act=False, config=plan)
    assert watching == off and nets[0].started > 40 and set(heard) == {None}
    north, _, _ = follow_towards_a_wall(monkeypatch, True, config=plan)
    assert north < -0.8 and sum(r is not None and r.room_ahead_m is not None for r in heard) > 300


def test_an_old_look_is_not_handed_to_the_planner():
    guard = guard_with(lambda: answer(3.5, 9.0))
    fly(guard, 2.0)
    assert guard.fresh_room(guard.t_look + 0.5) is guard.room and guard.fresh_room(guard.t_look + 1.0) is None


class FakeNetwork:
    input_shape = (256, 320, 3)

    def begin(self, image, done):
        assert image.shape == self.input_shape and image.dtype == np.uint8
        self.done = done


def test_the_chips_answer_is_picked_up_once_without_waiting():
    chip = FakeNetwork()
    net = HailoDepth("", network=chip)
    assert net.ready() is None
    net.start(np.zeros((480, 640, 3), np.uint8))
    assert net.ready() is None
    logits = np.zeros((256, 320, 1), np.float32)
    logits[:128] = -100.0
    chip.done({"out": logits}, None)
    out = net.ready()
    assert out.shape == (ROWS, COLS) and out[0, 0] == pytest.approx(0.009) and out[-1, 0] == pytest.approx(5.009)
    assert net.ready() is None


def test_an_answer_that_fails_or_never_comes_is_an_error_and_a_late_one_is_ignored(monkeypatch):
    chip = FakeNetwork()
    net = HailoDepth("", network=chip)
    net.start(np.zeros((480, 640, 3), np.uint8))
    chip.done({}, RuntimeError("bad"))
    with pytest.raises(ChipError):
        net.ready()
    net.start(np.zeros((480, 640, 3), np.uint8))
    late = chip.done
    now = time.monotonic()
    monkeypatch.setattr("followdrone.hailo.time", types.SimpleNamespace(monotonic=lambda: now + 5.0))
    with pytest.raises(ChipError):
        net.ready()
    late({"out": np.zeros((256, 320, 1), np.float32)}, None)
    assert net.ready() is None


def test_the_settings_files():
    plain = load_config(CONFIG / "pi5_backyard_follow_medium.yaml")
    acts = load_config(CONFIG / "pi5_backyard_follow_obstacles.yaml")
    watch = load_config(CONFIG / "pi5_backyard_follow_watch.yaml")
    assert not plain.obstacles.enabled and acts.obstacles.enabled and acts.obstacles.act
    assert watch.obstacles.enabled and not watch.obstacles.act
    assert plain.follow == acts.follow == watch.follow and plain.behaviour == acts.behaviour


def check_depth():
    spec = importlib.util.spec_from_file_location("check_depth", CONFIG.parent / "scripts" / "check_depth.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def tape(tmp_path, readings, say):
    """Run the questions of scripts/check_depth.py --tape with these readings, one for each distance."""
    script = check_depth()
    each = iter([r for r in readings for _ in range(script.STALE + script.LOOKS)])
    picture, lines = np.zeros((480, 640, 3), np.uint8), iter(say)

    def look():
        r = next(each)
        return None if r is None else (np.array([0.0, 0.5]), np.array([r, 1.0])), picture, np.zeros((ROWS, COLS))
    cfg = load_config(CONFIG / "pi5_backyard_follow_obstacles.yaml")
    return script.tape_check(look, cfg, 1.5, tmp_path / "tape", ask=lambda _: next(lines))


def test_the_tape_check_passes_only_when_near_things_do_not_read_too_far(tmp_path, capsys):
    assert tape(tmp_path, [5.0, 5.5, 3.1], ["wall", "8", "wall", "5", "wall", "3,0", ""])
    rows = (tmp_path / "tape" / "tape.csv").read_text().splitlines()
    assert len(rows) == 4 and rows[1].endswith(",") and rows[3].endswith("pass") and (tmp_path / "tape" / "03.npy").exists()
    assert not tape(tmp_path, [5.5, 4.5], ["tree", "5", "tree", "3", ""])
    assert "50 % too far" in capsys.readouterr().out
    assert not tape(tmp_path, [math.inf], ["car", "3", ""])              # not seen at all is the worst


def test_a_tape_check_with_nothing_near_or_nothing_measured_is_no_pass(tmp_path):
    assert not tape(tmp_path, [8.0], ["wall", "8", ""])
    assert not tape(tmp_path, [None], ["wall", "3", ""])
    assert not tape(tmp_path, [], ["wall", "about three", ""])


def test_the_suggested_setting_would_have_put_the_reading_right():
    gain = check_depth().better_gain(1.97, 0.4, [(3.0, 4.5)])
    assert 1.5 * (1.97 / gain) ** (1 / 0.4) == pytest.approx(1.0)


def test_a_height_that_has_drifted_is_corrected_by_the_camera_but_never_raised():
    guard = guard_with(lambda: answer(3.5, 9.0))
    assert guard._true_height(0.0, 5.2, None) == 5.2
    assert guard._true_height(0.1, 5.2, 1.7) == pytest.approx(3.5)
    assert guard._true_height(60.0, 5.2, None) == pytest.approx(3.5)            # nobody in view: the drift has not gone
    for i in range(90):                                                         # hidden legs for 3 s hardly undo it
        low = guard._true_height(60.0 + i / 30, 5.2, 0.0)
    assert 3.5 < low < 3.8
    assert guard._true_height(63.0, 2.5, 2.4) == 1.2 and guard._true_height(63.1, None, 1.0) is None
    assert guard_with(lambda: None)._true_height(0.0, 2.5, -1.0) == 2.5


def test_a_wall_is_measured_by_the_corrected_height():
    near = []
    for high in (None, 1.7):
        guard = guard_with(lambda: answer(3.5, 7.0, squash=(1.97, 0.4)))
        for i in range(60):
            guard.start(None)
            guard.update(i / 30, Attitude(), 5.2, np.zeros(2), 0.0, reads_high_m=high)
        near.append(guard.room.room_ahead_m)
    assert near[1] < 0.8 * near[0]
