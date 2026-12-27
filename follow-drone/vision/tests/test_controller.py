"""Sign conventions, limits and the fixes to the PID. A wrong sign here flies the drone away."""
import math

import numpy as np
import pytest

from followdrone.camera import Intrinsics
from followdrone.config import CameraConfig, FollowConfig, PidConfig
from followdrone.controller import FollowController, Pid, TargetMotion
from followdrone.geometry import Attitude, project
from followdrone.tracker import Track

W, H = 640, 480
RANGE = FollowConfig().target_range_m


def track(cx=W / 2, cy=H / 2, range_m=RANGE, h=100.0, coasting=False, since=0.0):
    return Track(cx, cy, 0.0, 0.0, 100.0, h, range_m, coasting, 1.0, since_seen_s=since)


def step(cfg=None, **kw):
    return FollowController(cfg or FollowConfig()).step(track(**kw), W, H, 0.05)


def test_centred_target_at_range_gives_no_command():
    assert step().is_zero


def test_target_to_the_right_yaws_clockwise():
    assert step(cx=W * 0.8).yaw_rate > 0
    assert step(cx=W * 0.2).yaw_rate < 0


def test_target_low_in_frame_descends():
    assert step(cy=H * 0.9).vz > 0       # z is down
    assert step(cy=H * 0.1).vz < 0


def test_target_too_far_moves_forward_too_close_backs_off():
    assert step(range_m=RANGE + 3).vx > 0
    assert step(range_m=RANGE - 3).vx < 0


def test_without_range_a_small_target_means_move_forward():
    assert step(range_m=None, h=0.1 * H).vx > 0
    assert step(range_m=None, h=0.8 * H).vx < 0


def test_never_closes_in_inside_the_minimum_range():
    cfg = FollowConfig(min_range_m=4.0)
    c = FollowController(cfg)
    # even if the forward loop wanted to go forward (it cannot here), nothing positive goes out
    assert c.step(track(range_m=3.0), W, H, 0.05).vx <= 0


def test_lost_target_stops():
    c = FollowController(FollowConfig())
    c.step(track(cx=W, range_m=20.0), W, H, 0.05)
    assert c.step(None, W, H, 0.05).is_zero


def test_coasting_turns_and_fades_the_forward_speed_without_braking_hard():
    cfg = FollowConfig(coast_fade_s=0.6)
    c = FollowController(cfg)
    for _ in range(40):
        moving = c.step(track(range_m=RANGE + 6), W, H, 0.05)
    assert moving.vx > 0.5
    first = c.step(track(cx=W * 0.9, range_m=RANGE + 6, coasting=True, since=0.1), W, H, 0.05)
    later = c.step(track(cx=W * 0.9, range_m=RANGE + 6, coasting=True, since=0.5), W, H, 0.05)
    done = c.step(track(cx=W * 0.9, range_m=RANGE + 6, coasting=True, since=0.7), W, H, 0.05)
    assert first.vz == 0 and first.yaw_rate > 0
    assert moving.vx > first.vx > later.vx > 0 and done.vx == 0


def test_outputs_respect_limits():
    cfg = FollowConfig()
    c = FollowController(cfg)
    for _ in range(200):
        cmd = c.step(track(cx=W, cy=H, range_m=100.0), W, H, 0.05)
    assert abs(cmd.yaw_rate) <= cfg.yaw.limit
    assert abs(cmd.vz) <= cfg.climb.limit
    assert abs(cmd.vx) <= cfg.forward.limit


def test_forward_speed_is_rate_limited():
    cfg = FollowConfig()
    c = FollowController(cfg)
    first = c.step(track(range_m=100.0), W, H, 0.05)
    assert first.vx == pytest.approx(cfg.forward.slew * 0.05)       # one step of acceleration, not the limit


def test_forward_is_held_back_while_the_target_is_off_to_the_side():
    cfg = FollowConfig()
    cfg.forward.slew = 0.0
    straight = step(cfg, range_m=RANGE + 5)
    sideways = step(cfg, cx=W * 0.98, range_m=RANGE + 5)
    assert 0 < sideways.vx < straight.vx


def test_pid_integral_does_not_wind_up_while_saturated():
    pid = Pid(PidConfig(kp=1.0, ki=1.0, limit=0.5))
    for _ in range(1000):
        pid.step(10.0, 0.05)                 # saturated the whole time
    assert pid.integral == 0.0
    assert pid.step(-0.1, 0.05) < 0          # reverses at once when the error reverses


def test_pid_deadband():
    pid = Pid(PidConfig(kp=2.0, deadband=0.1))
    assert pid.step(0.05, 0.05) == 0.0
    assert pid.step(0.5, 0.05) != 0.0


def test_pid_output_has_no_jump_at_the_edge_of_the_dead_zone():
    """Known problem 1 in the old code: the output flickered as the error crossed the dead zone."""
    pid = Pid(PidConfig(kp=1.0, kd=0.2, deadband=0.1, d_filter_s=0.1))
    outs = [pid.step(e, 0.02) for e in np.linspace(0.0, 0.2, 51)]   # error ramps slowly through 0.1
    jumps = np.abs(np.diff(outs))
    assert jumps.max() < 0.02


def test_derivative_ignores_frame_to_frame_noise():
    rng = np.random.default_rng(0)
    pid = Pid(PidConfig(kp=0.0, kd=1.0, limit=100.0, d_filter_s=0.2))
    noisy = [pid.step(0.5 + rng.normal(0, 0.02), 1 / 30) for _ in range(300)]
    raw = Pid(PidConfig(kp=0.0, kd=1.0, limit=100.0, d_filter_s=0.0))
    rng = np.random.default_rng(0)
    unfiltered = [raw.step(0.5 + rng.normal(0, 0.02), 1 / 30) for _ in range(300)]
    assert np.std(noisy[30:]) < 0.25 * np.std(unfiltered[30:])


def test_slew_limits_the_change_per_second():
    pid = Pid(PidConfig(kp=10.0, limit=5.0, slew=2.0))
    outs = [pid.step(1.0, 0.1) for _ in range(5)]
    assert np.allclose(np.diff([0.0] + outs), 0.2)


def test_the_drones_own_lean_does_not_look_like_the_target_moving():
    """The target stays still in the world while the drone pitches and rolls: the commands do not change."""
    cam = CameraConfig(tilt_down_deg=15.0)
    intr = Intrinsics.from_config(cam)
    target = np.array([10.0, 1.5, 2.0])                 # level frame: ahead, right, below
    cmds = []
    for att in (Attitude(), Attitude(pitch=math.radians(-15)), Attitude(roll=math.radians(12), pitch=math.radians(8))):
        u, v = project(target, intr, cam.tilt_down_deg, att)
        c = FollowController(FollowConfig(), cam)
        cmds.append(c.step(Track(u, v, 0, 0, 40, 40, None, False, 1.0), W, H, 0.05, att, intr))
    yaws = [c.yaw_rate for c in cmds]
    climbs = [c.vz for c in cmds]
    assert max(yaws) - min(yaws) < 1e-6 and max(climbs) - min(climbs) < 1e-6
    assert yaws[0] > 0                                   # it is to the right


def test_target_motion_estimates_a_walking_targets_velocity():
    rng = np.random.default_rng(1)
    tm = TargetMotion()
    drone = np.array([0.0, 0.0])
    v_drone = np.array([1.0, 0.0])
    for i in range(150):
        t = i / 30.0
        target = np.array([8.0 + 1.4 * t, 0.5 * t])      # walking north-north-east
        drone = drone + v_drone / 30.0
        rel = target - drone + rng.normal(0, 0.3, 2)     # 30 cm of noise per frame
        v = tm.update(rel, v_drone, 1 / 30.0, 0.3)
    assert v == pytest.approx([1.4, 0.5], abs=0.3)
