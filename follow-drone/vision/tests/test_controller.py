"""Sign conventions and limits of the follow controller. A wrong sign here flies the drone away."""
from followdrone.config import FollowConfig, PidConfig
from followdrone.controller import FollowController, Pid
from followdrone.tracker import Track

W, H = 640, 480


def track(cx=W / 2, cy=H / 2, range_m=3.0, h=100.0, coasting=False):
    return Track(cx, cy, 0.0, 0.0, 100.0, h, range_m, coasting, 1.0)


def test_centred_target_at_range_gives_no_command():
    assert FollowController(FollowConfig()).step(track(), W, H, 0.05).is_zero


def test_target_to_the_right_yaws_clockwise():
    cmd = FollowController(FollowConfig()).step(track(cx=W * 0.8), W, H, 0.05)
    assert cmd.yaw_rate > 0
    assert FollowController(FollowConfig()).step(track(cx=W * 0.2), W, H, 0.05).yaw_rate < 0


def test_target_low_in_frame_descends():
    assert FollowController(FollowConfig()).step(track(cy=H * 0.9), W, H, 0.05).vz > 0     # z is down
    assert FollowController(FollowConfig()).step(track(cy=H * 0.1), W, H, 0.05).vz < 0


def test_target_too_far_moves_forward_too_close_backs_off():
    assert FollowController(FollowConfig()).step(track(range_m=6.0), W, H, 0.05).vx > 0
    assert FollowController(FollowConfig()).step(track(range_m=1.0), W, H, 0.05).vx < 0


def test_without_range_a_small_target_means_move_forward():
    c = FollowController(FollowConfig())
    assert c.step(track(range_m=None, h=0.1 * H), W, H, 0.05).vx > 0
    assert FollowController(FollowConfig()).step(track(range_m=None, h=0.8 * H), W, H, 0.05).vx < 0


def test_lost_target_stops():
    c = FollowController(FollowConfig())
    c.step(track(cx=W, range_m=10.0), W, H, 0.05)
    assert c.step(None, W, H, 0.05).is_zero


def test_coasting_only_turns():
    cmd = FollowController(FollowConfig()).step(track(cx=W * 0.9, range_m=10.0, coasting=True), W, H, 0.05)
    assert cmd.vx == 0 and cmd.vz == 0 and cmd.yaw_rate > 0


def test_outputs_respect_limits():
    cfg = FollowConfig()
    c = FollowController(cfg)
    for _ in range(200):
        cmd = c.step(track(cx=W, cy=H, range_m=100.0), W, H, 0.05)
    assert abs(cmd.yaw_rate) <= cfg.yaw.limit
    assert abs(cmd.vz) <= cfg.climb.limit
    assert abs(cmd.vx) <= cfg.forward.limit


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
