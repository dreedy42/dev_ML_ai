"""The whole loop, closed: a simulated person walks, the real code follows them."""
import pytest

from followdrone.sim import SimConfig, person_path, sim_config, simulate


def test_person_paths_are_continuous():
    for kind in ("walk", "zigzag", "jog", "stop_go", "still"):
        last = person_path(kind, 0.0)
        for i in range(1, 700):
            here = person_path(kind, i * 0.1)
            assert abs(here[0] - last[0]) < 0.5 and abs(here[1] - last[1]) < 0.5   # never jumps
            last = here


@pytest.mark.slow
def test_follows_a_walking_person_at_the_right_distance():
    cfg = sim_config()
    rep = simulate(cfg, SimConfig(duration_s=30.0, path="zigzag"))
    assert rep.in_view_pct > 95
    assert rep.following_pct > 95
    assert rep.distance_median_err_m < 1.5
    assert rep.closest_m > cfg.follow.min_range_m
    assert rep.bearing_p95_deg < 10
    assert rep.lowest_alt_m > cfg.behaviour.min_alt_m - 0.5
