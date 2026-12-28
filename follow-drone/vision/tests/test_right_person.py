"""Following the right person when others are about, and never a stranger instead."""
import numpy as np
import pytest

from followdrone.appearance import EveryNthFrame, HsvHistogram
from followdrone.config import SelectorConfig, TrackerConfig
from followdrone.judge import AsyncJudge, _Now, parse_answer
from followdrone.selector import TargetSelector
from followdrone.tracker import MultiTracker, Track

from test_tracking import BLUE, GREEN, RED, person, scene


def tk(i, cx, cy=260, coasting=False, age=1.0):
    return Track(cx, cy, 0, 0, 60, 150, None, coasting, age, i, 10, True)


def step(sel, t, *who):
    """who: (id, cx, colour) seen, or (id, cx, None) coasting. Returns the followed id."""
    got = sel.update([tk(i, cx, coasting=c is None) for i, cx, c in who],
                     scene([(cx, c) for _i, cx, c in who if c is not None]), t)
    return got.id if got else None


def new(every=1, **k):
    app = HsvHistogram()
    return TargetSelector(SelectorConfig(**k), EveryNthFrame(app, every) if every > 1 else app)


def test_a_missed_detection_at_the_lock_does_not_pick_the_bystander():
    sel = new()
    assert step(sel, 0.0, (1, 320, None), (2, 600, GREEN)) is None
    assert step(sel, 0.03, (1, 320, RED), (2, 600, GREEN)) == 1


def test_a_target_too_new_to_lock_is_waited_for():
    sel = new()
    f = scene([(320, RED), (600, GREEN)])
    assert sel.update([tk(1, 320, age=0.2), tk(2, 600)], f, 0.0) is None
    assert sel.update([tk(1, 320, age=0.31), tk(2, 600)], f, 0.11).id == 1


def test_a_target_covered_for_a_while_is_taken_back_and_the_bystander_never():
    sel, out = new(), []
    for i in range(150):
        out.append(step(sel, i / 30, (1, 320, GREEN if 30 <= i < 65 else RED), (2, 500, RED)))
    assert 2 not in out and None in out and out[-1] == 1 and out[80] == 1


def test_after_a_swap_the_target_is_found_on_the_other_track():
    sel, out = new(), []
    for i in range(30):
        step(sel, i / 30, (1, 320, RED), (2, 480, BLUE))
    step(sel, 1.0, (1, 320, RED), (2, 340, BLUE))                    # they cross and the tracks swap
    for i in range(31, 70):
        out.append(step(sel, i / 30, (1, 320, BLUE), (2, 480, RED)))
    assert out[-1] == 2


def test_a_target_given_a_new_number_while_in_doubt_is_not_ruled_out():
    sel, out = new(), []
    for i in range(30):
        step(sel, i / 30, (1, 320, RED))
    for i in range(30, 70):                                          # track 1 slid on to BLUE; RED is track 3 now
        out.append(step(sel, i / 30, (1, 320, BLUE), (3, 480, RED)))
    assert out[-1] == 3


@pytest.mark.parametrize("last", [(2, 340, RED), (2, 500, None)])     # crosses it, or is missed, as it vanishes
def test_seen_apart_once_is_never_the_target(last):
    sel, out = new(), []
    for i in range(30):
        step(sel, i / 30, (1, 320, RED), (2, 500, RED))
    step(sel, 1.0, (1, 320, RED), last)
    for i in range(31, 100):
        out.append(step(sel, i / 30, (2, last[1], RED)))
    assert set(out) == {None}


def test_lost_before_it_was_seen_clearly():
    sel, out = new(reacquire_s=2.0), []
    for i in range(30):
        assert step(sel, i / 30, (1, 320, RED), (2, 365, BLUE)) == 1
    for i in range(30, 110):
        out.append(step(sel, i / 30, (2, 365, BLUE)))
    assert set(out) == {None} and sel.status == "gave up"


@pytest.mark.parametrize("every", [1, 3])
def test_two_odd_views_around_a_gap_do_not_drop_it(every):
    sel, i = new(every), 0

    def go(n, colour):
        nonlocal i
        r = []
        for _ in range(n):
            r.append(step(sel, i / 30, (1, 320, colour)))
            i += 1
        return r

    go(30, RED)
    assert set(go(every, GREEN) + go(21, None) + go(every, GREEN) + go(9, RED)) == {1}
    out = go(36, GREEN)
    assert out[15] == 1 and out[-1] is None                          # really somebody else: still dropped


def judge_run(reply, frames, sel=None):
    """frames of [(id, cx, colour)]. The judge is fed as app.run does."""
    j = AsyncJudge(reply, executor=_Now(), min_interval_s=0.0, clock=lambda: 0.0)
    sel = TargetSelector(SelectorConfig(), HsvHistogram(), resolve=j)
    out = []
    for i, who in enumerate(frames):
        f = scene([(cx, c) for _i, cx, c in who if c is not None])
        got = sel.update([tk(n, cx, coasting=c is None) for n, cx, c in who], f, i / 30)
        if sel.clear_view:
            j.observe(f, got, sel.status, i / 30)
        out.append(got.id if got else None)
    return j, out


def is_red(img):
    c = img[img.shape[0] // 3, img.shape[1] // 2].astype(int)
    return c[2] > c[0] + 50


@pytest.mark.parametrize("bad", [[(1, 320, BLUE)], [(1, 320, RED), (2, 330, BLUE)]])   # slid on, or somebody in front
def test_the_reference_is_never_somebody_else(bad):
    j, out = judge_run(lambda im, p: "0", [[(1, 320, RED)]] * 30 + [bad] * 20)
    assert out[-1] == 1 and is_red(j.reference)


def test_the_judge_only_sees_and_picks_real_ties():
    for answer in "123":
        j, out = judge_run(lambda im, p: answer,
                           [[(1, 320, RED)]] * 30 + [[]] * 5 + [[(7, 100, RED), (8, 300, RED), (9, 500, BLUE)]] * 20)
        assert 9 not in out and j._job_ids in ([], [8, 7])


def test_only_a_plain_number_is_an_answer():
    for no in ("None of the 3 panels", "None of the 2 people match", "1 or 2, not sure", "-1", "0", "", "2 people"):
        assert parse_answer(no, 3) is None, no
    for yes in ("2", " Panel 2.", "Answer: 2", "The answer is 2.", "**2**", '"2"'):
        assert parse_answer(yes, 3) == 1, yes
