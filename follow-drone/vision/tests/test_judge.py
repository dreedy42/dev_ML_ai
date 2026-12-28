"""The VLM judge: settles look-alike ties in the background, never holds up the loop, and never
acts on an answer that is too old or names somebody who has gone.

The real VLM runs on the AI HAT+ 2. Here `generate` is a stand-in that answers with a number.
"""
import pathlib
import threading

import numpy as np
import pytest

from followdrone.appearance import HsvHistogram
from followdrone.config import HailoConfig, SelectorConfig, TrackerConfig, load_config
from followdrone.judge import PROMPT, AsyncJudge, _Now, compose, make_judge, parse_answer
from followdrone.selector import TargetSelector
from followdrone.tracker import MultiTracker, Track

from test_tracking import RED, person, scene


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def track(id, cx, cy=260, w=60, h=150, coasting=False):
    return Track(cx, cy, 0, 0, w, h, None, coasting, 1.0, id=id)


def locked_judge(generate, clock=None, **kw):
    """A judge that has already seen the target clearly."""
    j = AsyncJudge(generate, clock=clock or Clock(), executor=kw.pop("executor", _Now()), **kw)
    j.observe(scene([(320, RED)]), track(1, 320), "locked", 0.0)
    return j


def test_parse_answer_reads_the_panel_number():
    assert parse_answer("2", 3) == 1
    assert parse_answer(" Panel 1.", 2) == 0
    assert parse_answer("0", 3) is None              # not sure
    assert parse_answer("3", 2) is None              # there is no panel 3
    assert parse_answer("I cannot tell", 2) is None


def test_compose_makes_four_labelled_panels():
    ref = np.full((150, 60, 3), (40, 40, 200), np.uint8)
    pic = compose(ref, [ref, ref])
    assert pic.shape == (336, 336, 3)
    assert (pic[200:300, 200:300] == 114).all()     # panel 3 is empty grey
    assert pic[10, 10].tolist() != [114, 114, 114]  # a label in the corner


def test_first_call_asks_in_the_background_and_answers_later():
    prompts = []

    def generate(image, prompt):
        prompts.append((image.shape, prompt))
        return "2"

    clock = Clock()
    j = locked_judge(generate, clock)
    frame = scene([(150, RED), (500, RED)])
    cands = [track(7, 150), track(8, 500)]
    assert j(frame, cands, None) is None             # never waits: asks and returns at once
    assert prompts == [((336, 336, 3), PROMPT)]
    clock.t = 0.5
    assert j(frame, cands, None) == 8                # panel 2 is the second candidate
    assert (j.asked, j.used) == (1, 1)


def test_the_loop_is_never_held_up_while_the_model_thinks():
    release = threading.Event()

    def slow(image, prompt):
        release.wait(5)
        return "1"

    j = locked_judge(slow, executor=None)            # a real background thread
    frame = scene([(150, RED), (500, RED)])
    cands = [track(7, 150), track(8, 500)]
    for _ in range(30):
        assert j(frame, cands, None) is None         # returns at once every frame
    assert j.asked == 1                              # and asks only once meanwhile
    release.set()
    j.executor.shutdown(wait=True)
    assert j(frame, cands, None) == 7
    j.close()


def test_an_old_answer_is_thrown_away():
    clock = Clock()
    j = locked_judge(lambda im, p: "1", clock, max_age_s=3.0)
    frame = scene([(150, RED), (500, RED)])
    cands = [track(7, 150), track(8, 500)]
    j(frame, cands, None)
    clock.t = 5.0
    assert j(frame, cands, None) is None
    assert j.discarded == 1


def test_an_answer_naming_somebody_who_has_gone_is_thrown_away():
    clock = Clock()
    j = locked_judge(lambda im, p: "1", clock)
    frame = scene([(150, RED), (500, RED)])
    j(frame, [track(7, 150), track(8, 500)], None)
    clock.t = 0.5
    assert j(frame, [track(8, 500), track(9, 300)], None) is None    # track 7 has gone
    assert j.discarded == 1


def test_asks_no_more_often_than_min_interval():
    clock = Clock()
    j = locked_judge(lambda im, p: "0", clock, min_interval_s=1.0)   # model never sure
    frame = scene([(150, RED), (500, RED)])
    cands = [track(7, 150), track(8, 500)]
    for i in range(60):                                              # 2 s of frames
        clock.t = i / 30.0
        assert j(frame, cands, None) is None
    assert j.asked == 2


def test_never_asks_without_a_clear_picture_of_the_target():
    j = AsyncJudge(lambda im, p: "1", clock=Clock(), executor=_Now())
    j.observe(scene([(320, RED)]), track(1, 320, coasting=True), "coasting", 0.0)
    assert j(scene([(150, RED), (500, RED)]), [track(7, 150), track(8, 500)], None) is None
    assert j.asked == 0 and j.reference is None


def test_a_model_that_crashes_does_not_take_the_loop_down():
    def broken(image, prompt):
        raise RuntimeError("chip busy")

    clock = Clock()
    j = locked_judge(broken, clock)
    frame = scene([(150, RED), (500, RED)])
    cands = [track(7, 150), track(8, 500)]
    j(frame, cands, None)
    clock.t = 0.5
    assert j(frame, cands, None) is None and j.failed == 1


def test_reset_forgets_the_target():
    j = locked_judge(lambda im, p: "1")
    j.reset()
    assert j.reference is None


def test_selector_with_the_judge_settles_a_look_alike_tie():
    """Two identical people appear after the target was lost. Colour alone cannot tell them
    apart, so the selector asks the judge; once the answer arrives it locks on to panel 1."""
    clock = Clock()
    j = AsyncJudge(lambda im, p: "1", clock=clock, executor=_Now(), min_interval_s=0.5)
    sel = TargetSelector(SelectorConfig(lock_after_s=0.1), HsvHistogram(), resolve=j)
    mt = MultiTracker(TrackerConfig(max_coast_s=0.3))
    frames = [[(320, RED)]] * 30 + [[]] * 20 + [[(150, RED), (500, RED)]] * 30
    result = []
    for i, people in enumerate(frames):
        t = clock.t = i / 30.0
        frame = scene(people)
        target = sel.update(mt.update([person(cx) for cx, _c in people], t), frame, t)
        j.observe(frame, target, sel.status, t)
        result.append((target, sel.status))
    assert j.asked >= 1 and j.used == 1
    final, status = result[-1]
    assert status == "locked" and final is not None
    assert final.cx in (pytest.approx(150, abs=10), pytest.approx(500, abs=10))


def test_make_judge_from_the_settings():
    assert make_judge("none") is None
    with pytest.raises(ValueError, match="hailo.vlm_model"):
        make_judge("vlm", HailoConfig())
    j = make_judge("vlm", HailoConfig(vlm_max_age_s=2.0), generate=lambda im, p: "1")
    assert j.max_age_s == 2.0
    j.close()


def test_the_shipped_hailo_config_loads():
    cfg = load_config(pathlib.Path(__file__).resolve().parents[1] / "config" / "pi5_hailo.yaml")
    assert cfg.detector.type == "hailo_yolo" and cfg.selector.appearance == "clip"
    assert cfg.selector.judge == "none" and cfg.camera.source == "picamera2"
    assert cfg.mavlink.live is False                 # still never sends without --live


def test_the_whole_loop_runs_with_clip_and_the_judge_switched_on(tmp_path, monkeypatch):
    """End to end on the synthetic scene, with stand-ins for CLIP and the VLM."""
    import followdrone.app as app
    from followdrone.appearance import make_appearance
    from followdrone.config import Config

    judges = []

    def fake_judge(name, hailo):
        j = AsyncJudge(lambda im, p: "1", executor=_Now())
        judges.append(j)
        return j

    monkeypatch.setattr(app, "make_judge", fake_judge)
    monkeypatch.setattr(app, "make_appearance",
                        lambda name, hailo: make_appearance("clip", hailo,
                                                            encode=lambda c: c.reshape(-1, 3).mean(0) - 128.0))
    cfg = Config()
    cfg.camera.source = "synthetic"
    cfg.selector.appearance, cfg.selector.judge = "clip", "vlm"
    cfg.log.dir = str(tmp_path)
    stats = app.run(cfg, display=False, max_frames=90)
    assert stats.frames == 90 and stats.tracked > 45
    assert judges and judges[0].reference is not None      # it kept a picture of the target
