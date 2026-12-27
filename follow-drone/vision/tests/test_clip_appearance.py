"""CLIP as the appearance model: recognising the target again, checked on every Nth frame only.

The real CLIP encoder runs on the AI HAT+ 2. Here a stand-in turns a crop into a vector from
its average colour, which behaves the same way for these scenes: the same person gives the
same direction, a different person a different one.
"""
import numpy as np
import pytest

from followdrone.appearance import CallableEmbedding, EveryNthFrame, make_appearance
from followdrone.config import HailoConfig, SelectorConfig, TrackerConfig
from followdrone.selector import TargetSelector
from followdrone.tracker import MultiTracker

from test_tracking import BLUE, RED, run_scene, scene

CLIP_SELECTOR = dict(lock_after_s=0.1, reacquire_s=5.0, min_similarity=0.90, margin=0.02, audit_slack=0.03)


def fake_clip(crop_bgr):
    """Stand-in for CLIP: a vector from the crop's average colour, away from mid grey."""
    return crop_bgr.reshape(-1, 3).mean(axis=0) - 128.0


def clip_appearance(every_n=1):
    return make_appearance("clip", HailoConfig(clip_every_n=every_n), encode=fake_clip)


def test_clip_vectors_match_the_same_person_and_not_another():
    app = clip_appearance()
    red = app.embed(scene([(150, RED)]), (120, 185, 180, 335))
    red_again = app.embed(scene([(400, RED)]), (370, 185, 430, 335))
    blue = app.embed(scene([(150, BLUE)]), (120, 185, 180, 335))
    assert app.similarity(red, red_again) > 0.99
    assert app.similarity(red, blue) < 0.5


def test_every_nth_frame_runs_the_model_on_one_frame_in_n():
    calls = []

    def encode(crop):
        calls.append(crop.shape)
        return fake_clip(crop)

    app = EveryNthFrame(CallableEmbedding(encode), every_n=3)
    answers = []
    for i in range(9):
        frame = scene([(150, RED), (450, BLUE)])           # a new picture each time
        a = app.embed(frame, (120, 185, 180, 335))
        b = app.embed(frame, (420, 185, 480, 335))          # same picture: same decision
        answers.append((a is not None, b is not None))
    assert answers == [(True, True), (False, False), (False, False)] * 3
    assert len(calls) == 6 and app.embedded == 6


@pytest.mark.parametrize("every_n", [1, 3])
def test_a_lost_target_is_taken_back_only_if_clip_says_it_is_the_same(every_n):
    sel = TargetSelector(SelectorConfig(**CLIP_SELECTOR), clip_appearance(every_n))
    mt = MultiTracker(TrackerConfig(max_coast_s=0.3))
    frames = [[(320, RED), (540, BLUE)]] * 30                       # locked on RED
    frames += [[(540, BLUE)]] * 30                                  # RED hidden for 1 s
    frames += [[(200, RED), (540, BLUE)]] * 20                      # RED back somewhere else
    result = run_scene(sel, mt, frames)
    while_gone = [tg for _t, tg, _s in result[41:60]]
    assert all(tg is None for tg in while_gone)                     # BLUE is never taken instead
    final = result[-1][1]
    assert final is not None and abs(final.cx - 200) < 10


def test_clip_does_not_guess_between_two_look_alikes():
    sel = TargetSelector(SelectorConfig(**CLIP_SELECTOR), clip_appearance(3))
    mt = MultiTracker(TrackerConfig(max_coast_s=0.3))
    frames = [[(320, RED)]] * 30 + [[]] * 20 + [[(150, RED), (500, RED)]] * 20
    result = run_scene(sel, mt, frames)
    assert result[-1][1] is None and result[-1][2] == "looking"


def test_clip_without_a_model_file_says_which_setting_is_missing():
    with pytest.raises(ValueError, match="hailo.clip_model"):
        make_appearance("clip", HailoConfig())


def test_clip_encoder_resizes_the_crop_and_hands_the_chip_r_g_b():
    from followdrone.hailo import ClipEncoder

    class FakeChip:
        input_shape = (224, 224, 3)
        seen = []

        def run(self, image):
            self.seen.append(image)
            return {"clip/image_embedding": np.arange(512, dtype=np.float32).reshape(1, 512)}

    chip = FakeChip()
    enc = ClipEncoder("", network=chip)
    crop = np.zeros((150, 60, 3), np.uint8)
    crop[:, :, 0] = 255                                   # blue in OpenCV's B, G, R order
    vec = enc.encode(crop)
    assert vec.shape == (512,)
    img = chip.seen[0]
    assert img.shape == (224, 224, 3) and img[100, 100, 2] == 255 and img[100, 100, 0] == 0


def test_a_missing_clip_file_names_the_setting(tmp_path):
    with pytest.raises(FileNotFoundError, match="hailo.clip_model"):
        make_appearance("clip", HailoConfig(clip_model=str(tmp_path / "clip.hef")))
