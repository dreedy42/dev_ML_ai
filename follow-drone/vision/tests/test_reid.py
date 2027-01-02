"""Re-ID in the background: what it adds when it answers, and that nothing changes when it does not.

Everybody here wears nearly the same red, so the colour check takes them all for the target. The stand-in for
the network can tell them apart by one step of colour. Its answers come when the test says so.
"""
import pathlib
import subprocess
import sys
import threading
import time

import numpy as np
import pytest

from followdrone import app
from followdrone.appearance import HsvHistogram
from followdrone.config import HailoConfig, SelectorConfig, TrackerConfig, load_config
from followdrone.hailo import ChipError, ReidEncoder
from followdrone.reid import About, Looks, Reid, Worker, combine, likeness, make_reid
from followdrone.selector import TargetSelector
from followdrone.tracker import MultiTracker, Track

from test_tracking import BLUE, person, scene

WALKER, TWIN, THIRD = (40, 40, 200), (41, 40, 200), (42, 40, 200)
WHO = {40: 0, 41: 1, 42: 2, 200: 3}


def network(crop):
    """One direction per person, and a little of everybody else's."""
    v = np.full(4, 0.05)
    v[WHO[int(crop[crop.shape[0] // 2, crop.shape[1] // 2, 0])]] = 1.0
    return v


def silent(crop):
    raise ChipError("no answer")


class Scene:
    """Shows the selector one picture after another. Answers come `late` pictures after the question."""

    def __init__(self, encode=network, late=1, reid=True, **settings):
        self.cfg = SelectorConfig(reacquire_s=3.0, reid="hailo", reid_learn_s=0.2, **settings)
        self.now, self.late, self.waiting = 0.0, late, None
        self.worker = Worker(encode, clock=lambda: self.now, start=False)
        self.reid = Reid(self.cfg, self.worker) if reid else None
        self.sel = TargetSelector(self.cfg, HsvHistogram(), reid=self.reid)
        self.i = self.most = 0

    def step(self, *who):
        """who: (track number, cx, colour), or colour None when it is not seen. Returns the followed number."""
        self.now = self.i / 30
        if self.waiting is not None and self.i >= self.waiting:
            self.worker.work()
            self.waiting = None
        before = self.worker.asked
        frame = scene([(cx, c) for _n, cx, c in who if c is not None])
        tracks = [Track(cx, 260, 0, 0, 60, 150, None, c is None, 1.0, n, 10, True) for n, cx, c in who]
        got = self.sel.update(tracks, frame, self.now)
        frame[:] = 0                                    # the camera uses the memory again
        self.most = max(self.most, self.worker.asked - before)
        if self.worker.busy and self.waiting is None and self.late is not None:
            self.waiting = self.i + self.late
        self.i += 1
        return got.id if got else None

    def show(self, n, *who):
        return [self.step(*who) for _ in range(n)]


def followed(**k):
    a = Scene(**k)
    assert a.show(40, (1, 320, WALKER))[-1] == 1
    return a


# ---------------------------------------------------------------- what it adds
def crossing_6(reid, came_out_as, **k):
    """They cross and swap tracks. The followed track is the twin's now, and it ends before anybody notices."""
    a = Scene(reid=reid, **k)
    a.show(40, (1, 320, WALKER), (2, 480, TWIN))
    a.step((1, 320, WALKER), (2, 340, TWIN))
    a.show(1, (1, 330, None), (2, 350, came_out_as))
    return a, a.show(60, (2, 480, came_out_as))


def test_the_walker_on_the_other_track_is_let_back_in():
    assert crossing_6(False, WALKER)[1][-1] is None             # today: refused until it gives up
    a, out = crossing_6(True, WALKER)
    assert out[-1] == 2 and out.index(2) < 20
    assert a.reid.sure and a.most == 1                          # and never more than one crop per picture


def test_whoever_just_walked_in_front_is_not():
    assert set(crossing_6(True, TWIN)[1]) == {None}


def test_one_look_is_not_enough_to_let_somebody_back_in():
    a, out = crossing_6(True, WALKER, reid_doubt_s=9.0)
    assert set(out) == {None}


def test_a_twin_who_steps_out_at_the_same_spot_is_refused():
    assert 7 in followed(reid=False).show(20, (7, 320, TWIN))           # today: taken for the walker
    a = followed()
    assert set(a.show(20, (7, 320, TWIN))) == {None}
    assert a.show(20, (8, 320, WALKER))[-1] == 8                        # and the walker still gets in


# ---------------------------------------------------------------- hidden for longer than reacquire_s (3 s)
def hidden(seconds, **k):
    a = followed(**k)
    a.show(int(seconds * 30))
    assert a.sel.status in ("gave up", "waiting") and a.sel.gave_up
    return a


def test_after_giving_up_nobody_is_taken_back_unless_asked_for():
    a = hidden(10)
    assert set(a.show(60, (7, 320, WALKER))) == {None}


def test_the_walker_is_taken_back_after_giving_up_once_re_id_is_certain():
    a = hidden(10, reid_wait_s=30.0)
    out = a.show(60, (7, 320, WALKER))
    assert out[-1] == 7 and not a.sel.gave_up and a.sel.status == "locked"
    assert out.index(7) >= 3                                            # not on a single look


def test_a_twin_is_not_taken_back_after_giving_up():
    """The colours say it is the walker. So late that is not enough, not even when re-ID has no answer."""
    assert set(hidden(10, reid_wait_s=30.0).show(120, (7, 320, TWIN))) == {None}
    a = hidden(10, reid_wait_s=30.0)
    a.worker.encode = silent
    assert set(a.show(120, (7, 320, WALKER))) == {None}


def test_nor_is_anybody_when_two_could_be_the_walker():
    a = hidden(10, reid_wait_s=30.0)
    assert set(a.show(120, (7, 200, WALKER), (8, 440, WALKER))) == {None}
    number, colour, reid, why = a.sel.judged                            # and the log says why
    assert number in (7, 8) and colour > 0.9 and reid > 0.9 and why == "re-ID"


def test_the_wait_ends():
    a = hidden(31, reid_wait_s=30.0)
    assert not a.sel.waits(a.now) and set(a.show(60, (7, 320, WALKER))) == {None}


def test_a_wrong_person_who_vanishes_does_not_move_the_place_to_look():
    """January 2, 481 s: something 21 m away was taken for one picture, and where the walker had been was forgotten."""
    a = followed()
    a.sel.before = ({5}, "the walker's", 1.0, a.now)
    a.reid.sure, a.sel.last_place, a.sel.beside = False, "the other's", {5, 6}
    a.show(1)
    assert a.sel.beside == {5} and a.sel.old_place == ("the walker's", 1.0)     # either place may be the right one


def test_without_enough_views_there_is_no_wait():
    a = Scene(reid_wait_s=30.0, reid_min_views=8)
    a.show(10, (1, 320, WALKER))
    a.show(150)
    assert a.sel.gave_up and not a.sel.waits(a.now)


def test_nobody_is_taken_back_before_the_answer_is_there():
    a = followed(late=10)
    assert set(a.show(70, (7, 320, TWIN))) == {None}
    assert a.show(70, (8, 320, WALKER))[-1] == 8


def test_after_a_swap_between_twins_the_walker_is_found_again():
    a = Scene()
    a.show(40, (1, 320, WALKER), (2, 480, TWIN))
    a.step((1, 320, WALKER), (2, 340, TWIN))
    out = a.show(60, (1, 320, TWIN), (2, 480, WALKER))
    assert out[0] == 1 and out[-1] == 2


def test_two_look_alikes_are_told_apart():
    def tie(**k):
        a = followed(**k)
        a.show(5)
        return a.show(30, (7, 200, TWIN), (8, 440, WALKER))
    assert set(tie(reid=False)) == {None}
    assert tie()[-1] == 8


def test_two_strangers_are_both_refused():
    a = followed()
    a.show(5)
    assert set(a.show(60, (7, 200, TWIN), (8, 440, THIRD))) == {None}


def test_the_walker_in_other_light_is_taken_back():
    a = followed(encode=lambda crop: np.ones(4))                        # the same person, whatever the colours
    assert a.show(30, (7, 320, BLUE))[-1] == 7


def test_not_when_somebody_else_could_be_the_walker_too():
    a = followed(encode=lambda crop: np.ones(4))
    assert set(a.show(30, (7, 250, BLUE), (8, 420, BLUE))) == {None}


def test_other_light_while_following_does_not_lose_the_walker():
    assert followed(reid=False).show(60, (1, 320, BLUE))[-1] is None
    a = followed(encode=lambda crop: np.ones(4))
    assert set(a.show(60, (1, 320, BLUE))) == {1}


def test_somebody_re_id_is_not_convinced_of_is_not_taken_back():
    def half(crop):                                                     # the twin is like the walker, but not enough
        return np.array([1.0, 0.0]) if network(crop)[0] == 1.0 else np.array([0.55, 0.835])
    a = followed(encode=half)
    assert set(a.show(30, (7, 320, TWIN))) == {None} and a.reid.says(7) is None
    assert a.show(10, (8, 320, WALKER))[-1] == 8


def like(**who):
    """A network that finds the walker himself, and everybody else this much like him."""
    def encode(crop):
        c = who.get("abc"[int(network(crop).argmax())], 1.0)
        return np.array([c, np.sqrt(1 - c * c)])
    return encode


def test_of_two_possible_people_the_more_alike_is_taken():
    a = followed(encode=like(b=0.7))
    assert a.show(30, (7, 250, TWIN), (8, 420, WALKER))[-1] == 8
    a = followed(encode=like(b=0.95))                                   # too close to call
    assert set(a.show(30, (7, 250, TWIN), (8, 420, WALKER))) == {None}


def test_somebody_taken_by_mistake_is_let_go_and_the_walker_is_still_welcome():
    a = followed()
    a.worker.encode = lambda crop: network(np.full((9, 9, 3), 40, np.uint8))    # takes everybody for the walker
    assert a.show(14, (7, 250, TWIN))[-1] == 7
    a.worker.encode = network
    assert a.show(60, (7, 250, TWIN), (8, 420, WALKER))[-1] == 8


def test_when_two_swapped_unseen_the_one_more_like_the_first_views_is_followed():
    """Both look enough like the target to pass alone. Side by side it is clear which one it is."""
    a = followed(encode=like(b=0.85))
    a.reid.sure = False                                                 # a gap: somebody else may be on the track now
    assert a.show(90, (1, 330, TWIN), (9, 480, WALKER))[-1] == 9


def test_dark_pictures_are_not_looked_at():
    a = followed()
    n, a.cfg.reid_min_light = a.worker.asked, 255.0
    a.show(30, (7, 320, TWIN))
    assert a.worker.asked == n


def test_a_smeared_view_proves_nothing():
    a = followed()
    a.reid.sharp.extend([1e3] * 8)                                      # the kept views were much sharper
    a.show(30, (7, 320, THIRD))
    assert a.worker.asked > 3 and a.reid.says(7) is None


# ---------------------------------------------------------------- without an answer nothing changes
def story(seed, sel, worker=None):
    """Random people crossing, vanishing and changing places, through the real tracker."""
    rng, mt, out = np.random.default_rng(seed), MultiTracker(TrackerConfig()), []
    x, v = rng.uniform(100, 540, 3), rng.uniform(-150, 150, 3)
    hidden, colours = np.zeros(3), [WALKER, TWIN, BLUE]
    for i in range(300):
        x = x + v / 30
        v = np.where((x < 60) | (x > 580), -v, v)
        x = np.clip(x, 60, 580)
        hidden = np.where(rng.random(3) < 0.01, rng.integers(5, 80, 3), hidden - 1)
        seen = [(x[n], colours[n]) for n in range(3) if hidden[n] <= 0]
        if i == 200:
            sel.release()
        got = sel.update(mt.update([person(cx) for cx, _c in seen], i / 30), scene(seen), i / 30)
        out.append((got.id if got else None, sel.status, sel.clear_view, frozenset(sel.beside), frozenset(sel.crossed)))
        if worker is not None and worker.busy and i % 3 == 0:
            worker.work()
    return out


@pytest.mark.parametrize("encode", [None, silent, lambda crop: np.zeros(4), lambda crop: np.full(4, np.nan)])
def test_no_answer_or_a_useless_one_leaves_everything_as_it_was(encode):
    """encode None: the answer never comes at all."""
    for seed in range(6):
        plain = story(seed, TargetSelector(SelectorConfig(), HsvHistogram()))
        worker = Worker(encode, start=False)
        with_it = TargetSelector(SelectorConfig(), HsvHistogram(), reid=Reid(SelectorConfig(), worker))
        assert story(seed, with_it, worker if encode else None) == plain
        assert worker.asked


def test_it_is_off_unless_asked_for():
    assert SelectorConfig().reid == "none" and make_reid(SelectorConfig()) is None
    assert TargetSelector(SelectorConfig(), HsvHistogram()).reid is None


# ---------------------------------------------------------------- answers that come at the wrong moment
def test_an_answer_about_a_track_that_has_gone_is_thrown_away():
    a = followed()
    a.show(3)
    a.late = None
    a.step((7, 320, TWIN))
    assert a.worker.busy
    a.step()                                            # 7 has gone
    a.worker.work()
    a.step((8, 320, WALKER))
    assert all(not v.scores for v in a.reid.looks.values())


def test_an_answer_from_before_they_touched_is_thrown_away():
    a = followed()
    a.show(3)
    a.late = None
    a.show(2, (7, 200, TWIN), (8, 440, WALKER))
    assert a.worker.busy
    a.step((7, 310, TWIN), (8, 330, WALKER))
    a.worker.work()
    a.step((7, 200, WALKER), (8, 440, TWIN))
    assert all(not v.scores for v in a.reid.looks.values())


def test_an_answer_for_the_last_target_is_not_learned_from():
    a = followed(late=None)
    assert a.worker.busy
    a.sel.release()
    assert a.reid.gallery == []
    a.worker.work()
    a.step((2, 320, TWIN))
    assert a.reid.gallery == []
    assert a.worker.busy                                # the slot is free again, and the new target is being learned


def test_answers_in_another_order_go_to_the_right_people():
    """One crop is out at a time, so the order cannot change. Even if it did, each answer says whom it is about."""
    r = Reid(SelectorConfig(reid_min_views=1), Worker(network, start=False))
    r.gallery = [network(np.full((9, 9, 3), 40, np.uint8)) / np.linalg.norm(network(np.full((9, 9, 3), 40, np.uint8)))]
    r.looks = {1: Looks(), 2: Looks()}
    for number, shade in ((2, 41), (1, 40)):
        r.worker.ask(np.full((9, 9, 3), shade, np.uint8), About(r.lock, number, r.looks[number]))
    for _ in range(2):
        r.worker.work()
        r._listen()
    assert r.says(1) is True and r.says(2) is False


# ---------------------------------------------------------------- what it learns from
def test_it_keeps_views_apart_in_time_and_only_a_few():
    turn = iter(range(1000))
    a = Scene(encode=lambda crop: 0.9 * np.eye(64)[0] + 0.436 * np.eye(64)[1 + next(turn) % 63], reid_max_views=5)
    a.show(100, (1, 320, WALKER))
    assert 14 <= a.worker.asked <= 17                   # 3.3 s, one every 0.2 s (7 pictures)
    assert len(a.reid.gallery) == 5 and a.reid.gallery[0][1] > 0.4     # the view from the lock stays


def test_it_never_learns_from_a_doubtful_view():
    crops = []

    def encode(crop):
        crops.append(tuple(crop[crop.shape[0] // 2, crop.shape[1] // 2]))
        return network(crop)
    a = Scene(encode=encode)
    a.show(30, (1, 320, WALKER))
    kept = len(a.reid.gallery)
    a.show(15, (1, 320, WALKER), (2, 340, TWIN))        # somebody in front
    a.show(15, (1, 320, None))                          # out of sight
    a.show(10, (1, 320, BLUE))                          # slid on to somebody else
    assert len(a.reid.gallery) == kept and not a.reid.sure
    assert all(likeness(a.reid.gallery, g) > 0.99 for g in a.reid.gallery)


def test_a_view_cut_off_by_the_edge_is_not_kept():
    a = Scene()
    a.show(40, (1, 20, WALKER))
    assert a.worker.asked == 0


def test_certain_again_after_somebody_walked_past():
    a = followed()
    a.show(5, (1, 320, WALKER), (2, 340, TWIN))
    assert not a.reid.sure
    a.show(20, (1, 320, WALKER), (2, 500, TWIN))
    assert a.reid.sure and not a.reid.maybe


def test_one_missed_picture_is_no_reason_for_doubt():
    a = followed()
    a.show(1, (1, 320, None))
    assert a.show(1, (1, 320, WALKER)) == [1] and a.reid.sure


# ---------------------------------------------------------------- the worker, and the time it takes the loop
def test_a_failing_chip_is_left_alone_for_longer_and_longer():
    now = [0.0]
    w = Worker(silent, clock=lambda: now[0], start=False)
    tries = []
    for i in range(1200):
        now[0] = i / 10
        if w.ready():
            tries.append(now[0])
            w.ask(np.zeros((9, 9, 3), np.uint8), None)
            w.work()
            w.answer()
    assert len(tries) < 10 and w.failed == len(tries) and "ChipError" in w.summary()


@pytest.mark.parametrize("hang_s", [0.5, 5.0])
def test_the_loop_never_waits_for_it(hang_s):
    """The real thread, stuck in a call that lets go of Python's lock as HailoRT's does."""
    stuck = threading.Event()

    def encode(crop):
        stuck.wait(hang_s)
        return network(crop)
    cfg = SelectorConfig(reid="hailo", reid_learn_s=0.0)
    sel = TargetSelector(cfg, HsvHistogram(), reid=make_reid(cfg, encode=encode))
    frame, t = scene([(320, WALKER), (500, TWIN)]), 0.0
    took = []
    for i in range(200):
        seen = [Track(320, 260, 0, 0, 60, 150, None, False, 1.0, 1 + i // 60, 10, True),
                Track(500, 260, 0, 0, 60, 150, None, False, 1.0, 9, 10, True)]
        if i == 100:
            sel.release()                               # while a crop is being worked on
        tic = time.perf_counter()
        sel.update(seen, frame, i / 30)
        took.append(time.perf_counter() - tic)
        time.sleep(0.001)
    assert sel.reid.worker.asked >= 1
    assert np.median(took) < 0.005 and max(took) < 0.25 < hang_s    # a busy test computer can hold anybody up a little
    tic = time.perf_counter()
    sel.reid.close()
    assert time.perf_counter() - tic < 1.0
    stuck.set()


def test_the_real_thread_answers():
    w = Worker(network)
    w.ask(np.full((9, 9, 3), 40, np.uint8), "me")
    end = time.monotonic() + 5
    while (got := w.answer()) is None and time.monotonic() < end:
        time.sleep(0.001)
    assert got[0] == "me" and np.linalg.norm(got[1]) == pytest.approx(1.0)
    w.close()
    assert not w._thread.is_alive()


# ---------------------------------------------------------------- settings, and how it is put together
def test_the_rule_that_weighs_colour_and_re_id():
    cfg = SelectorConfig(reid_same=0.7, reid_other=0.4)
    assert [combine(0.9, r, cfg) for r in (None, 0.8, 0.5, 0.3)] == [None, True, None, False]
    half = SelectorConfig(reid_same=0.7, reid_other=0.4, reid_colour_share=0.5)
    assert combine(0.9, 0.6, half) is True and combine(0.1, 0.6, half) is False and combine(None, 0.6, half) is None


def test_settings_that_cannot_work_are_refused():
    with pytest.raises(ValueError, match="reid_model"):
        make_reid(SelectorConfig(reid="hailo"), HailoConfig())
    for bad in (dict(reid="osnet"), dict(reid="hailo", appearance="none"), dict(reid="hailo", reid_same=0.1)):
        with pytest.raises(ValueError):
            make_reid(SelectorConfig(**bad), HailoConfig(reid_model="x.hef"), encode=network)


def test_a_network_that_does_not_load_leaves_the_colour_check(capsys):
    cfg = load_config(None, {"selector": {"reid": "hailo"}, "hailo": {"reid_model": "nowhere.hef"}})
    assert app.open_reid(cfg) is None
    assert "nowhere.hef" in capsys.readouterr().err


def test_the_encoder_gives_the_network_rgb_at_its_own_size():
    class Net:
        input_shape = (256, 128, 3)

        def run(self, image):
            self.image = image
            return {"out": np.arange(512, dtype=np.float32).reshape(1, 1, 512)}
    net = Net()
    out = ReidEncoder("x.hef", network=net).encode(np.dstack([np.full((80, 30), 9), np.full((80, 30), 9),
                                                                  np.repeat(np.arange(80)[:, None], 30, 1)]).astype(np.uint8))
    assert out.shape == (512,) and net.image.shape == (256, 128, 3)
    assert np.ptp(net.image[..., 0]) > 100 and np.ptp(net.image[..., 2]) == 0           # OpenCV's red is last, the network's first
    assert abs(net.image[..., 0].mean() - 108) < 2                                      # whatever the light was


def test_a_whole_run_closes_it(monkeypatch, tmp_path, capsys):
    cfg = load_config(None, {"camera": {"source": "synthetic"}, "log": {"dir": str(tmp_path)}})
    made = []
    monkeypatch.setattr(app, "make_reid", lambda s, h: made.append(
        make_reid(SelectorConfig(reid="hailo", reid_min_light=0), encode=lambda crop: np.ones(4))) or made[0])
    app.run(cfg, display=False, max_frames=60)
    assert not made[0].worker._thread.is_alive() and made[0].worker.asked
    assert "re-ID: asked" in capsys.readouterr().out


def test_the_bench_script_runs_without_a_pi():
    script = pathlib.Path(__file__).resolve().parents[1] / "scripts" / "bench_reid.py"
    r = subprocess.run([sys.executable, str(script), "--pretend", "--seconds", "2", "--rates", "10", "some_reid.hef"],
                       capture_output=True, text=True, timeout=120)
    assert r.returncode == 0 and "failed" not in r.stdout, r.stdout + r.stderr
    assert "some_reid 10/s" in r.stdout and "YOLO alone, again" in r.stdout


def test_only_re_id_is_put_behind_yolo(monkeypatch, tmp_path):
    from types import SimpleNamespace as Some

    from followdrone import hailo
    asked = []
    loaded = Some(set_scheduler_priority=asked.append)
    stream = Some(set_format_type=lambda t: None, shape=(256, 128, 3))
    model = Some(output_names=["out"], output=lambda n: stream, input=lambda: stream, configure=lambda: loaded)
    monkeypatch.setattr(hailo, "_hailo", lambda: Some(HailoRTException=OSError, FormatType=Some(FLOAT32=0)))
    monkeypatch.setattr(hailo, "shared_vdevice", lambda: Some(create_infer_model=lambda path: model))
    monkeypatch.setattr(hailo, "_users", [])
    hef = tmp_path / "x.hef"
    hef.write_bytes(b"")
    hailo.HailoNetwork(str(hef))
    assert asked == []
    hailo.ReidEncoder(str(hef))
    assert asked == [15]
