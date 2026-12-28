"""Several targets at once: identities stay put, the lock stays on the right person, and a lost
target is only taken back when it really looks like the same one."""
import numpy as np
import pytest

from followdrone.appearance import HsvHistogram, crop_box
from followdrone.config import SelectorConfig, TrackerConfig
from followdrone.detector import Detection
from followdrone.selector import TargetSelector, overlap
from followdrone.tracker import MultiTracker, Track

W, H = 640, 480
RED, BLUE, GREEN = (40, 40, 200), (200, 60, 30), (40, 170, 40)


def person(cx, cy=260, w=60, h=150, label="person"):
    return Detection(cx, cy, w, h, 0.9, None, label)


def scene(people):
    """A grey frame with a coloured box for each (cx, colour) person, drawn as their detection box."""
    frame = np.full((H, W, 3), 128, np.uint8)
    for cx, colour in people:
        d = person(cx)
        frame[int(d.cy - d.h / 2):int(d.cy + d.h / 2), int(d.cx - d.w / 2):int(d.cx + d.w / 2)] = colour
    return frame


def test_identities_survive_two_people_crossing():
    mt = MultiTracker(TrackerConfig())
    ids_left, ids_right = set(), set()
    for i in range(90):                          # 3 s: A walks right, B walks left, they pass in the middle
        t = i / 30.0
        a, b = 100 + 140 * t, 540 - 140 * t
        tracks = mt.update([person(a), person(b)], t)
        if i > 5:
            by_x = sorted(tracks, key=lambda k: k.cx)
            if abs(a - b) > 80:                  # well apart: the one on A's side carries A's number
                (ids_left if a < b else ids_right).add(by_x[0].id if a < b else by_x[-1].id)
    # A keeps one number before and after the crossing
    assert len(ids_left) == 1 and ids_left == ids_right


def test_a_single_false_alarm_never_becomes_a_confirmed_track():
    mt = MultiTracker(TrackerConfig(confirm_hits=3))
    mt.update([person(300)], 0.0)
    tracks = mt.update([], 1 / 30)
    assert all(not k.confirmed for k in tracks)
    assert mt.update([], 2 / 30) == []


def test_a_track_coasts_through_a_short_gap():
    mt = MultiTracker(TrackerConfig(max_coast_s=0.5))
    for i in range(10):
        mt.update([person(200 + 3 * i)], i / 30)
    (k,) = mt.update([], 10 / 30)
    assert k.coasting and k.since_seen_s == pytest.approx(1 / 30, abs=1e-6)
    assert mt.update([], 1.0) == []


def test_appearance_tells_two_colours_apart():
    hsv = HsvHistogram()
    frame = scene([(150, RED), (450, BLUE)])
    red = hsv.embed(frame, (120, 185, 180, 335))
    red_again = hsv.embed(scene([(320, RED)]), (290, 185, 350, 335))
    blue = hsv.embed(frame, (420, 185, 480, 335))
    assert hsv.similarity(red, red_again) > 0.9
    assert hsv.similarity(red, blue) < 0.5
    grey = hsv.embed(np.full((H, W, 3), 90, np.uint8), (100, 100, 200, 300))
    grey_again = hsv.embed(np.full((H, W, 3), 92, np.uint8), (300, 100, 400, 300))
    assert hsv.similarity(grey, grey_again) > 0.8          # grey has no hue, so hue must not count
    assert hsv.similarity(grey, red) < 0.5


def test_crop_box_keeps_the_upper_body_and_stays_inside_the_frame():
    frame = np.zeros((H, W, 3), np.uint8)
    patch = crop_box(frame, (-50, -50, 40, 200))
    assert patch is not None and patch.shape[0] > 0
    assert crop_box(frame, (10, 10, 12, 12)) is None


def track_list(mt_tracks):
    return [k for k in mt_tracks if k.confirmed]


def run_scene(sel, mt, frames):
    out = []
    for i, people in enumerate(frames):
        t = i / 30.0
        dets = [person(cx) for cx, _c in people]
        target = sel.update(mt.update(dets, t), scene(people), t)
        out.append((t, target, sel.status))
    return out


def test_locks_on_the_person_nearest_the_middle_and_stays_on_them():
    sel = TargetSelector(SelectorConfig(lock_after_s=0.1), HsvHistogram())
    mt = MultiTracker(TrackerConfig())
    frames = [[(330, RED), (520, BLUE)]] * 20
    frames += [[(330 + 8 * i, RED), (520 - 8 * i, BLUE)] for i in range(1, 40)]   # they cross
    result = run_scene(sel, mt, frames)
    first_id = next(tg.id for _t, tg, _s in result if tg is not None)
    final = result[-1][1]
    assert final is not None and final.id == first_id
    assert final.cx > 450                       # RED, now on the right


def test_a_lost_target_is_taken_back_only_if_it_looks_the_same():
    cfg = SelectorConfig(lock_after_s=0.1, reacquire_s=5.0)
    sel = TargetSelector(cfg, HsvHistogram())
    mt = MultiTracker(TrackerConfig(max_coast_s=0.3))
    frames = [[(320, RED), (540, BLUE)]] * 30                       # locked on RED
    frames += [[(540, BLUE)]] * 30                                  # RED walks behind something for 1 s
    frames += [[(200, RED), (540, BLUE)]] * 20                      # RED comes back somewhere else
    result = run_scene(sel, mt, frames)
    statuses = [s for _t, _tg, s in result]
    assert "looking" in statuses
    coasting = [tg for t, tg, s in result[30:38]]
    assert all(tg is not None and tg.coasting for tg in coasting)   # predicted for max_coast_s
    while_gone = [tg for t, tg, s in result[41:60]]
    assert all(tg is None for tg in while_gone)                     # BLUE is never taken instead
    final = result[-1][1]
    assert final is not None and abs(final.cx - 200) < 10


def test_does_not_guess_between_two_look_alikes():
    sel = TargetSelector(SelectorConfig(lock_after_s=0.1), HsvHistogram())
    mt = MultiTracker(TrackerConfig(max_coast_s=0.3))
    frames = [[(320, RED)]] * 30 + [[]] * 20 + [[(150, RED), (500, RED)]] * 20
    asked = []
    result = run_scene(sel, mt, frames)
    assert result[-1][1] is None and result[-1][2] == "looking"

    # a slower judge (CLIP, a VLM) can settle the tie through `resolve`
    def judge(frame, candidates, template):
        asked.append(len(candidates))
        return min(candidates, key=lambda k: k.cx).id
    sel = TargetSelector(SelectorConfig(lock_after_s=0.1), HsvHistogram(), resolve=judge)
    mt = MultiTracker(TrackerConfig(max_coast_s=0.3))
    result = run_scene(sel, mt, frames)
    assert asked and asked[0] == 2
    assert result[-1][1] is not None and abs(result[-1][1].cx - 150) < 10


def test_gives_up_after_the_reacquire_time_and_does_not_pick_somebody_new():
    sel = TargetSelector(SelectorConfig(lock_after_s=0.1, reacquire_s=1.0), HsvHistogram())
    mt = MultiTracker(TrackerConfig(max_coast_s=0.2))
    frames = [[(320, RED)]] * 20 + [[(400, BLUE)]] * 60
    result = run_scene(sel, mt, frames)
    assert result[-1][2] == "gave up" and result[-1][1] is None
    sel.release()                                                    # the pilot hands over again
    t = 3.0
    target = None
    for i in range(10):
        target = sel.update(mt.update([person(400)], t + i / 30), scene([(400, BLUE)]), t + i / 30)
    assert target is not None                                       # a fresh lock is allowed now


def test_a_lock_that_drifts_on_to_somebody_else_is_dropped():
    """After a crossing the tracker can come out holding the wrong person: the selector notices."""
    cfg = SelectorConfig(lock_after_s=0.1, audit_s=0.3)
    sel = TargetSelector(cfg, HsvHistogram())
    tk = lambda cx, i: Track(cx, 260, 0, 0, 60, 150, None, False, 1.0, id=7, hits=50)
    for i in range(30):                                              # track 7 is RED
        sel.update([tk(320, i)], scene([(320, RED)]), i / 30)
    for i in range(30, 60):                                          # track 7 is now on a BLUE person
        out = sel.update([tk(320, i)], scene([(320, BLUE)]), i / 30)
    assert out is None and sel.status == "looking"


def unsure(cx, **k):
    d = person(cx, **k)
    d.confidence, d.weak = 0.25, True
    return d


def test_unsure_detections_keep_a_track_alive_but_never_start_one():
    mt = MultiTracker(TrackerConfig(max_coast_s=0.7))
    for i in range(10):
        first = mt.update([person(300)], i / 30.0)[0].id
    for i in range(10, 70):                      # 2 s of low scores: longer than a track may coast
        tracks = mt.update([unsure(300), unsure(500)], i / 30.0)
    assert [k.id for k in tracks] == [first] and not tracks[0].coasting


def test_an_unsure_detection_must_overlap_its_track_and_never_beats_a_sure_one():
    mt = MultiTracker(TrackerConfig())
    for i in range(10):
        mt.update([person(300)], i / 30.0)
    assert mt.update([unsure(360)], 10 / 30.0)[0].coasting          # a box width away: somebody else
    tracks = mt.update([unsure(300), person(306)], 11 / 30.0)
    assert len(tracks) == 1 and tracks[0].cx > 301                  # the sure one was used


def look(sel, seen, frame, t):
    tracks = [Track(cx, 260, 0, 0, 60, 150, None, False, 1.0, i, 10, True) for i, cx in seen]
    got = sel.update(tracks, frame, t)
    return got.id if got else None


def test_somebody_who_stood_next_to_the_target_is_not_taken_for_it():
    sel = TargetSelector(SelectorConfig(policy="center", reacquire_checks=3), HsvHistogram())
    both = scene([(320, RED), (470, RED)])
    for i in range(10):                          # both wear red
        assert look(sel, [(1, 320), (2, 470)], both, i / 30.0) == 1
    for i in range(10, 40):                      # 1 goes behind a tree, 2 stays in view
        assert look(sel, [(2, 470)], scene([(470, RED)]), i / 30.0) is None
    got = [look(sel, [(2, 470), (3, 200)], scene([(200, RED), (470, RED)]), i / 30.0) for i in range(40, 45)]
    assert got == [None, None, 3, 3, 3]          # back under a new number, after three looks


def test_overlap():
    assert overlap((0, 0, 10, 10), (0, 0, 10, 10)) == pytest.approx(1.0)
    assert overlap((0, 0, 10, 10), (20, 20, 30, 30)) == 0.0
    assert overlap((0, 0, 10, 10), (5, 0, 15, 10)) == pytest.approx(1 / 3)
