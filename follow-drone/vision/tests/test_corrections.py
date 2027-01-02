"""Somebody watching says who is who (corrections.py)."""
import json

import numpy as np
import pytest

from followdrone.config import SelectorConfig
from followdrone.corrections import Corrections, file_beside
from followdrone.appearance import HsvHistogram
from followdrone.reid import Reid, Worker
from followdrone.selector import TargetSelector

from test_roster import show, someone, track, view
from test_tracking import scene


@pytest.fixture
def desk(tmp_path):
    cfg = SelectorConfig(reid="hailo")
    sel = TargetSelector(cfg, HsvHistogram(), reid=Reid(cfg, Worker(lambda c: np.ones(4), start=False)))
    return Corrections(sel, tmp_path / "logs" / "run_1.people.jsonl")


def lines(c):
    return [json.loads(x) for x in c.path.read_text().splitlines()]


def test_a_correction_shows_at_once_and_is_remembered(desk):
    r, a, b = desk.roster, someone(), someone()
    show(r, 6, t1=a, t2=b)
    near = 0.9 * a + 0.43 * someone()                           # looks like person 1, and is person 2
    near /= np.linalg.norm(near)
    r.notice([])
    assert show(r, 8, t3=near) == {3: 1}
    had = len(r.people[0].views)
    desk.t = 12.5
    got = desk.handle({"do": "correct", "track": 3, "n": 2})
    assert got == {"ok": True, "id": 1, "track": 3, "was": 1, "now": 2, "followed": False}
    assert r.numbers() == {3: 2} and len(r.people[0].views) < had
    assert show(r, 6, t3=near) == {3: 2}                        # and no second thoughts
    r.notice([])
    assert show(r, 8, t4=near)[4] == 2                          # nor the same mistake again
    r.notice([])
    assert show(r, 8, t5=a)[5] == 1                             # while person 1 is still known
    line, = lines(desk)
    assert (line["t"], line["what"], line["was"], line["now"]) == (12.5, "correct", 1, 2) and line["like"]["1"] > 0.7
    assert desk.recent() == [{"id": 1, "was": 1, "now": 2, "undone": False}] and desk.saved == 1


def test_undo_puts_everything_back(desk):
    r, a, b = desk.roster, someone(), someone()
    show(r, 8, t1=a, t2=b)
    before = [list(map(id, p.views)) for p in r.people]
    desk.handle({"do": "correct", "track": 1, "n": 2})
    assert r.numbers() == {1: 2, 2: None}
    assert desk.handle({"do": "undo", "id": 1}) == {"ok": True, "id": 1}
    assert r.numbers()[1] == 1 and [sorted(map(id, p.views)) for p in r.people] == [sorted(x) for x in before]
    assert not r.people[0].mistaken
    assert not desk.handle({"do": "undo", "id": 1})["ok"]
    assert show(r, 6, t1=a, t2=b) == {1: 1, 2: 2}


def test_somebody_new_and_correcting_the_one_followed_changes_only_the_number(desk):
    r, a = desk.roster, someone()
    for _ in range(5):
        r.notice([track(1)])
        r.seen(1, view(a), 1.0, True)
    desk.selector.locked_id = 1
    got = desk.handle({"do": "correct", "track": 1, "n": "new"})
    assert got["followed"] and got["now"] == 2 and desk.selector.locked_id == 1 and desk.selector.take is None
    assert [(p["n"], p["target"]) for p in r.everybody()] == [(1, False), (2, True)]
    r.notice([track(1)])
    r.seen(1, view(a), 1.0, True)
    assert r.numbers() == {1: 2}


def test_follow_needs_a_confirmation_a_person_in_view_and_the_bench(desk):
    r = desk.roster
    show(r, 6, t1=someone(), t2=someone())
    assert not desk.handle({"do": "follow", "n": 2})["ok"]
    assert not desk.handle({"do": "follow", "n": 7, "confirmed": True})["ok"]
    desk.live = True
    assert not desk.handle({"do": "follow", "n": 2, "confirmed": True})["ok"] and desk.selector.take is None
    desk.live = False
    assert desk.handle({"do": "follow", "n": 2, "confirmed": True})["ok"]
    picture = scene([(100, (40, 40, 200)), (200, (200, 40, 40))])
    desk.selector.locked_id = 1
    assert desk.selector.update([track(1), track(2)], picture, 1.0).id == 2
    assert desk.selector.update([track(1), track(2)], picture, 1.1).id == 2
    desk.selector.take = 9                                      # gone in the meantime: nothing changes
    assert desk.selector.update([track(1), track(2)], picture, 1.2).id == 2


@pytest.mark.parametrize("bad", [{}, {"do": "fly"}, {"do": "correct"}, {"do": "correct", "track": True, "n": 1},
                                 {"do": "correct", "track": 1, "n": "5"}, {"do": "correct", "track": 99, "n": 1},
                                 {"do": "correct", "track": 1, "n": 0}, {"do": "undo", "id": []}, {"do": ["x"]},
                                 {"do": "note", "text": " "}, {"do": "follow", "n": {}, "confirmed": True}, []])
def test_nonsense_is_refused_and_changes_nothing(desk, bad):
    show(desk.roster, 6, t1=someone())
    got = desk.handle(bad)
    assert got["ok"] is False and got["why"] and desk.roster.numbers() == {1: 1} and not desk.path.exists()


def test_what_cannot_be_saved_is_not_done(desk, tmp_path):
    show(desk.roster, 6, t1=someone())
    (tmp_path / "logs").write_text("in the way")
    assert not desk.handle({"do": "correct", "track": 1, "n": "new"})["ok"] and desk.roster.numbers()[1] == 1
    assert not desk.handle({"do": "note", "text": "hello"})["ok"] and desk.saved == 0


def test_notes_are_cut_and_work_without_re_id(tmp_path):
    c = Corrections(TargetSelector(SelectorConfig(), None), file_beside(tmp_path / "run_5.csv", "x"))
    assert c.handle({"do": "note", "text": "n" * 500}) == {"ok": True}
    assert lines(c)[0]["text"] == "n" * 200 and c.path.name == "run_5.people.jsonl"
    assert not c.handle({"do": "correct", "track": 1, "n": 1})["ok"]
