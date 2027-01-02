"""Lasting numbers for people (roster.py): the same one when they come back, a new one for a stranger."""
import numpy as np

from followdrone.roster import Roster
from followdrone.tracker import Track

rng = np.random.default_rng(4)


def someone():
    v = rng.normal(size=64)
    return v / np.linalg.norm(v)


def view(who, spread=0.35):
    v = who + spread * someone()
    return v / np.linalg.norm(v)


def track(i, cx=None, coasting=False, since=0.0):
    k = Track(cx if cx is not None else 100.0 * i, 200, 0, 0, 40, 100, None, coasting, 1.0, i, 10, True)
    k.since_seen_s = since if coasting else 0.0
    return k


def show(r, n, **who):
    """who: t7=vector: that person on track 7."""
    for _ in range(n):
        ks = [track(int(t[1:])) for t in who]
        r.notice(ks)
        for k, v in zip(ks, who.values()):
            r.seen(k.id, view(v))
    return r.numbers()


def test_everybody_gets_a_number_and_the_same_one_on_coming_back():
    r, a, b, c = Roster(), someone(), someone(), someone()
    assert show(r, 6, t1=a, t2=b) == {1: 1, 2: 2}
    show(r, 1)
    assert show(r, 6, t3=b) == {3: 2}
    assert show(r, 6, t4=c, t5=a) == {4: 3, 5: 1}
    assert [p["n"] for p in r.everybody()] == [1, 2, 3]


def test_it_does_not_guess():
    r, a = Roster(), someone()
    show(r, 6, t1=a)
    assert show(r, 2, t2=a) == {2: None}                        # too few looks
    between = 0.66 * a + 0.75 * someone()
    r.notice([])
    assert show(r, 12, t3=between / np.linalg.norm(between))[3] in (None,)
    assert len(r.people) == 1


def test_two_who_touch_are_looked_at_again():
    r, a, b = Roster(), someone(), someone()
    show(r, 6, t1=a, t2=b)
    r.notice([track(1, 200), track(2, 210)])
    assert r.numbers() == {1: None, 2: None}
    assert show(r, 6, t1=b, t2=a) == {1: 2, 2: 1}               # they had swapped tracks


def test_a_new_lock_keeps_the_numbers_and_the_target_is_marked_while_away():
    r, a = Roster(), someone()
    for _ in range(4):
        r.notice([track(1)])
        r.seen(1, view(a), 1.0, True)
    r.notice([])
    assert r.everybody() == [{"n": 1, "here": False, "target": True}]
    r.forget_target()
    assert r.everybody() == [{"n": 1, "here": False, "target": False}]


def test_there_is_never_one_number_on_two_people():
    r, a = Roster(), someone()
    show(r, 6, t1=a)
    got = show(r, 8, t1=a, t2=a)
    assert len({n for n in got.values() if n}) == len([n for n in got.values() if n])
