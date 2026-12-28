"""Lasting numbers for the people in view."""
import numpy as np

from followdrone.people import REMEMBER_S, People
from followdrone.tracker import Track

RED, BLUE, GREEN = (40, 40, 200), (200, 60, 30), (40, 180, 40)


def scene(*people):
    """A picture and its tracks. Each person is (track id, x, colour)."""
    frame = np.full((480, 640, 3), 120, np.uint8)
    tracks = []
    for track_id, x, colour in people:
        frame[120:360, x - 40:x + 40] = colour
        tracks.append(Track(x, 240, 0, 0, 80, 240, 5.0, False, 1.0, id=track_id))
    return frame, tracks


def show(people, t, *who, target=None, keep=False):
    frame, tracks = scene(*who)
    return people.update(tracks, next((k for k in tracks if k.id == target), None), keep, frame, t)


def test_numbers_start_at_one_and_a_person_who_returns_keeps_theirs():
    p = People()
    assert show(p, 0.0, (7, 100, RED), (12, 300, BLUE)) == {7: 1, 12: 2}
    assert show(p, 1.0, (12, 300, BLUE)) == {12: 2}
    # red comes back on a new track and somebody new walks in
    assert show(p, 5.0, (12, 300, BLUE), (20, 500, RED), (21, 100, GREEN)) == {12: 2, 20: 1, 21: 3}


def test_a_number_is_free_again_once_its_person_is_forgotten():
    p = People()
    show(p, 0.0, (1, 100, RED), (2, 300, BLUE))
    show(p, 1.0, (2, 300, BLUE))
    assert show(p, 2.0 + REMEMBER_S, (2, 300, BLUE), (3, 100, GREEN)) == {2: 2, 3: 1}


def test_two_absent_people_dressed_alike_are_not_guessed_between():
    p = People()
    show(p, 0.0, (1, 100, RED), (2, 300, RED))
    show(p, 1.0)
    assert show(p, 2.0, (3, 100, RED)) == {3: 3}


def test_the_followed_person_keeps_the_number_when_the_selector_finds_them_again():
    p = People()
    assert show(p, 0.0, (1, 100, RED), target=1, keep=True) == {1: 1}
    show(p, 1.0, keep=True)
    assert show(p, 2.0, (2, 100, GREEN), keep=True) == {2: 2}            # looks different, so a new number at first
    assert show(p, 2.1, (2, 100, GREEN), target=2, keep=True) == {2: 1}  # the selector says it is the same person
    assert show(p, 2.2, (2, 100, GREEN), (3, 400, BLUE), target=2, keep=True) == {2: 1, 3: 2}


def test_a_track_not_confirmed_yet_has_no_number():
    p = People()
    frame, tracks = scene((1, 100, RED))
    tracks[0].confirmed = False
    assert p.update(tracks, None, False, frame, 0.0) == {}
