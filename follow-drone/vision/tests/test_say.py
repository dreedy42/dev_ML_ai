"""Corrections and notes from the live page: only from a device with the code, only the four kinds, never in the loop's way."""
import json
import threading
import time
import urllib.error
import urllib.request

import pytest

pytest.importorskip("fcntl")

from followdrone.app import run
from followdrone.config import Config
from followdrone.say import NO_ANSWER, TRIES, Code, clean
from followdrone.shelf import Shelf
from followdrone.stream import LiveView

FIX = {"do": "correct", "track": 12, "n": 5}


@pytest.fixture(autouse=True)
def folder(tmp_path, monkeypatch):
    monkeypatch.setenv("FOLLOWDRONE_SHARED", str(tmp_path))
    monkeypatch.setenv("FOLLOWDRONE_CODE", str(tmp_path / "code"))


def post(view, message, code="123456", raw=None, path="/say"):
    request = urllib.request.Request(f"http://127.0.0.1:{view.port}{path}", raw or json.dumps(message).encode(),
                                     {"X-Code": code} if code is not None else {})
    try:
        with urllib.request.urlopen(request, timeout=5) as response:
            return response.status, json.loads(response.read())
    except urllib.error.HTTPError as e:
        text = e.read()
        return e.code, json.loads(text) if text[:1] == b"{" else None


@pytest.mark.parametrize("bad", [
    None, [], "land", {}, {"do": "takeoff"}, {"do": "follow", "n": 5}, {"do": "follow", "n": 5, "confirmed": 1},
    {"do": "correct", "track": "12", "n": 5}, {"do": "correct", "track": True, "n": 5}, {"do": "correct", "track": 1, "n": -1},
    {"do": "correct", "track": 1, "n": 1.5}, {"do": "undo"}, {"do": "note", "text": " \n"}, {"do": "note", "text": 5}])
def test_anything_but_the_four_messages_is_refused(bad):
    assert clean(bad) is None


def test_only_what_belongs_in_a_message_goes_through():
    assert clean({**FIX, "mode": "LAND"}) == FIX
    assert clean({"do": "correct", "track": 0, "n": "new"}) == {"do": "correct", "track": 0, "n": "new"}
    assert clean({"do": "note", "text": "it lost\nme\x00 " + "x" * 500})["text"] == ("it lost me " + "x" * 500)[:200]


def test_a_message_reaches_the_follow_program_only_with_the_code():
    heard = []
    view = LiveView(port=0, host="127.0.0.1", code=Code("123456"), say=lambda m: heard.append(m) or {"ok": True, "id": 1})
    shut = LiveView(port=0, host="127.0.0.1")
    try:
        assert post(view, FIX) == (200, {"ok": True, "id": 1}) and heard == [FIX]
        assert post(view, FIX, code=None)[0] == 401 and post(view, FIX, code="000000")[1]["code"] is True
        assert post(view, {"do": "arm"})[0] == 400 and post(view, None, raw=b"[" * 900)[0] == 400
        assert post(view, None, raw=b"x" * 5000)[0] == 413
        assert post(view, FIX, path="/")[0] == 403
        assert post(shut, FIX)[0] == 403                    # no code set: nobody can send
        assert heard == [FIX]
    finally:
        view.close()
        shut.close()


def test_guessing_the_code_is_slow_and_does_not_lock_out_others(monkeypatch):
    clock = [0.0]
    monkeypatch.setattr("followdrone.say.time.monotonic", lambda: clock[0])
    code = Code("123456")
    for _ in range(TRIES):
        assert code.refuses("000000", "a")
    assert "Wait" in code.refuses("123456", "a") and code.refuses("123456", "b") == ""
    clock[0] += 61
    assert code.refuses("123456", "a") == ""


def test_the_code_is_made_once_and_only_the_user_can_read_it(tmp_path):
    code = Code.kept()
    assert len(code.digits) == 6 and Code.kept().digits == code.digits
    assert (tmp_path / "code").stat().st_mode & 0o777 == 0o600


def config(tmp_path):
    cfg = Config()
    cfg.camera.source = "synthetic"
    cfg.log.dir = str(tmp_path / "logs")
    return cfg


@pytest.mark.parametrize("beside", [True, False])
def test_the_follow_loop_answers_and_survives_a_fault(tmp_path, beside):
    """As in flight, where the page is another program with its own view of the memory, and as on the bench."""
    shelf = Shelf() if beside else None
    view = None if beside else LiveView(port=0, host="127.0.0.1")
    say = Shelf().say if beside else view.say
    answers, stop = [], threading.Event()

    def handle(message):
        if message["do"] == "undo":
            raise KeyError("x")
        return {"ok": True, **message}

    def talk():
        for message in (FIX, {"do": "undo", "id": 1}, {"do": "note", "text": "hé"}):
            answers.append(say(message))
        stop.set()

    try:
        worker = threading.Thread(target=talk)
        worker.start()
        while not stop.is_set():
            assert run(config(tmp_path), display=False, max_frames=30, shelf=shelf, live_view=view, handle=handle).frames == 30
        worker.join()
        assert answers[0] == {"ok": True, **FIX} and answers[2] == {"ok": True, "do": "note", "text": "hé"}
        assert answers[1]["ok"] is False and "KeyError" in answers[1]["why"]
    finally:
        if view is not None:
            view.close()


def test_what_nobody_picked_up_in_time_is_never_done_later(monkeypatch):
    monkeypatch.setattr("followdrone.shelf.WAIT_S", 0.05)
    page, heard = Shelf(), []
    loop = Shelf()
    assert page.say(FIX) == NO_ANSWER
    Shelf().answer(heard.append)                            # a follow program started afterwards
    loop.said_at[0] -= 1.1                                  # a loop that stood still for a second
    loop.answer(heard.append)
    assert heard == []


def test_an_answer_costs_the_loop_next_to_nothing():
    shelf = Shelf()
    start = time.perf_counter()
    for _ in range(10_000):
        shelf.answer(None)
    assert (time.perf_counter() - start) / 10_000 < 50e-6


def test_a_note_from_the_page_is_kept_beside_the_flight_log(tmp_path):
    shelf, answers = Shelf(), []
    worker = threading.Thread(target=lambda: answers.append(Shelf().say({"do": "note", "text": "it lost me"})))

    def begin(*_):
        if not answers and not worker.ident:
            worker.start()
            time.sleep(0.1)
    run(config(tmp_path), display=False, max_frames=60, shelf=shelf, on_frame=begin)
    worker.join()
    assert answers == [{"ok": True}]
    (kept,) = (tmp_path / "logs").glob("*.people.jsonl")
    assert json.loads(kept.read_text().splitlines()[-1])["text"] == "it lost me"
