"""The live view: pictures reach a browser and cost nothing when nobody watches. With --live it is a flight
stream: the small picture, about 10 a second, and none while the follow loop falls behind."""
import json
import re
import struct
import threading
import time
import types
import urllib.request

import cv2
import numpy as np
import pytest

from followdrone.app import main, run
from followdrone.config import Config
from followdrone.detector import Detection
from followdrone.stream import FLIGHT_FPS, LEVELS, FlightGuard, LiveView, Pace, level_period, send_buffer
from followdrone.telemetry import unsure
from followdrone.tracker import MultiTracker


def read_picture(response):
    length = None
    while True:
        line = response.readline().strip()
        if line.lower().startswith(b"content-length:"):
            length = int(line.split(b":")[1])
        elif not line and length is not None:
            return cv2.imdecode(np.frombuffer(response.read(length), np.uint8), cv2.IMREAD_COLOR)


def read_live(response):
    """One picture and its numbers, the way web/live.html takes them apart."""
    n, size = struct.unpack(">II", response.read(8))
    numbers = json.loads(response.read(n))
    return cv2.imdecode(np.frombuffer(response.read(size), np.uint8), cv2.IMREAD_COLOR), numbers


def test_a_browser_sees_the_run_and_nothing_is_drawn_without_a_viewer(tmp_path):
    view = LiveView(port=0, host="127.0.0.1")
    try:
        cfg = Config()
        cfg.camera.source = "synthetic"
        cfg.log.dir = str(tmp_path)
        run(cfg, display=False, max_frames=20, live_view=view)
        assert view.number == 0                                  # nobody watching

        url = f"http://127.0.0.1:{view.port}"
        page = urllib.request.urlopen(url, timeout=5).read().decode()
        assert 'fetch("live"' in page
        assert not re.search(r"(src|href|url\()\W*(https?:)?//", page)        # works with no internet
        assert urllib.request.urlopen(url + "/archivo.woff2", timeout=5).read(4) == b"wOF2"
        stop = threading.Event()

        def keep_running():
            while not stop.is_set():
                run(cfg, display=False, max_frames=50, live_view=view)

        worker = threading.Thread(target=keep_running, daemon=True)
        worker.start()
        with urllib.request.urlopen(url + "/stream", timeout=5) as response:
            pictures = [read_picture(response) for _ in range(3)]
        with urllib.request.urlopen(url + "/live", timeout=5) as response:
            live = [read_live(response) for _ in range(12)]
        stop.set()
        worker.join(timeout=10)
        assert all(p.shape == (480, 640, 3) for p in pictures + [picture for picture, _ in live])
        numbers = next(n for _, n in reversed(live) if n["target"])
        assert (numbers["w"], numbers["h"], len(numbers["tracks"])) == (640, 480, 1)
        assert numbers["target"]["n"] == numbers["tracks"][0]["n"] == 1
        assert numbers["target"]["id"] == numbers["tracks"][0]["id"] and numbers["target"]["range_m"] > 0
        assert numbers["vehicle"] is None and numbers["sent"] is False      # nothing connected, nothing sent
        end = time.monotonic() + 3
        while view.viewers and time.monotonic() < end:           # the viewer left
            view.show(np.zeros((480, 640, 3), np.uint8))
            time.sleep(0.02)
        assert view.viewers == 0 and not view.wants_frame()
    finally:
        view.close()


def test_with_live_the_stream_runs_as_a_flight_stream(monkeypatch, capsys):
    got = {}

    def fake_run(cfg, **kw):
        got.update(cfg=cfg, view=kw["live_view"])
        from followdrone.app import RunStats
        return RunStats()

    monkeypatch.setattr("followdrone.app.run", fake_run)
    assert main(["--live", "--mavlink", "udp:127.0.0.1:1", "--stream", "0", "--no-display"]) == 0
    assert got["view"].period == pytest.approx(1 / FLIGHT_FPS)
    assert got["cfg"].camera.view_size is None              # no big second picture to copy in flight
    assert "pilot watches the drone" in capsys.readouterr().out


def test_the_flight_guard_pauses_the_page_while_the_loop_falls_behind():
    guard = FlightGuard(40.0)
    guard.note(39.0)
    assert guard.allows()
    guard.note(33.0)                                         # below 85 % of the camera's rate
    assert not guard.allows()
    guard.note(36.0)                                         # not yet back above 92 %
    assert not guard.allows()
    guard.note(37.5)
    assert guard.allows() and guard.times_paused == 1


class Watching:
    """A page that always wants a picture, and notes what it was given."""

    def __init__(self):
        self.shown = []

    def wants_frame(self):
        return True

    def show(self, frame, state=None):
        self.shown.append(frame.shape)

    def let_go(self):
        pass


class Blank:
    live = False

    def __init__(self, n):
        self.i, self.n, self.asked_view = -1, n, []

    def read(self):
        self.i += 1
        self.asked_view.append(self.want_view)
        return (None if self.i >= self.n else np.zeros((480, 640, 3), np.uint8)), self.i / 30

    def release(self):
        pass


def flight_run(monkeypatch, detect_s):
    cfg = Config()
    cfg.log.csv = False
    cfg.mavlink.live = True
    cfg.camera.fps = 30.0

    def detect_all(frame):
        time.sleep(detect_s)
        return []

    monkeypatch.setattr("followdrone.app.make_detector", lambda *a: types.SimpleNamespace(detect_all=detect_all))
    view, src = Watching(), Blank(150)
    run(cfg, display=False, source=src, live_view=view)
    return view, src


def test_in_flight_the_page_gets_the_small_picture_while_the_loop_keeps_up(monkeypatch):
    view, src = flight_run(monkeypatch, 0.0)
    assert len(view.shown) >= 140 and set(view.shown) == {(480, 640, 3)}
    assert not any(src.asked_view)                           # the camera is never asked for its big picture


def test_in_flight_a_loop_that_falls_behind_stops_the_page(monkeypatch):
    view, _src = flight_run(monkeypatch, 0.045)              # about 20 pictures a second against a camera at 30
    assert len(view.shown) <= 70                             # only the first two seconds, before the guard looks

def test_two_viewers_share_one_jpeg():
    view = LiveView(port=0, host="127.0.0.1")
    try:
        picture = np.zeros((48, 64, 3), np.uint8)
        first = view._jpeg(picture, 1)
        assert view._jpeg(picture, 1) is first
        assert view._jpeg(picture + 200, 2) != first
        assert view._jpeg(picture, 1) == b""                    # too late: a newer one is out

        class Big:
            taken = dropped = 0

            def take(self):
                self.taken += 1
                return picture + 100

            def drop(self, wait=False):
                self.dropped += 1

        a, b = Big(), Big()
        view.show(a)
        view.show(b)
        assert a.dropped == 1 and b.dropped == 0                # nobody took it, so the camera gets it back
        assert view._jpeg(b, 3) == view._jpeg(b, 3) and view._jpeg(b, 3, 3) and b.taken == 1
        view.let_go()
        assert b.dropped == 1
    finally:
        view.close()


def test_every_picture_of_a_30_a_second_camera_is_shown(monkeypatch):
    view = LiveView(port=0, host="127.0.0.1", fps=30)
    try:
        view.viewers = 1
        clock = [100.0]
        monkeypatch.setattr("followdrone.stream.time.monotonic", lambda: clock[0])
        asked = []
        for i in range(60):
            clock[0] += 1 / 30 + (0.003 if i % 2 else -0.003)        # pictures never come exactly on time
            asked.append(view.wants_frame())
        assert all(asked)
    finally:
        monkeypatch.undo()
        view.close()


@pytest.mark.parametrize("level, least, most", [(0, 26, 31), (4, 13, 16)])
def test_a_viewer_gets_the_full_rate_when_making_the_jpeg_takes_a_while(monkeypatch, level, least, most):
    # the Pi needs several ms for a 1640 x 1232 picture; counting that as waiting skipped every second one
    real = cv2.imencode

    def slow(*args):
        time.sleep(0.01)
        return real(*args)

    monkeypatch.setattr("followdrone.stream.cv2.imencode", slow)
    monkeypatch.setattr(Pace, "sent", lambda self, took, now: setattr(self, "level", level))
    view = LiveView(port=0, host="127.0.0.1", fps=30)
    stop = threading.Event()

    def camera():
        due = time.monotonic()
        while not stop.is_set():
            view.show(np.zeros((48, 64, 3), np.uint8))
            due += 1 / 30
            time.sleep(max(0.0, due - time.monotonic()))

    try:
        threading.Thread(target=camera, daemon=True).start()
        with urllib.request.urlopen(f"http://127.0.0.1:{view.port}/live", timeout=5) as response:
            read_live(response)
            start, count = time.monotonic(), 0
            while time.monotonic() - start < 2.0:
                read_live(response)
                count += 1
        assert least <= count / 2.0 <= most
    finally:
        stop.set()
        view.close()


def test_a_slow_network_gets_smaller_pictures_and_recovers():
    pace, now = Pace(1 / 30, 0.0), 0.0
    for _ in range(200):
        now += 0.25
        pace.sent(0.25, now)
    assert pace.level == len(LEVELS) - 1
    for _ in range(30 * 240):
        now += 1 / 30
        pace.sent(0.001, now)
    assert pace.level == 0


def test_a_weak_signal_gets_fewer_pictures_before_it_gets_the_smallest():
    # 50 ms to send each small picture: 15 a second fits, so it settles there and goes no lower
    pace, now = Pace(1 / 30, 0.0), 0.0
    for _ in range(400):
        now += 0.07
        pace.sent(0.05, now)
    assert LEVELS[pace.level][2] == 15.0
    assert level_period(pace.level, 1 / 30) == pytest.approx(1 / 15)


def test_the_queue_holds_about_two_pictures():
    assert send_buffer(10_000) == 20_000
    assert send_buffer(1_000) == 8 * 1024
    assert send_buffer(200_000) == 128 * 1024


def test_a_person_is_unsure_until_confirmed_and_a_weak_box_elsewhere_stays_unsure():
    tracker = MultiTracker(Config().tracker)
    person, maybe = Detection(200, 200, 60, 160, 0.9), Detection(500, 200, 60, 160, 0.25, weak=True)
    tracks = tracker.update([person, maybe], 0.0)
    assert unsure([person, maybe], tracks) == [person, maybe]
    for i in range(1, 5):
        tracks = tracker.update([person, maybe], i / 30)
    assert unsure([person, maybe], tracks) == [maybe]
    # the network is less sure of a confirmed person for a moment: still the same person
    doubt = Detection(200, 200, 60, 160, 0.25, weak=True)
    assert unsure([doubt], tracker.update([doubt], 5 / 30)) == []


def test_on_the_bench_a_new_person_is_followed_after_the_first_is_lost_for_good(tmp_path):
    """With nothing connected no pilot can hand over again, so the code must not give up for ever."""
    from followdrone.camera import SyntheticSource
    cfg = Config()
    cfg.camera.source = "synthetic"
    cfg.log.dir = str(tmp_path)

    class ComesAndGoes(SyntheticSource):
        def read(self):
            frame, t = super().read()
            return (np.full_like(frame, 120) if 2 < t < 12 else frame), t       # longer than reacquire_s

    locked = []
    run(cfg, display=False, max_frames=450, source=ComesAndGoes(cfg.camera),
        on_frame=lambda source, det, track, cmd: locked.append(track is not None))
    assert locked[50] and not any(locked[100:350]) and all(locked[400:])
