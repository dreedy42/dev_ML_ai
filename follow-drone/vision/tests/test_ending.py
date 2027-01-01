"""What must still happen when something breaks: the drone is stopped first, and one bad thing does not end the flight."""
import errno
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import types
from pathlib import Path

import cv2
import numpy as np
import pytest

from followdrone import app, telemetry
from followdrone.appearance import CallableEmbedding
from followdrone.camera import open_source
from followdrone.config import CameraConfig, Config, load_config
from followdrone.controller import Command
from followdrone.hailo import ChipError
from followdrone.mavlink_io import DryRunVehicle
from followdrone.stream import LiveView

ROOT = Path(__file__).resolve().parents[1]


class Recorder(DryRunVehicle):
    def __init__(self):
        super().__init__()
        self.log, self.closed = [], False

    def send(self, cmd):
        self.log.append(cmd)
        return True

    def close(self):
        self.closed = True


def settings(tmp_path, **log):
    cfg = Config()
    cfg.camera.source = "synthetic"
    cfg.log.dir = str(tmp_path)
    for k, v in log.items():
        setattr(cfg.log, k, v)
    return cfg


def broken_chip(monkeypatch, bad):
    real = app.make_detector

    def make(*a):
        det, n = real(*a), iter(range(10 ** 6))
        detect = det.detect_all

        def detect_all(frame):
            if bad(next(n)):
                time.sleep(0.02)
                raise ChipError("timeout")
            return detect(frame)
        det.detect_all = detect_all
        return det
    monkeypatch.setattr(app, "make_detector", make)


def test_one_missed_answer_from_the_chip_is_a_short_stop(tmp_path, monkeypatch, capsys):
    broken_chip(monkeypatch, lambda i: i == 60)
    v = Recorder()
    stats = app.run(settings(tmp_path), display=False, max_frames=100, vehicle=v)
    assert stats.frames == 100 and stats.chip_missed == 1 and len(v.log) == 101
    assert v.log[60].is_zero and "AI HAT" in capsys.readouterr().err


def test_a_dead_chip_ends_the_run_with_the_drone_held_still(tmp_path, monkeypatch):
    broken_chip(monkeypatch, lambda i: i >= 60)
    cfg, v = settings(tmp_path), Recorder()
    cfg.camera.dropout_s = 0.3
    stats = app.run(cfg, display=False, vehicle=v)
    assert stats.frames == 60 and v.closed and len(v.log) > 60 and all(c.is_zero for c in v.log[60:])


def test_a_chip_miss_hands_the_big_picture_back(tmp_path, monkeypatch):
    broken_chip(monkeypatch, lambda i: i % 5 == 4)
    held = []

    class Big:
        def __init__(self): held.append(self)
        def drop(self, wait=False): held.remove(self) if self in held else None
        def take(self): self.drop(); return np.zeros((8, 8, 3), np.uint8)

    cfg = settings(tmp_path)
    source = open_source(cfg.camera)
    read = source.read
    source.read = lambda: (setattr(source, "view", Big()), read())[1]
    view = types.SimpleNamespace(wants_frame=lambda: True, show=lambda big, s: big.drop(), let_go=lambda: None)
    app.run(cfg, display=False, max_frames=20, source=source, live_view=view)
    assert held == []


def test_clip_failing_is_no_opinion_and_is_not_asked_again_at_once():
    asked = []

    def encode(patch):
        asked.append(1)
        raise ChipError("timeout")
    e, frame = CallableEmbedding(encode), np.zeros((480, 640, 3), np.uint8)
    assert [e.embed(frame, (10, 10, 90, 200)) for _ in range(5)] == [None] * 5 and len(asked) == 1


def test_the_vehicle_is_stopped_first_and_every_step_of_closing_runs(tmp_path, monkeypatch):
    done = []
    monkeypatch.setattr(telemetry.RunLog, "close", lambda s: (_ for _ in ()).throw(OSError(errno.ENOSPC, "full")))
    judge = types.SimpleNamespace(observe=lambda *a: None, reset=lambda: None, close=lambda: done.append("judge"),
                                  summary=lambda: (_ for _ in ()).throw(OSError(errno.EIO, "terminal gone")))
    monkeypatch.setattr(app, "make_judge", lambda *a: judge)
    monkeypatch.setattr(cv2, "VideoWriter", lambda *a: types.SimpleNamespace(write=lambda f: None, release=lambda: done.append("video")))
    v = Recorder()
    v.close = lambda: done.append("vehicle")
    app.run(settings(tmp_path, video=True), display=False, max_frames=3, vehicle=v)
    assert done == ["vehicle", "judge", "video"]


def test_a_full_card_does_not_end_the_run(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(telemetry.RunLog, "FLUSH_S", 0.0)
    monkeypatch.setattr(os, "fsync", lambda fd: (_ for _ in ()).throw(OSError(errno.ENOSPC, "No space left on device")))
    assert app.run(settings(tmp_path), display=False, max_frames=50).frames == 50
    assert "the log stopped" in capsys.readouterr().err


def test_a_slow_card_does_not_hold_up_the_loop(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(telemetry.RunLog, "FLUSH_S", 0.2)
    monkeypatch.setattr(os, "fsync", lambda fd: (calls.append(1), time.sleep(0.3)))
    log, worst, end = telemetry.RunLog(str(tmp_path)), 0.0, time.monotonic() + 1.0
    n = 0
    while time.monotonic() < end:
        t0 = time.perf_counter()
        log.write(0.0, None, None, Command(), False, "x", 1.0)
        worst, n = max(worst, time.perf_counter() - t0), n + 1
        time.sleep(0.01)
    log.close()
    assert worst < 0.1 and len(calls) >= 2 and len(log.path.read_text().splitlines()) == n + 1


def test_two_runs_in_the_same_second_keep_both_logs(tmp_path, monkeypatch):
    monkeypatch.setattr(telemetry.time, "strftime", lambda f: "run_20261228_120000")
    for n in (10, 3):
        app.run(settings(tmp_path), display=False, max_frames=n)
    assert sorted(len(p.read_text().splitlines()) for p in tmp_path.glob("*.csv")) == [4, 11]


def test_the_loop_time_counts_drawing_and_saving(tmp_path, monkeypatch):
    draw = app.draw_overlay
    monkeypatch.setattr(app, "draw_overlay", lambda *a: (time.sleep(0.03), draw(*a))[1])
    assert app.run(settings(tmp_path, video=True), display=False, max_frames=20).mean_loop_ms > 28


CHILD = """
import os, signal, sys
sys.path.insert(0, {root!r})
from followdrone import app, mavlink_io
n = [0]
class V(mavlink_io.DryRunVehicle):
    def send(self, cmd):
        n[0] += 1
        if n[0] == 60:
            {act}
        return True
    def close(self):
        open(os.path.join({out!r}, "stopped"), "w").close()
app.open_vehicle = lambda *a: V()
{before}
app.main(["--config", {cfg!r}, "--source", "synthetic", "--no-display", "--record", "--max-frames", "{pictures}"])
"""


def child(tmp_path, act, before="", pictures=4000):
    cfg = tmp_path / "c.yaml"
    cfg.write_text(f"log: {{dir: {tmp_path.as_posix()}}}\n")
    subprocess.run([sys.executable, "-c", CHILD.format(root=str(ROOT), act=act, out=str(tmp_path), cfg=str(cfg), before=before, pictures=pictures)],
                   timeout=60, capture_output=True)
    cap, frames = cv2.VideoCapture(str(next(tmp_path.glob("run_*.avi")))), 0
    while cap.read()[0]:
        frames += 1
    return (tmp_path / "stopped").exists(), frames


@pytest.mark.skipif(not hasattr(signal, "SIGHUP"), reason="no SIGHUP on Windows")
def test_a_lost_terminal_ends_the_run_cleanly_even_when_told_twice(tmp_path):
    twice = "import threading; os.kill(os.getpid(), 1); threading.Timer(0.003, os.kill, (os.getpid(), 1)).start()"
    stopped, frames = child(tmp_path, twice)
    assert stopped and 50 < frames < 100


@pytest.mark.skipif(not hasattr(signal, "SIGHUP"), reason="no SIGHUP on Windows")
def test_nohup_still_works(tmp_path):
    stopped, frames = child(tmp_path, "os.kill(os.getpid(), 1)", "signal.signal(signal.SIGHUP, signal.SIG_IGN)", pictures=300)
    assert stopped and frames > 200         # the signal comes at picture 60, and a run that heeds it ends before 100


@pytest.mark.skipif(not hasattr(signal, "SIGKILL"), reason="no SIGKILL on Windows")
def test_a_video_survives_a_crash(tmp_path):
    _stopped, frames = child(tmp_path, "os.kill(os.getpid(), 9)" )
    assert frames > 30


@pytest.mark.parametrize("name", sorted(p.name for p in (ROOT / "config").glob("pi5*.yaml")))
def test_every_picture_can_have_its_command(name):
    cfg = load_config(ROOT / "config" / name)
    assert 0.8 / cfg.mavlink.rate_hz < 1.0 / cfg.camera.fps


def test_a_video_file_plays_at_its_own_rate(tmp_path):
    w = cv2.VideoWriter(str(tmp_path / "a.avi"), cv2.VideoWriter_fourcc(*"mp4v"), 60, (320, 240))
    for _ in range(5):
        w.write(np.zeros((240, 320, 3), np.uint8))
    w.release()
    src = open_source(CameraConfig(source="file", path=str(tmp_path / "a.avi")))
    assert src.read()[1] == 0.0 and src.read()[1] == pytest.approx(1 / 60)


def test_a_camera_that_froze_can_still_be_closed(monkeypatch):
    """picamera2 runs stop() behind the picture being waited for, so after a freeze stop() never returns; close() does."""
    closed = threading.Event()

    class Job:
        def get_result(self, timeout): raise TimeoutError

    class Cam:
        camera_controls = {}
        create_video_configuration = configure = start = lambda self, *a, **k: None
        capture_request = lambda self, wait: Job()
        stop = lambda self: threading.Event().wait(30)
        close = lambda self: closed.set()
    monkeypatch.setitem(sys.modules, "picamera2", types.SimpleNamespace(Picamera2=Cam))
    src = open_source(CameraConfig(source="picamera2", read_timeout_s=0.01))
    assert src.read()[0] is None
    threading.Thread(target=src.release, daemon=True).start()
    assert closed.wait(2.0)


def test_the_last_viewer_leaves_no_picture_behind():
    view = LiveView(port=0, host="127.0.0.1")
    try:
        dropped = []
        big = types.SimpleNamespace(take=lambda: None, drop=lambda wait=False: dropped.append(1))
        with view.new:
            view.frame, view.number = big, 7
        k = socket.create_connection(("127.0.0.1", view.port))
        k.sendall(b"GET /live HTTP/1.0\r\n\r\n")
        while not view.viewers:
            time.sleep(0.01)
        k.close()
        end = time.monotonic() + 5
        while view.viewers and time.monotonic() < end:
            view.show(np.zeros((480, 640, 3), np.uint8))
            time.sleep(0.02)
        with view.new:
            view.frame = big
        n = len(dropped)
        request = types.SimpleNamespace(send_response=lambda c: (_ for _ in ()).throw(OSError()))
        view._send_pictures(request, "x", view._mjpeg)
        assert view.viewers == 0 and len(dropped) == n + 1
    finally:
        view.close()


def test_a_port_in_use_is_explained(capsys, monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    with socket.socket() as s:
        s.bind(("0.0.0.0", 0))
        s.listen()
        port = str(s.getsockname()[1])
        assert app.main(["--source", "synthetic", "--no-display", "--stream", port]) == 2
    assert port in capsys.readouterr().err
    # in flight too: a port in use stops the run before anything is flown
    with socket.socket() as s:
        s.bind(("0.0.0.0", 0))
        s.listen()
        port = str(s.getsockname()[1])
        assert app.main(["--live", "--mavlink", "tcp:127.0.0.1:1", "--stream", port]) == 2
