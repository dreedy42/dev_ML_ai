"""The live page in flight: a program of its own, which the follow loop never waits for."""
import json
import signal
import struct
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("fcntl")                    # the page beside the follow program is for the Pi, not for Windows

from followdrone.app import main, run
from followdrone.config import Config
from followdrone.shelf import CameraClaim, Shelf
from followdrone.stream import LiveView

HERE = Path(__file__).resolve().parents[1]


@pytest.fixture(autouse=True)
def folder(tmp_path, monkeypatch):
    monkeypatch.setenv("FOLLOWDRONE_SHARED", str(tmp_path))
    return tmp_path


def config(tmp_path):
    cfg = Config()
    cfg.camera.source = "synthetic"
    cfg.log.dir = str(tmp_path / "logs")
    return cfg


def read_live(response):
    n, size = struct.unpack(">II", response.read(8))
    numbers = json.loads(response.read(n))
    return response.read(size), numbers


def start(*args):
    return subprocess.Popen([sys.executable, "-m", *args], cwd=HERE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def test_nothing_is_copied_while_nobody_watches(tmp_path):
    shelf = Shelf()
    run(config(tmp_path), display=False, max_frames=20, shelf=shelf)
    assert shelf.get(0) is None
    shelf.ask()
    run(config(tmp_path), display=False, max_frames=20, shelf=shelf)
    number, picture, numbers = Shelf().get(0)               # as the other program sees it
    assert number >= 1 and picture.shape == (480, 640, 3) and numbers["w"] == 640


def test_the_page_gets_the_very_picture_and_numbers_that_were_left():
    shelf, page = Shelf(), Shelf()
    last = 0
    for i in range(1, 6):
        shelf.put(np.full((48, 64, 3), i, np.uint8)[:, ::-1], {"i": i})
        last, picture, numbers = page.get(last)
        assert (picture == i).all() and numbers == {"i": i}
        assert page.get(last) is None


def test_a_fault_in_the_sharing_does_not_end_the_run(tmp_path, capsys):
    shelf = Shelf()
    shelf.ask()

    def broken(*_):
        raise OSError("gone")
    shelf.put = broken
    assert run(config(tmp_path), display=False, max_frames=20, shelf=shelf).frames == 20
    assert capsys.readouterr().err.count("for the live page failed") == 1
    assert shelf.watched() and not shelf.due()               # it waits before trying again


def test_following_starts_without_the_page(monkeypatch, tmp_path, capsys):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("FOLLOWDRONE_SHARED", str(tmp_path / "missing"))
    assert main(["--source", "synthetic", "--no-display", "--share", "--max-frames", "5"]) == 0
    assert "goes on without it" in capsys.readouterr().err


def test_the_picture_is_there_before_following_and_following_takes_the_camera(tmp_path):
    settings = tmp_path / "s.yaml"
    settings.write_text(f"camera: {{source: synthetic}}\nlog: {{dir: {tmp_path / 'logs'}}}\n")
    page = start("followdrone.page", "--config", str(settings), "--port", "0")
    follow = None
    try:
        port = int(page.stdout.readline().split()[-1])
        time.sleep(0.5)
        assert not (tmp_path / "camera").read_bytes()       # nobody watches, so nobody has the camera
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/live", timeout=15) as viewer:
            assert read_live(viewer)[1]["state"] == "WAITING"
            looking = int((tmp_path / "camera").read_bytes())
            follow = start("followdrone.app", "--config", str(settings), "--no-display", "--share")
            end, state = time.monotonic() + 15, "WAITING"
            while state == "WAITING" and time.monotonic() < end:
                state = read_live(viewer)[1]["state"]
            assert state != "WAITING"                       # the same viewer now sees the follow program
            assert not Path(f"/proc/{looking}").exists()
            page.send_signal(signal.SIGKILL)                # the page crashes: following goes on, and ends as usual
            page.wait()
            time.sleep(1.5)
            assert follow.poll() is None
            follow.send_signal(signal.SIGTERM)
            assert follow.wait(10) == 0
    finally:
        for p in (page, follow):
            if p is not None:
                p.kill()
                p.wait()


def test_a_look_that_hangs_is_ended_and_a_stranger_is_left_alone(tmp_path):
    hangs = ("import fcntl, os, signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); "
             f"fd = os.open({str(tmp_path / 'camera')!r}, os.O_RDWR | os.O_CREAT); fcntl.flock(fd, fcntl.LOCK_EX); "
             "os.write(fd, str(os.getpid()).encode()); print('ready', flush=True); time.sleep(60)")
    for extra, ended in ((["--look"], True), ([], False)):
        (tmp_path / "camera").unlink(missing_ok=True)
        p = subprocess.Popen([sys.executable, "-c", hangs, *extra], stdout=subprocess.PIPE)
        try:
            p.stdout.readline()
            t = time.monotonic()
            assert CameraClaim().take(polite_s=0.3, most_s=1.5) is ended
            assert time.monotonic() - t < 2.0
            assert (p.poll() is not None) is ended
        finally:
            p.kill()
            p.wait()


def test_only_the_home_network_may_watch():
    view = LiveView(port=0, host="127.0.0.1", allow=["192.168.1.0/24"])
    try:
        assert view.may_watch("192.168.1.20") and view.may_watch("127.0.0.1")
        assert not view.may_watch("192.168.2.20") and not view.may_watch("10.0.0.5") and not view.may_watch("8.8.8.8")
    finally:
        view.close()


def test_the_page_gets_pictures_for_the_whole_flight_whoever_is_flying(tmp_path):
    from followdrone.mavlink_io import DryRunVehicle
    from followdrone.shelf import FPS
    shelf, modes, missed = Shelf(), [], []

    class Flown(DryRunVehicle):
        """The pilot hands over (GUIDED) and takes back (LOITER) every 20 pictures."""
        n = 0

        def poll(self):
            self.n += 1
            self.mode = "GUIDED" if self.n // 20 % 2 else "LOITER"

    flown = Flown()

    def look(*_):
        shelf.ask()
        shelf.t_put -= 1 / FPS                  # as if the next picture came a whole period later
        new = shelf.get(0)
        if new is not None:
            modes.append(new[2]["vehicle"]["mode"])
            missed.append(new[0] != len(modes))

    run(config(tmp_path), display=False, max_frames=200, shelf=shelf, vehicle=flown, on_frame=look)
    assert len(modes) >= 198 and not any(missed)
    assert sum(a != b for a, b in zip(modes, modes[1:])) == 9 + (len(modes) == 200)
