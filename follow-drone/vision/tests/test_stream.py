"""The live view: pictures reach a browser, cost nothing when nobody watches, and never run with --live."""
import json
import re
import struct
import threading
import time
import urllib.request

import cv2
import numpy as np

from followdrone.app import main, run
from followdrone.config import Config
from followdrone.stream import LiveView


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
        assert (numbers["w"], numbers["h"], numbers["found"]) == (640, 480, 1)
        assert numbers["target"]["id"] == numbers["tracks"][0]["id"] and numbers["target"]["range_m"] > 0
        assert numbers["vehicle"] is None and numbers["sent"] is False      # nothing connected, nothing sent
        end = time.monotonic() + 3
        while view.viewers and time.monotonic() < end:           # the viewer left
            view.show(np.zeros((480, 640, 3), np.uint8))
            time.sleep(0.02)
        assert view.viewers == 0 and not view.wants_frame()
    finally:
        view.close()


def test_the_stream_is_refused_when_commands_are_live(capsys):
    assert main(["--live", "--mavlink", "udp:127.0.0.1:1", "--stream", "--no-display"]) == 2
    assert "bench" in capsys.readouterr().err


def test_two_viewers_share_one_jpeg():
    view = LiveView(port=0, host="127.0.0.1")
    try:
        picture = np.zeros((48, 64, 3), np.uint8)
        first = view._jpeg(picture, 1)
        assert view._jpeg(picture, 1) is first
        assert view._jpeg(picture + 200, 2) != first
    finally:
        view.close()
