"""The live view: pictures reach a browser, cost nothing when nobody watches, and never run with --live."""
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


def test_a_browser_sees_the_run_and_nothing_is_drawn_without_a_viewer(tmp_path):
    view = LiveView(port=0, host="127.0.0.1")
    try:
        cfg = Config()
        cfg.camera.source = "synthetic"
        cfg.log.dir = str(tmp_path)
        run(cfg, display=False, max_frames=20, live_view=view)
        assert view.number == 0                                  # nobody watching

        url = f"http://127.0.0.1:{view.port}"
        assert b"/stream" in urllib.request.urlopen(url, timeout=5).read()
        stop = threading.Event()

        def keep_running():
            while not stop.is_set():
                run(cfg, display=False, max_frames=50, live_view=view)

        worker = threading.Thread(target=keep_running, daemon=True)
        worker.start()
        with urllib.request.urlopen(url + "/stream", timeout=5) as response:
            pictures = [read_picture(response) for _ in range(3)]
        stop.set()
        worker.join(timeout=10)
        assert all(p.shape == (480, 640, 3) for p in pictures)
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
