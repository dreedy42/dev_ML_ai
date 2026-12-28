"""Distances through the drone's own calibrated lens, checked against points placed in 3D."""
import math
import pathlib

import numpy as np
import pytest

from followdrone import app
from followdrone.camera import Intrinsics
from followdrone.config import load_config
from followdrone.controller import FollowController
from followdrone.detector import ArucoDetector, HailoYoloDetector
from followdrone.geometry import LEVEL, Attitude, pixel_after_turn, project
from followdrone.tracker import Track

CFG = load_config(pathlib.Path(__file__).parents[1] / "config/pi5.yaml")
LENS = Intrinsics.from_config(CFG.camera)
TILT = CFG.camera.tilt_down_deg


def standing(dist, height, att=LEVEL):
    pts = [project((dist, y, height - z), LENS, TILT, att) for y in (-.25, .25) for z in np.linspace(0, 1.7, 9)]
    (x0, y0), (x1, y1) = np.min(pts, 0), np.max(pts, 0)
    return Track((x0 + x1) / 2, (y0 + y1) / 2, 0, 0, x1 - x0, y1 - y0, LENS.fy * 1.7 / (y1 - y0), False, 1, label="person")


def test_person_seen_from_above_is_not_measured_too_far():
    fc = FollowController(CFG.follow, CFG.camera)
    fc.step(standing(3.6, 3.0), 640, 480, 1 / 30, LEVEL, LENS, alt_m=4.0)
    assert fc.nearest_m < 4.0
    for h in (3, 4, 5, 6):
        for d in (5, 6, 8, 10, 12):
            t = standing(d, h)
            if t.cy + t.h / 2 < 477:
                fc.step(t, 640, 480, 1 / 30, LEVEL, LENS)
                assert fc.ground_range_m == pytest.approx(d, rel=.06), (h, d)


def test_marker_seen_from_above_keeps_its_distance():
    det, s = ArucoDetector(CFG.detector, LENS), .225
    quad = np.array([project(p, LENS, TILT) for p in ((3.5, -s, 3.5 - s), (3.5, s, 3.5 - s), (3.5, s, 3.5 + s), (3.5, -s, 3.5 + s))], np.float32)
    det.find = lambda gray: ([quad[None]], np.array([[0]]))
    assert det.detect_all(np.zeros((480, 640), np.uint8))[0].range_m == pytest.approx(math.hypot(3.5, 3.5), rel=.02)


def test_corner_pixel_stays_put_without_a_turn():
    for px in ((625, 465), (20, 20), (600, 440), (320, 240)):
        assert pixel_after_turn(*px, LENS, TILT, LEVEL, LEVEL) == pytest.approx(px, abs=.01)
        assert math.dist(pixel_after_turn(*px, LENS, TILT, LEVEL, Attitude(.002)), px) < 3


@pytest.mark.parametrize("w, h", [(640, 480), (320, 240), (1280, 960)])
def test_another_picture_size_gives_the_same_distance(monkeypatch, w, h):
    class Chip:
        input_shape = (640, 640, 3)

        def run(self, img):
            half = cfg.camera.fy * 1.7 / 8 / 640 / 2             # as tall as a person 8 m away
            return [np.array([[.5 - half, .45, .5 + half, .55, .9]], np.float32)]

    class Video:
        n = 0

        def read(self):
            self.n += 1
            return (np.zeros((h, w, 3), np.uint8) if self.n < 5 else None), self.n / 30

        def release(self):
            pass

    cfg = load_config(pathlib.Path(__file__).parents[1] / "config/pi5_yolo.yaml")
    cfg.log.csv = False
    monkeypatch.setattr(app, "make_detector", lambda d, intr, *a: HailoYoloDetector(d, intr, network=Chip()))
    seen = []
    app.run(cfg, display=False, source=Video(), on_frame=lambda s, det, trk, cmd: seen.append(det.range_m))
    assert seen == pytest.approx([8.0] * 4, rel=.01)
