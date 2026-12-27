"""Detectors return every candidate; the YOLO output decoder is checked on a made-up network output."""
import numpy as np
import pytest

from followdrone.camera import Intrinsics, SyntheticSource
from followdrone.config import Config
from followdrone.detector import decode_yolov8, letterbox, make_detector, non_max_suppression


def test_colour_detector_returns_each_blob_biggest_first():
    import cv2
    cfg = Config()
    cfg.detector.type = "color"
    frame = np.full((480, 640, 3), 100, np.uint8)
    cv2.circle(frame, (150, 200), 40, (0, 120, 255), -1)
    cv2.circle(frame, (450, 300), 25, (0, 120, 255), -1)
    found = make_detector(cfg.detector, Intrinsics.from_fov(640, 480, 62)).detect_all(frame)
    assert len(found) == 2 and found[0].cx == pytest.approx(150, abs=2) and found[1].cx == pytest.approx(450, abs=2)


def test_detect_returns_the_best_of_detect_all():
    cfg = Config()
    src = SyntheticSource(cfg.camera)
    det = make_detector(cfg.detector, Intrinsics.from_fov(640, 480, 62))
    frame, _ = src.read()
    assert det.detect(frame) == det.detect_all(frame)[0]


def test_non_max_suppression_keeps_one_box_per_object():
    boxes = [(100, 100, 50, 100), (104, 102, 50, 100), (300, 100, 50, 100)]
    keep = non_max_suppression(boxes, [0.6, 0.9, 0.8], 0.5)
    assert keep == [1, 2]


def test_letterbox_and_yolo_decoding_give_boxes_in_frame_pixels():
    frame = np.zeros((480, 640, 3), np.uint8)
    img, scale, px, py = letterbox(frame, 640)
    assert img.shape == (640, 640, 3) and scale == 1.0 and (px, py) == (0, 80)
    # a person at frame (200, 240), 60 x 150 px, seen twice with slightly different boxes, plus a weak car
    out = np.zeros((1, 84, 8400), np.float32)
    out[0, :4, 0] = [200, 240 + py, 60, 150]
    out[0, 4, 0] = 0.92
    out[0, :4, 1] = [203, 242 + py, 62, 148]
    out[0, 4, 1] = 0.85
    out[0, :4, 2] = [500, 300 + py, 120, 80]
    out[0, 4 + 2, 2] = 0.95                     # class 2 is a car: ignored
    boxes = decode_yolov8(out, conf=0.4, iou=0.5, class_id=0, scale=scale, pad_x=px, pad_y=py)
    assert len(boxes) == 1
    cx, cy, w, h, score = boxes[0]
    assert (cx, cy, w, h) == pytest.approx((200, 240, 60, 150)) and score == pytest.approx(0.92)


def test_yolo_detector_needs_a_model_file():
    cfg = Config()
    cfg.detector.type = "yolo"
    with pytest.raises(ValueError):
        make_detector(cfg.detector, Intrinsics.from_fov(640, 480, 62))
