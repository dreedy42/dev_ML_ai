"""YOLO on the AI HAT+ 2: reading the chip's boxes back on to the camera frame.

The chip itself is replaced by a stand-in that returns boxes in Hailo's format, so these tests
run anywhere. On the Pi, scripts/check_hailo.py runs the real network.
"""
import importlib.util

import numpy as np
import pytest

from followdrone.camera import Intrinsics
from followdrone.config import DetectorConfig, YoloConfig, load_config
from followdrone.detector import HailoYoloDetector, decode_hailo_nms, letterbox, make_detector

W, H, SIZE = 640, 480, 640
# a 640 x 480 frame letterboxed into 640 x 640: scale 1, 80 px grey bars above and below
SCALE, PAD_X, PAD_Y = 1.0, 0, 80


def hailo_box(x0, y0, x1, y1, score):
    """A box in frame pixels, written the way the chip reports it: y first, fractions of the input."""
    return [(y0 + PAD_Y) / SIZE, (x0 + PAD_X) / SIZE, (y1 + PAD_Y) / SIZE, (x1 + PAD_X) / SIZE, score]


def per_class(person_boxes, n_classes=80):
    out = [np.zeros((0, 5), np.float32) for _ in range(n_classes)]
    out[0] = np.array(person_boxes, np.float32).reshape(-1, 5)
    out[2] = np.array([hailo_box(10, 10, 50, 50, 0.99)], np.float32)     # a car, to be ignored
    return out


def flat(per_class_list):
    parts = []
    for boxes in per_class_list:
        parts.append([len(boxes)])
        parts.append(np.asarray(boxes, np.float32).ravel())
    return np.concatenate([np.asarray(p, np.float32) for p in parts])


def test_letterbox_numbers_used_here_are_right():
    _img, scale, px, py = letterbox(np.zeros((H, W, 3), np.uint8), SIZE)
    assert (scale, px, py) == (SCALE, PAD_X, PAD_Y)


@pytest.mark.parametrize("layout", ["per_class", "flat"])
def test_chip_boxes_come_back_in_frame_pixels_best_first(layout):
    raw = per_class([hailo_box(100, 50, 160, 250, 0.7), hailo_box(400, 100, 440, 220, 0.9)])
    out = raw if layout == "per_class" else flat(raw)
    boxes = decode_hailo_nms(out, class_id=0, conf=0.4, size=SIZE, scale=SCALE, pad_x=PAD_X, pad_y=PAD_Y)
    assert len(boxes) == 2
    (cx, cy, w, h, s), (cx2, cy2, w2, h2, s2) = boxes
    assert s == pytest.approx(0.9) and s2 == pytest.approx(0.7)
    assert (cx, cy, w, h) == pytest.approx((420, 160, 40, 120), abs=1e-3)
    assert (cx2, cy2, w2, h2) == pytest.approx((130, 150, 60, 200), abs=1e-3)


def test_low_scores_and_other_classes_are_dropped():
    raw = per_class([hailo_box(100, 50, 160, 250, 0.3)])
    assert decode_hailo_nms(raw, 0, 0.4, SIZE, SCALE, PAD_X, PAD_Y) == []
    assert decode_hailo_nms(flat(per_class([])), 0, 0.4, SIZE, SCALE, PAD_X, PAD_Y) == []


def test_a_dict_of_outputs_and_a_batch_of_one_are_both_read():
    raw = per_class([hailo_box(100, 50, 160, 250, 0.8)])
    assert len(decode_hailo_nms({"yolov8s/nms": [raw]}, 0, 0.4, SIZE, SCALE, PAD_X, PAD_Y)) == 1


class FakeChip:
    """Stands in for HailoNetwork: remembers what it was given, returns fixed boxes."""
    input_shape = (SIZE, SIZE, 3)

    def __init__(self, boxes):
        self.boxes, self.seen = boxes, []

    def run(self, image):
        self.seen.append(image)
        return {"nms": per_class(self.boxes)}


def test_detector_on_the_chip_returns_people_with_a_rough_range():
    chip = FakeChip([hailo_box(300, 100, 340, 220, 0.85)])
    cfg = DetectorConfig(type="hailo_yolo", yolo=YoloConfig(model="x.hef", conf=0.4))
    det = HailoYoloDetector(cfg, Intrinsics(500, 500, 320, 240), network=chip)
    frame = np.zeros((H, W, 3), np.uint8)
    frame[:, :, 0] = 255                                   # blue in OpenCV's B, G, R order
    (d,) = det.detect_all(frame)
    assert (d.cx, d.cy, d.w, d.h) == pytest.approx((320, 160, 40, 120), abs=1e-3)
    assert d.label == "person" and d.range_m == pytest.approx(500 * 1.7 / 120)
    img = chip.seen[0]
    assert img.shape == (SIZE, SIZE, 3)
    assert img[320, 320, 2] == 255 and img[320, 320, 0] == 0   # the chip got R, G, B


def test_unsure_people_are_passed_on_and_marked():
    chip = FakeChip([hailo_box(300, 100, 340, 220, 0.85), hailo_box(100, 100, 140, 220, 0.3),
                     hailo_box(500, 100, 540, 220, 0.1)])
    cfg = DetectorConfig(type="hailo_yolo", yolo=YoloConfig(model="x.hef", conf=0.4, low_conf=0.2))
    found = HailoYoloDetector(cfg, Intrinsics(500, 500, 320, 240), network=chip).detect_all(np.zeros((H, W, 3), np.uint8))
    assert [(round(d.cx), d.weak) for d in found] == [(320, False), (120, True)]


def test_hailo_yolo_needs_a_hef_file():
    cfg = DetectorConfig(type="hailo_yolo", yolo=YoloConfig(model="yolov8n.onnx"))
    with pytest.raises(ValueError, match=".hef"):
        make_detector(cfg, Intrinsics(500, 500, 320, 240))


@pytest.mark.skipif(importlib.util.find_spec("hailo_platform") is not None, reason="the Hailo library is installed")
def test_without_the_hailo_library_the_error_says_what_to_install(tmp_path):
    hef = tmp_path / "yolov8m_h10.hef"
    hef.write_bytes(b"not a real model")
    cfg = DetectorConfig(type="hailo_yolo", yolo=YoloConfig(model=str(hef)))
    with pytest.raises(ImportError, match="hailo-h10-all"):
        make_detector(cfg, Intrinsics(500, 500, 320, 240))


def test_a_missing_model_file_names_the_setting_before_touching_the_chip(tmp_path):
    cfg = DetectorConfig(type="hailo_yolo", yolo=YoloConfig(model=str(tmp_path / "nope.hef")))
    with pytest.raises(FileNotFoundError, match="detector.yolo.model"):
        make_detector(cfg, Intrinsics(500, 500, 320, 240))


def test_reads_the_flat_layout_of_yolov8m_h10():
    """yolov8m_h10.hef on the Pi returns 40,080 numbers: 80 classes, room for 100 boxes each."""
    out = np.zeros(80 * (1 + 100 * 5), np.float32)
    out[0] = 2                                             # two people
    out[1:6] = hailo_box(100, 50, 160, 250, 0.8)
    out[6:11] = hailo_box(400, 100, 440, 220, 0.6)
    boxes = decode_hailo_nms(out, 0, 0.4, SIZE, SCALE, PAD_X, PAD_Y)
    assert [round(b[0]) for b in boxes] == [130, 420]


def test_the_chip_is_closed_after_everything_on_it(monkeypatch):
    """HailoRT complains if the chip is closed while a network is still loaded on it."""
    import followdrone.hailo as hailo
    order = []

    class Thing:
        def __init__(self, name):
            self.name = name

        def close(self):
            order.append(self.name)

        def release(self):
            order.append(self.name)

    monkeypatch.setattr(hailo, "_vdevice", Thing("chip"))
    monkeypatch.setattr(hailo, "_users", [Thing("yolo"), Thing("clip")])
    hailo.release_vdevice()
    assert order == ["clip", "yolo", "chip"]
    assert hailo._vdevice is None and hailo._users == []


def test_a_config_file_can_extend_another(tmp_path):
    (tmp_path / "base.yaml").write_text("camera:\n  fps: 25\ndetector:\n  type: aruco\n")
    (tmp_path / "ai.yaml").write_text("extends: base.yaml\ndetector:\n  type: hailo_yolo\nhailo:\n  clip_every_n: 5\n")
    cfg = load_config(tmp_path / "ai.yaml")
    assert cfg.camera.fps == 25 and cfg.detector.type == "hailo_yolo" and cfg.hailo.clip_every_n == 5
