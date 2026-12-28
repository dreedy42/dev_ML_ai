"""Find the targets in one frame.

Every detector has the same two methods:
    detect_all(frame) -> list of Detection, best first
    detect(frame)     -> the best Detection, or None

    aruco   a printed marker; exact, gives range, the one to start with
    color   blobs of one colour; simple, good for a bright ball or jacket
    person  OpenCV's built-in pedestrian detector (HOG); slow and needs no model file
    yolo    a YOLOv8 network in ONNX format, run by OpenCV; a real person detector on a
            PC or the Pi's CPU.
    hailo_yolo  the same kind of network compiled for the AI HAT+ 2 (.hef), run on the chip.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional

import cv2
import numpy as np

from .camera import Intrinsics
from .config import DetectorConfig


def aruco_dictionary(name: str):
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


def aruco_marker_image(dictionary, marker_id: int, pixels: int):
    """Draw a marker. OpenCV renamed this function in 4.7; Debian still ships the old name."""
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(dictionary, marker_id, pixels)
    return cv2.aruco.drawMarker(dictionary, marker_id, pixels)


def aruco_finder(dictionary):
    """Return find(gray) -> (corners, ids) for whichever ArUco API this OpenCV has."""
    if hasattr(cv2.aruco, "ArucoDetector"):                      # OpenCV 4.7 and later
        detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        return lambda gray: detector.detectMarkers(gray)[:2]
    params = cv2.aruco.DetectorParameters_create()               # OpenCV 4.5 / 4.6
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)[:2]


@dataclass
class Detection:
    cx: float                       # centre, pixels
    cy: float
    w: float                        # size, pixels
    h: float
    confidence: float = 1.0
    range_m: Optional[float] = None  # distance to the target when the detector can estimate it
    label: str = ""
    weak: bool = False               # too unsure to start a track, good enough to continue one


class _Base:
    intr: Optional[Intrinsics] = None    # the lens at the size the pictures really have; app.run keeps it current

    def detect_all(self, frame) -> List[Detection]:
        raise NotImplementedError

    def detect(self, frame) -> Optional[Detection]:
        found = self.detect_all(frame)
        return found[0] if found else None


def non_max_suppression(boxes, scores, iou: float) -> List[int]:
    """Indices of the boxes to keep when several boxes cover the same thing. Boxes are (x, y, w, h)."""
    if len(boxes) == 0:
        return []
    keep = cv2.dnn.NMSBoxes([list(map(float, b)) for b in boxes], list(map(float, scores)), 0.0, iou)
    return sorted((int(i) for i in np.ravel(keep)), key=lambda i: -float(scores[i]))


class ArucoDetector(_Base):
    def __init__(self, cfg: DetectorConfig, intr: Intrinsics):
        a = cfg.aruco
        self.find = aruco_finder(aruco_dictionary(a.dictionary))
        self.marker_id = a.marker_id
        self.marker_size_m = a.marker_size_m
        self.intr = intr

    def detect_all(self, frame) -> List[Detection]:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        corners, ids = self.find(gray)
        if ids is None:
            return []
        found = []
        for quad, marker_id in zip(corners, ids.flatten()):
            if int(marker_id) != self.marker_id:
                continue
            pts = quad.reshape(4, 2)
            cx, cy = pts.mean(axis=0)
            sides = np.linalg.norm(pts - np.roll(pts, -1, axis=0), axis=1)
            side_px = float(sides.mean())
            w = float(pts[:, 0].max() - pts[:, 0].min())
            h = float(pts[:, 1].max() - pts[:, 1].min())
            # pinhole model: an object of known size looks smaller in proportion to distance
            range_m = self._range(pts, side_px)
            found.append(Detection(float(cx), float(cy), w, h, 1.0, range_m, f"marker {self.marker_id}"))
        return sorted(found, key=lambda d: -d.w * d.h)

    def _range(self, pts, side_px: float) -> Optional[float]:
        """Metres along the line of sight. The board's pose, so that a slanted view or the lens does not make it look far."""
        if side_px <= 1:
            return None
        s, i = self.marker_size_m / 2.0, self.intr
        board = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]])
        try:
            ok, _turn, place = cv2.solvePnP(board, pts.astype(np.float64), i.K, np.array(i.dist) if i.dist else None,
                                            flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error:
            ok = False
        distance = float(np.linalg.norm(place)) if ok else math.nan
        return distance if math.isfinite(distance) else i.fx * self.marker_size_m / side_px


class ColorDetector(_Base):
    def __init__(self, cfg: DetectorConfig, intr: Intrinsics):
        c = cfg.color
        self.low = np.array(c.hsv_low, dtype=np.uint8)
        self.high = np.array(c.hsv_high, dtype=np.uint8)
        self.min_area = c.min_area_px
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self.max_blobs = 4

    def detect_all(self, frame) -> List[Detection]:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.low, self.high)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)     # drop speckle
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        found = []
        for c in sorted(contours, key=cv2.contourArea, reverse=True)[:self.max_blobs]:
            area = cv2.contourArea(c)
            if area < self.min_area:
                break
            x, y, w, h = cv2.boundingRect(c)
            fill = area / float(w * h)                                  # 1.0 for a filled box
            found.append(Detection(x + w / 2.0, y + h / 2.0, float(w), float(h), float(min(fill, 1.0)), None, "colour"))
        return found


class PersonDetector(_Base):
    def __init__(self, cfg: DetectorConfig, intr: Intrinsics):
        p = cfg.person
        if not hasattr(cv2, "HOGDescriptor"):
            raise ValueError("this OpenCV has no built-in person detector (version 5 dropped it): "
                             "use yolo, or pip install 'opencv-python<5'")
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.scale, self.stride, self.min_h = p.scale, p.stride, p.min_height_px
        self.person_height_m = p.person_height_m
        self.intr = intr

    def detect_all(self, frame) -> List[Detection]:
        boxes, weights = self.hog.detectMultiScale(
            frame, winStride=(self.stride, self.stride), padding=(8, 8), scale=self.scale)
        weights = np.ravel(weights)
        tall = [i for i, b in enumerate(boxes) if b[3] >= self.min_h]
        keep = non_max_suppression([boxes[i] for i in tall], [weights[i] for i in tall], 0.45)
        found = []
        for k in keep:
            x, y, w, h = boxes[tall[k]]
            # the HOG box is looser than the person (about 1.25 times taller), so this range is rough
            range_m = self.intr.fy * self.person_height_m * 1.25 / float(h)
            found.append(Detection(x + w / 2.0, y + h / 2.0, float(w), float(h), float(weights[tall[k]]), range_m, "person"))
        return found


def letterbox(frame, size: int, rgb: bool = False):
    """Scale the frame to fit a size x size square, padding the rest. Returns (image, scale, pad_x, pad_y).

    YOLO was trained on square pictures. Squashing a 640 x 480 frame into a square would make
    people look fatter than they are, so the frame is shrunk whole and grey bars fill the rest.
    decode_yolov8 uses the scale and the bars to put the boxes back on the original frame.
    rgb: also swap OpenCV's B, G, R to R, G, B, straight into the result, which saves a copy.
    """
    h, w = frame.shape[:2]
    scale = min(size / float(w), size / float(h))
    nw, nh = int(round(w * scale)), int(round(h * scale))
    pad_x, pad_y = (size - nw) // 2, (size - nh) // 2
    out = np.full((size, size, 3), 114, dtype=np.uint8)
    small = frame if (nw, nh) == (w, h) else cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_LINEAR)
    inside = out[pad_y:pad_y + nh, pad_x:pad_x + nw]
    if rgb:
        cv2.cvtColor(small, cv2.COLOR_BGR2RGB, dst=inside)
    else:
        inside[:] = small
    return out, scale, pad_x, pad_y


def decode_yolov8(output, conf: float, iou: float, class_id: int, scale: float, pad_x: float, pad_y: float):
    """Boxes of one class from a YOLOv8 output of shape (1, 4 + classes, anchors), in frame pixels.

    Returns a list of (cx, cy, w, h, score), best first.
    """
    # The network makes a guess at each of 8,400 places ("anchors") in the picture. For each it
    # gives 4 numbers for the box (centre x, centre y, width, height) and one score per class
    # (80 classes: person, bicycle, car, ...). Rows are those numbers, columns the anchors.
    out = np.asarray(output)
    out = out[0] if out.ndim == 3 else out
    if out.shape[0] > out.shape[1]:
        out = out.T                                  # some exports put the anchors first
    scores = out[4 + class_id]                       # the score for the one class wanted
    idx = np.nonzero(scores >= conf)[0]              # keep the anchors that are sure enough
    if idx.size == 0:
        return []
    cx, cy, w, h = (out[i, idx] for i in range(4))
    cx = (cx - pad_x) / scale                        # undo the letterbox: back to frame pixels
    cy = (cy - pad_y) / scale
    w, h = w / scale, h / scale
    boxes = np.stack([cx - w / 2, cy - h / 2, w, h], axis=1)
    keep = non_max_suppression(boxes, scores[idx], iou)    # one box per person, not ten overlapping ones
    return [(float(cx[k]), float(cy[k]), float(w[k]), float(h[k]), float(scores[idx][k])) for k in keep]


class YoloDetector(_Base):
    """YOLOv8 in ONNX format through OpenCV's DNN module.

    Get a model with:  pip install ultralytics  then  yolo export model=yolov8n.pt format=onnx imgsz=640
    and point detector.yolo.model at the .onnx file.
    """

    def __init__(self, cfg: DetectorConfig, intr: Intrinsics):
        y = cfg.yolo
        if not y.model:
            raise ValueError("detector.yolo.model must point at a YOLOv8 .onnx file")
        self.net = cv2.dnn.readNetFromONNX(y.model)
        self.size, self.conf, self.iou, self.class_id = y.input_size, y.conf, y.iou, y.class_id
        self.low_conf = min(y.low_conf, y.conf)
        self.person_height_m = cfg.person.person_height_m
        self.intr = intr

    def detect_all(self, frame) -> List[Detection]:
        img, scale, px, py = letterbox(frame, self.size)
        self.net.setInput(cv2.dnn.blobFromImage(img, 1 / 255.0, (self.size, self.size), swapRB=True))
        boxes = decode_yolov8(self.net.forward(), self.low_conf, self.iou, self.class_id, scale, px, py)
        return [Detection(cx, cy, w, h, score, self.intr.fy * self.person_height_m / max(h, 1.0), "person",
                          score < self.conf) for cx, cy, w, h, score in boxes]


def decode_hailo_nms(output, class_id: int, conf: float, size: int, scale: float, pad_x: float, pad_y: float):
    """Boxes of one class from a Hailo YOLO network with NMS built in, in frame pixels.

    Hailo's YOLO networks from the model zoo do the "one box per person" step (NMS) on the chip
    and hand back, for each class, a list of boxes as [y_min, x_min, y_max, x_max, score], with
    the corners as fractions (0..1) of the square input picture. HailoRT returns that either as a
    list with one (N, 5) array per class, or as one flat float array laid out class after class,
    each class starting with its box count (yolov8m_h10.hef gives 40,080 numbers: 80 classes,
    room for 100 boxes each). Both are handled here. Person is class 0, the first in the array.

    Returns a list of (cx, cy, w, h, score), best first.
    """
    boxes = _hailo_class_boxes(output, class_id)
    found = []
    for y0, x0, y1, x1, score in boxes:
        if score < conf:
            continue
        # fractions of the square input -> input pixels -> undo the letterbox -> frame pixels
        fx0, fx1 = (x0 * size - pad_x) / scale, (x1 * size - pad_x) / scale
        fy0, fy1 = (y0 * size - pad_y) / scale, (y1 * size - pad_y) / scale
        found.append(((fx0 + fx1) / 2.0, (fy0 + fy1) / 2.0, fx1 - fx0, fy1 - fy0, float(score)))
    return sorted(found, key=lambda b: -b[4])


def _hailo_class_boxes(output, class_id: int) -> np.ndarray:
    """The (N, 5) boxes of one class from either layout HailoRT uses."""
    if isinstance(output, dict):                 # {output name: data}; YOLO with NMS has one output
        output = next(iter(output.values()))
    if isinstance(output, (list, tuple)):
        if len(output) == 1 and isinstance(output[0], (list, tuple)):
            output = output[0]                   # a batch of one
        if class_id >= len(output):
            return np.zeros((0, 5), np.float32)
        return np.asarray(output[class_id], dtype=np.float32).reshape(-1, 5)
    flat = np.asarray(output, dtype=np.float32).ravel()
    i, c = 0, 0
    while i < flat.size:                         # [count, count x 5 numbers] for each class in turn
        n = int(flat[i])
        if c == class_id:
            return flat[i + 1:i + 1 + 5 * n].reshape(-1, 5)
        i += 1 + 5 * n
        c += 1
    return np.zeros((0, 5), np.float32)


class HailoYoloDetector(_Base):
    """YOLO compiled for the AI HAT+ 2 (a .hef file), with NMS done on the chip.

    The same job as YoloDetector with far less work for the Pi's CPU: the CPU only letterboxes
    the picture and reads back a short list of boxes. Point detector.yolo.model at
    the .hef (for example /usr/share/hailo-models/yolov8m_h10.hef on the Pi). input_size,
    conf and class_id mean the same as for the ONNX version; iou is set when the .hef is compiled.
    """

    def __init__(self, cfg: DetectorConfig, intr: Intrinsics, network=None, timeout_ms: int = 1000):
        y = cfg.yolo
        if network is None:
            if not y.model.endswith(".hef"):
                raise ValueError("detector.yolo.model must point at a YOLO .hef file for hailo_yolo")
            from .hailo import HailoNetwork          # only on the Pi
            network = HailoNetwork(y.model, timeout_ms, setting="detector.yolo.model")
        self.net = network
        h, w = self.net.input_shape[:2]
        if h != w:
            raise ValueError(f"expected a square network input, got {self.net.input_shape}")
        self.size = int(h)
        self.conf, self.class_id = y.conf, y.class_id
        self.low_conf = min(y.low_conf, y.conf)
        self.person_height_m = cfg.person.person_height_m
        self.intr = intr

    def detect_all(self, frame) -> List[Detection]:
        img, scale, px, py = letterbox(frame, self.size, rgb=True)
        out = self.net.run(img)
        boxes = decode_hailo_nms(out, self.class_id, self.low_conf, self.size, scale, px, py)
        return [Detection(cx, cy, w, h, score, self.intr.fy * self.person_height_m / max(h, 1.0), "person",
                          score < self.conf) for cx, cy, w, h, score in boxes]


DETECTORS = {"aruco": ArucoDetector, "color": ColorDetector, "person": PersonDetector, "yolo": YoloDetector,
             "hailo_yolo": HailoYoloDetector}


def make_detector(cfg: DetectorConfig, intr: Intrinsics, hailo_timeout_ms: int = 1000):
    if cfg.type not in DETECTORS:
        raise ValueError(f"unknown detector '{cfg.type}', choose from {sorted(DETECTORS)}")
    if cfg.type == "hailo_yolo":
        return HailoYoloDetector(cfg, intr, timeout_ms=hailo_timeout_ms)
    return DETECTORS[cfg.type](cfg, intr)
