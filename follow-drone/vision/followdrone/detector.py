"""Find the target in one frame.

Three detectors share one interface, detect(frame) -> Detection or None:
    aruco   a printed marker; exact, gives range, the one to start with
    color   the largest blob of one colour; simple, good for a bright ball or jacket
    person  OpenCV's built-in pedestrian detector; slow, a stand-in until a neural
            network detector is added for the Radxa
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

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


class ArucoDetector:
    def __init__(self, cfg: DetectorConfig, intr: Intrinsics):
        a = cfg.aruco
        self.find = aruco_finder(aruco_dictionary(a.dictionary))
        self.marker_id = a.marker_id
        self.marker_size_m = a.marker_size_m
        self.fx = intr.fx

    def detect(self, frame) -> Optional[Detection]:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        corners, ids = self.find(gray)
        if ids is None:
            return None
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
            range_m = self.fx * self.marker_size_m / side_px if side_px > 1 else None
            return Detection(float(cx), float(cy), w, h, 1.0, range_m, f"marker {self.marker_id}")
        return None


class ColorDetector:
    def __init__(self, cfg: DetectorConfig, intr: Intrinsics):
        c = cfg.color
        self.low = np.array(c.hsv_low, dtype=np.uint8)
        self.high = np.array(c.hsv_high, dtype=np.uint8)
        self.min_area = c.min_area_px
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def detect(self, frame) -> Optional[Detection]:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.low, self.high)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)     # drop speckle
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        best = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(best)
        if area < self.min_area:
            return None
        x, y, w, h = cv2.boundingRect(best)
        fill = area / float(w * h)                                      # 1.0 for a filled box
        return Detection(x + w / 2.0, y + h / 2.0, float(w), float(h), float(min(fill, 1.0)), None, "colour")


class PersonDetector:
    def __init__(self, cfg: DetectorConfig, intr: Intrinsics):
        p = cfg.person
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.scale, self.stride, self.min_h = p.scale, p.stride, p.min_height_px
        self.person_height_m = p.person_height_m
        self.fy = intr.fy

    def detect(self, frame) -> Optional[Detection]:
        boxes, weights = self.hog.detectMultiScale(
            frame, winStride=(self.stride, self.stride), padding=(8, 8), scale=self.scale)
        best, best_weight = None, 0.0
        for (x, y, w, h), weight in zip(boxes, np.ravel(weights)):
            if h >= self.min_h and weight > best_weight:
                best, best_weight = (x, y, w, h), float(weight)
        if best is None:
            return None
        x, y, w, h = best
        # the box is looser than the person, so this range is a rough guide only
        range_m = self.fy * self.person_height_m / float(h)
        return Detection(x + w / 2.0, y + h / 2.0, float(w), float(h), best_weight, range_m, "person")


DETECTORS = {"aruco": ArucoDetector, "color": ColorDetector, "person": PersonDetector}


def make_detector(cfg: DetectorConfig, intr: Intrinsics):
    if cfg.type not in DETECTORS:
        raise ValueError(f"unknown detector '{cfg.type}', choose from {sorted(DETECTORS)}")
    return DETECTORS[cfg.type](cfg, intr)
