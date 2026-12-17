"""Measure the camera: focal length, centre and lens distortion, from pictures of a chessboard.

The follow code turns pixels into angles and marker sizes into distances, and both are only as
good as these numbers. Until the camera is calibrated the code guesses them from the field of
view (camera.hfov_deg), which can be several percent out.

How:
  1. Print a chessboard (scripts/calibrate_camera.py --print-board) and tape it flat to something stiff.
  2. Lock the focus (camera.focus_dioptres) at the distance you will fly at; a camera that
     refocuses changes its focal length.
  3. Take 15 to 30 pictures with the board at different angles and in every part of the frame.
  4. Run the calibration and paste the printed settings into the camera block of the config.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4)


@dataclass
class Calibration:
    fx: float
    fy: float
    cx: float
    cy: float
    dist: List[float]
    rms_px: float           # average distance between where the corners were found and where the model puts them
    views: int
    width: int
    height: int

    def yaml(self) -> str:
        d = ", ".join(f"{v:.6f}" for v in self.dist)
        return (f"camera:\n  width: {self.width}\n  height: {self.height}\n"
                f"  fx: {self.fx:.3f}\n  fy: {self.fy:.3f}\n  cx: {self.cx:.3f}\n  cy: {self.cy:.3f}\n"
                f"  dist: [{d}]\n"
                f"  # {self.views} views, reprojection error {self.rms_px:.3f} px\n")


def board_points(inner: Tuple[int, int], square_m: float) -> np.ndarray:
    """The inner corners of the board in its own plane, metres, in the order OpenCV finds them."""
    cols, rows = inner
    grid = np.zeros((rows * cols, 3), np.float32)
    grid[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_m
    return grid


def find_corners(image, inner: Tuple[int, int]) -> Optional[np.ndarray]:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCorners(gray, inner, flags)
    if not ok:
        return None
    return cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), CRITERIA)


def calibrate(corner_sets: Sequence[np.ndarray], size: Tuple[int, int], inner: Tuple[int, int],
              square_m: float) -> Calibration:
    if len(corner_sets) < 6:
        raise ValueError(f"need at least 6 views of the board, got {len(corner_sets)}")
    obj = [board_points(inner, square_m)] * len(corner_sets)
    rms, K, dist, _r, _t = cv2.calibrateCamera(obj, list(corner_sets), size, None, None, criteria=CRITERIA)
    return Calibration(float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2]),
                       [float(v) for v in np.ravel(dist)[:5]], float(rms), len(corner_sets), size[0], size[1])


def board_image(inner: Tuple[int, int], square_px: int = 80, margin_px: int = 60) -> np.ndarray:
    """A printable chessboard with `inner` inner corners (one more square than corners each way)."""
    cols, rows = inner[0] + 1, inner[1] + 1
    img = np.full((rows * square_px + 2 * margin_px, cols * square_px + 2 * margin_px), 255, np.uint8)
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                y, x = margin_px + r * square_px, margin_px + c * square_px
                img[y:y + square_px, x:x + square_px] = 0
    return img
