"""Tell one target from another by how it looks.

The tracker knows a target by where it is. That is enough until the target is hidden for
a while or two targets cross, and then position alone cannot say which is which. An
appearance model turns the picture inside a target's box into a short list of numbers (a
signature), and two signatures can be compared: 1.0 means the same look, 0.0 nothing alike.

    HsvHistogram        the colours of the target's upper body; cheap, needs no network
    CallableEmbedding   wraps any function that turns a cropped picture into a vector, such
                        as an image encoder running on the AI HAT (CLIP or a re-identification
                        network). The follow loop does not change when one is plugged in.
"""
from __future__ import annotations

from typing import Callable, Optional, Sequence

import cv2
import numpy as np


def crop_box(frame, box: Sequence[float], x_keep=(0.2, 0.8), y_keep=(0.15, 0.6)):
    """The part of `box` that is mostly the target itself: the middle of the upper body.

    The edges of a person's box are background, and the legs change shape with every step.
    """
    h, w = frame.shape[:2]
    x0, y0, x1, y1 = box
    bw, bh = x1 - x0, y1 - y0
    xa, xb = int(round(x0 + x_keep[0] * bw)), int(round(x0 + x_keep[1] * bw))
    ya, yb = int(round(y0 + y_keep[0] * bh)), int(round(y0 + y_keep[1] * bh))
    xa, xb = max(xa, 0), min(xb, w)
    ya, yb = max(ya, 0), min(yb, h)
    if xb - xa < 4 or yb - ya < 4:
        return None
    return frame[ya:yb, xa:xb]


class HsvHistogram:
    """Colour signature: which hues, how vivid, how bright, and how colourful overall.

    Hue says the most about clothing, but only for coloured cloth: grey, black and white have no
    real hue. So the hue part counts for more the more colourful both targets are, and for
    nothing when either is grey.
    """

    def __init__(self, hue_bins: int = 18, sat_bins: int = 8, val_bins: int = 8):
        self.bins = (hue_bins, sat_bins, val_bins)

    def embed(self, frame, box) -> Optional[np.ndarray]:
        patch = crop_box(frame, box)
        if patch is None:
            return None
        hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
        hue, sat, val = (hsv[:, :, i].ravel() for i in range(3))
        parts = [
            np.histogram(hue, bins=self.bins[0], range=(0, 180), weights=sat.astype(np.float32))[0],
            np.histogram(sat, bins=self.bins[1], range=(0, 256))[0],
            np.histogram(val, bins=self.bins[2], range=(0, 256))[0],
        ]
        colourful = min(float(sat.mean()) / 80.0, 1.0)
        return np.concatenate([p / max(float(p.sum()), 1e-6) for p in parts] + [[colourful]]).astype(np.float32)

    def similarity(self, a: np.ndarray, b: np.ndarray) -> float:
        """1.0 the same look, 0.0 nothing alike."""
        edges = np.cumsum((0,) + self.bins)
        hue, sat, val = (float(np.minimum(a[i:j], b[i:j]).sum()) for i, j in zip(edges[:-1], edges[1:]))
        w_hue = 0.6 * min(float(a[-1]), float(b[-1]))
        return w_hue * hue + (1.0 - w_hue) * (sat + val) / 2.0


class CallableEmbedding:
    """Any picture-to-vector function, compared by the angle between the vectors."""

    def __init__(self, encode: Callable[[np.ndarray], np.ndarray]):
        self.encode = encode

    def embed(self, frame, box) -> Optional[np.ndarray]:
        patch = crop_box(frame, box, x_keep=(0.0, 1.0), y_keep=(0.0, 1.0))
        if patch is None:
            return None
        v = np.asarray(self.encode(patch), dtype=np.float32).ravel()
        n = float(np.linalg.norm(v))
        return v / n if n > 0 else None

    def similarity(self, a: np.ndarray, b: np.ndarray) -> float:
        return float(np.clip((float(a @ b) + 1.0) / 2.0, 0.0, 1.0))


def make_appearance(name: str):
    if name in ("", "none"):
        return None
    if name == "hsv":
        return HsvHistogram()
    raise ValueError(f"unknown appearance model '{name}', choose hsv or none")
