"""Settle a tie between look-alikes by asking a vision-language model.

For the bench only: app.py refuses it with --live, because HailoRT can still hold up the whole program
while an answer starts (see hailo.HailoVlm).

The selector asks for help only in one case: the target was lost, and now two or more people
look equally like it, so the appearance model cannot say which one it is. A vision-language
model (VLM) can look at the pictures the way a person would ("same jacket, same backpack") and
answer. But it takes seconds to answer, and the loop runs every 33 ms. So:

    1. While the target is locked and in clear view, `observe` keeps a recent picture of it
       (the reference). A VLM needs a picture; the appearance model's vector is not one.
    2. When the selector calls the judge with a tie, the judge starts a question in the
       background and answers None at once. The selector already treats None as "do not
       guess, keep looking", which is the safe thing to do while waiting.
    3. Each later call checks whether the answer has arrived. If it has, is fresh (younger
       than max_age_s), and names a track that still exists, the judge returns that track's
       number and the selector locks on to it.

The question is one picture made of four panels: T, the reference, and up to three candidates
numbered 1 to 3. The model answers with a number, or 0 when it is not sure.

    AsyncJudge   the logic above; takes any generate(image_rgb, prompt) -> text function
    compose      builds the four-panel picture
    parse_answer reads the number out of the model's reply
    make_judge   the judge named in the settings (none or vlm)
"""
from __future__ import annotations

import re
import time
from concurrent.futures import Future, ThreadPoolExecutor
from typing import Callable, List, Optional

import cv2
import numpy as np

from .appearance import crop_box

PROMPT = ("This picture has four panels. The top-left panel, marked T, shows the person being followed. "
          "The other panels are numbered 1, 2 and 3; an empty grey panel has nobody in it. "
          "Which numbered panel shows the same person as T? "
          "Answer with only the number, or 0 if none of them is that person or you are not sure.")

MAX_CANDIDATES = 3
GREY = 114


def _fit(img: np.ndarray, tile: int) -> np.ndarray:
    """Shrink a crop to fit a tile x tile square without squashing it, grey around it."""
    out = np.full((tile, tile, 3), GREY, np.uint8)
    if img is None or img.size == 0:
        return out
    h, w = img.shape[:2]
    s = min(tile / float(w), tile / float(h))
    nw, nh = max(int(round(w * s)), 1), max(int(round(h * s)), 1)
    x, y = (tile - nw) // 2, (tile - nh) // 2
    out[y:y + nh, x:x + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA)
    return out


def compose(reference: np.ndarray, crops: List[np.ndarray], tile: int = 168) -> np.ndarray:
    """Four panels in a 2 x 2 grid (B, G, R): T top-left, then candidates 1, 2, 3."""
    panels = [_fit(reference, tile)] + [_fit(c, tile) for c in crops[:MAX_CANDIDATES]]
    while len(panels) < 4:
        panels.append(np.full((tile, tile, 3), GREY, np.uint8))
    for panel, label in zip(panels, ["T", "1", "2", "3"]):
        cv2.rectangle(panel, (0, 0), (30, 30), (0, 0, 0), -1)
        cv2.putText(panel, label, (6, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.rectangle(panel, (0, 0), (tile - 1, tile - 1), (255, 255, 255), 2)
    return np.vstack([np.hstack(panels[:2]), np.hstack(panels[2:])])


def parse_answer(text: str, n: int) -> Optional[int]:
    """The panel the model picked, as an index into the candidates (0-based), or None."""
    # only a bare number counts: "none of the 3 panels" must not become panel 3
    m = re.fullmatch(r"\W*(?:the\s+)?(?:answer\s*(?:is\s*)?:?\s*)?(?:panel\s*)?(\d+)\W*", str(text), re.I)
    if m is None or "-" in str(text):
        return None
    k = int(m.group(1))
    return k - 1 if 1 <= k <= n else None


class _Now:
    """Runs a job at once, in the calling thread. For tests and for checking the logic."""

    def submit(self, fn, *args):
        f = Future()
        try:
            f.set_result(fn(*args))
        except Exception as e:          # the judge must never take the loop down
            f.set_exception(e)
        return f

    def shutdown(self, wait=False):
        pass


class AsyncJudge:
    def __init__(self, generate: Callable[[np.ndarray, str], str], max_age_s: float = 3.0,
                 min_interval_s: float = 1.0, observe_every_s: float = 0.5,
                 clock: Callable[[], float] = time.monotonic, executor=None):
        self.generate = generate
        self.max_age_s = max_age_s
        self.min_interval_s = min_interval_s
        self.observe_every_s = observe_every_s
        self.clock = clock
        self.executor = executor or ThreadPoolExecutor(max_workers=1, thread_name_prefix="vlm-judge")
        self.asked = self.answered = self.used = self.discarded = self.failed = 0
        self.last_reply = ""
        self.reset()

    # ------------------------------------------------------------------ the reference picture
    def reset(self):
        """Forget the target (a new lock is starting) and any question still running."""
        self.reference: Optional[np.ndarray] = None
        self._observed_at = -1e9
        self._job: Optional[Future] = None
        self._job_ids: List[int] = []
        self._job_at = 0.0
        self._last_ask = -1e9

    def observe(self, frame, track, status: str, t: float) -> None:
        """Keep a recent clear picture of the locked target. Call once per frame."""
        if frame is None or track is None or status != "locked" or track.coasting:
            return
        if t - self._observed_at < self.observe_every_s:
            return
        patch = crop_box(frame, track.box, x_keep=(0.0, 1.0), y_keep=(0.0, 1.0))
        if patch is not None:
            self.reference = patch.copy()
            self._observed_at = t

    # ------------------------------------------------------------------ the selector's hook
    def __call__(self, frame, candidates, template) -> Optional[int]:
        now = self.clock()
        ids = {k.id for k in candidates}

        if self._job is not None and self._job.done():
            job, job_ids, asked_at = self._job, self._job_ids, self._job_at
            self._job = None
            pick = None
            try:
                pick = job.result()
                self.answered += 1
            except Exception:
                self.failed += 1
            if pick is not None and now - asked_at <= self.max_age_s and job_ids[pick] in ids:
                self.used += 1
                return job_ids[pick]
            if pick is not None:
                self.discarded += 1          # too old, or that person has gone

        if self._job is None and self.reference is not None and frame is not None \
                and now - self._last_ask >= self.min_interval_s:
            chosen = list(candidates)[:MAX_CANDIDATES]
            crops = []
            for k in chosen:
                patch = crop_box(frame, k.box, x_keep=(0.0, 1.0), y_keep=(0.0, 1.0))
                crops.append(None if patch is None else patch.copy())
            self._job_ids = [k.id for k in chosen]
            self._job_at = self._last_ask = now
            self.asked += 1
            self._job = self.executor.submit(self._ask, self.reference.copy(), crops)
        return None

    def _ask(self, reference, crops) -> Optional[int]:
        """Runs in the background: build the picture, ask, read the number."""
        picture = compose(reference, crops)
        reply = self.generate(np.ascontiguousarray(picture[:, :, ::-1]), PROMPT)   # the model wants R, G, B
        self.last_reply = str(reply)
        return parse_answer(reply, len(crops))

    def close(self):
        self.executor.shutdown(wait=False)

    def summary(self) -> str:
        return (f"VLM judge: asked {self.asked}, answered {self.answered}, used {self.used}, "
                f"discarded {self.discarded}, failed {self.failed}")


def make_judge(name: str, hailo=None, generate: Optional[Callable[[np.ndarray, str], str]] = None):
    """The judge named in selector.judge, or None. generate can replace the VLM (the tests do)."""
    if name in ("", "none"):
        return None
    if name != "vlm":
        raise ValueError(f"unknown judge '{name}', choose vlm or none")
    if generate is None:
        if hailo is None or not hailo.vlm_model:
            raise ValueError("selector.judge: vlm needs hailo.vlm_model, a vision-language model .hef")
        from .hailo import HailoVlm                 # only on the Pi
        generate = HailoVlm(hailo.vlm_model, hailo.vlm_max_tokens).generate
    kw = {}
    if hailo is not None:
        kw = dict(max_age_s=hailo.vlm_max_age_s, min_interval_s=hailo.vlm_min_interval_s)
    return AsyncJudge(generate, **kw)
