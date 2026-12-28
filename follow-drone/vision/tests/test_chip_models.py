"""The colour fingerprint's red seam, and the vision-language model on the AI HAT."""
import sys
import time
import types
from pathlib import Path

import numpy as np
import pytest

from followdrone import app
from followdrone.appearance import HsvHistogram
from followdrone.hailo import HailoVlm

PI5_HAILO = str(Path(__file__).resolve().parents[1] / "config" / "pi5_hailo.yaml")


def test_red_clothes_still_match_after_a_small_shift_of_colour():
    look, box = HsvHistogram(), (0, 0, 100, 200)
    red = np.full((200, 100, 3), (40, 40, 190), np.uint8)
    bluer = np.full((200, 100, 3), (46, 36, 190), np.uint8)          # hue goes from 0 to 178
    assert look.similarity(look.embed(red, box), look.embed(bluer, box)) > 0.6


class Answer:
    """HailoRT's reply: words that come one by one, with time-outs between them."""
    def __init__(self, words, error):
        self.words, self.error = words, error
        self.generation_status = "GENERATING"

    def __enter__(self):
        return self

    def __exit__(self, *a):
        pass

    def read(self, timeout_ms):
        word = self.words.pop(0) if self.words else None
        if word is None:
            raise self.error()
        if not self.words:
            self.generation_status = "MAX_TOKENS_REACHED"
        return word


def vlm(monkeypatch, words):
    class HailoRTTimeout(Exception):
        pass
    for name in ("hailo_platform", "hailo_platform.pyhailort"):
        monkeypatch.setitem(sys.modules, name, types.ModuleType(name))
    monkeypatch.setitem(sys.modules, "hailo_platform.pyhailort.pyhailort",
                        types.SimpleNamespace(HailoRTTimeout=HailoRTTimeout))
    v = HailoVlm.__new__(HailoVlm)
    v.max_tokens = 8
    v.vlm = types.SimpleNamespace(generate=lambda **k: Answer(words, HailoRTTimeout))
    return v


def test_the_vlm_reply_is_put_together_from_short_reads(monkeypatch):
    assert vlm(monkeypatch, [None, "Panel", None, " 2", "."])._ask([], None) == "Panel 2."


def test_a_vlm_that_never_answers_is_given_up_on(monkeypatch):
    start = time.monotonic()
    with pytest.raises(TimeoutError):
        vlm(monkeypatch, [])._ask([], None, timeout_s=0.1)
    assert time.monotonic() - start < 1.0


def test_the_vlm_is_refused_in_flight(monkeypatch, tmp_path, capsys):
    cfg = tmp_path / "vlm.yaml"
    cfg.write_text(f"extends: {PI5_HAILO}\nselector:\n  judge: vlm\n")
    monkeypatch.setattr(app, "run", lambda *a, **k: pytest.fail("it started"))
    assert app.main(["--config", str(cfg), "--mavlink", "udp:127.0.0.1:1", "--live"]) == 2
    assert "judge" in capsys.readouterr().err
