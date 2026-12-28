"""Mistakes in a settings file are refused by name before the run starts, not found out in the air."""
import dataclasses
import pathlib

import pytest

from followdrone import app
from followdrone.camera import Intrinsics
from followdrone.config import load_config

CONFIG = pathlib.Path(app.__file__).resolve().parents[1] / "config"


def on_top(tmp_path, text):
    p = tmp_path / "mine.yaml"
    p.write_text(f"extends: {CONFIG / 'pi5.yaml'}\n" + text)
    return p


@pytest.mark.parametrize("text, name", [
    ('behaviour: {search_yaw_rate: "0.5"}', "search_yaw_rate"), ("behaviour:\n  search_yaw_rate: 0,5", "search_yaw_rate"),
    ("behaviour:\n  search_s:", "search_s"), ("behaviour: {min_alt_m: .nan}", "min_alt_m"), ("behaviour: {min_alt_m: -3.0}", "min_alt_m"),
    ("behaviour: {min_alt_m: 25}", "min_alt_m"), ("follow: {min_range_m: 9}", "min_range_m"), ("mavlink: {live: n}", "live"),
    ("mavlink: {live: 1}", "live"), ("camera: {width: 640.0}", "width"), ("camera: {fps: true}", "fps"), ("mavlink: {url: 5760}", "url"),
    ("camera: {sensor_size: 1640}", "sensor_size"), ("follow: {forward: {limit: 2 m/s}}", "limit"),
    ("behaviour: {search_s: 5}\nbehaviour: {search_s: 6}", "behaviour"), ("behaviour:\n  search_s: 5\n  search_s: 6", "search_s")])
def test_bad_setting_is_refused_by_name(tmp_path, text, name):
    with pytest.raises((TypeError, ValueError), match=name):
        load_config(on_top(tmp_path, text))


@pytest.mark.parametrize("path", [None] + sorted(CONFIG.glob("*.yaml")))
def test_shipped_load_and_every_value_may_be_given_again(path, tmp_path):
    cfg = load_config(path)
    assert load_config(path, dataclasses.asdict(cfg)) == cfg
    load_config(path, {"camera": {"source": "file", "path": "a", "sensor_bit_depth": 0}, "detector": {"type": "yolo", "yolo": {"model": "m"}},
        "mavlink": {"url": "COM7", "live": True}, "log": {"video": True, "dir": "x", "csv": True}, })
    on = load_config(on_top(tmp_path, "camera: {focus_dioptres: null, sensor_size: null, fps: 25.5}\nfollow: {target_depression_deg: 10}"))
    assert on.camera.focus_dioptres is None


@pytest.mark.parametrize("word", ["true", "yes"])
def test_live_in_a_settings_file_is_not_enough(tmp_path, monkeypatch, word):
    p = str(on_top(tmp_path, f"mavlink: {{live: {word}}}"))
    ran = []
    monkeypatch.setattr(app, "run", lambda cfg, **k: ran.append(cfg.mavlink.live) or app.RunStats())
    monkeypatch.setattr(app.signal, "signal", lambda *a: None)
    assert app.main(["--config", p, "--mavlink", "x"]) == 2 and ran == []
    assert app.main(["--config", p, "--mavlink", "x", "--live"]) == 0 and ran == [True]
    assert app.main(["--config", str(CONFIG / "pi5.yaml"), "--mavlink", "x"]) == 0 and ran == [True, False]


@pytest.mark.parametrize("size, ok", [((640, 480), True), ((320, 240), False), ((1280, 960), False), ((800, 600), False), ((640, 360), False)])
def test_lens_numbers_for_another_picture_size_are_refused(size, ok):
    c = load_config(CONFIG / "pi5.yaml", {"camera": {"width": size[0], "height": size[1]}}).camera
    if ok:
        assert Intrinsics.from_config(c, 320, 240).fx == pytest.approx(379.47/2)
    else:
        with pytest.raises(ValueError, match="calibrate"):
            Intrinsics.from_config(c)
