"""Settings for the whole pipeline, loaded from a YAML file.

Every value has a default here, so a YAML file only needs the values it changes.
"""
from __future__ import annotations

import dataclasses
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml


@dataclass
class CameraConfig:
    source: str = "webcam"          # webcam | file | synthetic | gstreamer
    index: int = 0                  # webcam number
    path: str = ""                  # video file, for source: file
    pipeline: str = ""              # GStreamer pipeline, for source: gstreamer
    width: int = 640
    height: int = 480
    fps: float = 30.0
    hfov_deg: float = 62.0          # horizontal field of view; replace with a calibration
    synthetic_target: str = "aruco"  # aruco | ball


@dataclass
class ArucoConfig:
    dictionary: str = "DICT_4X4_50"
    marker_id: int = 0
    marker_size_m: float = 0.15     # printed black square, edge to edge


@dataclass
class ColorConfig:
    hsv_low: list = field(default_factory=lambda: [5, 120, 120])     # orange
    hsv_high: list = field(default_factory=lambda: [20, 255, 255])
    min_area_px: int = 300


@dataclass
class PersonConfig:
    scale: float = 1.05
    stride: int = 8
    min_height_px: int = 80
    person_height_m: float = 1.7    # used for a rough range estimate


@dataclass
class DetectorConfig:
    type: str = "aruco"             # aruco | color | person
    aruco: ArucoConfig = field(default_factory=ArucoConfig)
    color: ColorConfig = field(default_factory=ColorConfig)
    person: PersonConfig = field(default_factory=PersonConfig)


@dataclass
class TrackerConfig:
    process_noise: float = 400.0    # px/s^2, how hard the target can accelerate
    measurement_noise: float = 4.0  # px, detector jitter
    max_coast_s: float = 0.7        # keep predicting this long after losing the target
    size_smoothing: float = 0.4     # 0..1, higher follows size changes faster


@dataclass
class PidConfig:
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    limit: float = 1.0              # output is clamped to +/- limit
    deadband: float = 0.0           # errors smaller than this are treated as zero


@dataclass
class FollowConfig:
    target_range_m: float = 3.0         # hold this distance when a range is available
    target_height_frac: float = 0.35    # otherwise hold the target at this fraction of frame height
    # yaw: error is horizontal offset (-1..1), output is rad/s
    yaw: PidConfig = field(default_factory=lambda: PidConfig(kp=1.2, ki=0.0, kd=0.15, limit=1.0, deadband=0.03))
    # climb: error is vertical offset (-1..1), output is m/s, positive down
    climb: PidConfig = field(default_factory=lambda: PidConfig(kp=0.8, ki=0.0, kd=0.05, limit=0.5, deadband=0.05))
    # forward: error is metres (or a size ratio), output is m/s
    forward: PidConfig = field(default_factory=lambda: PidConfig(kp=0.6, ki=0.05, kd=0.1, limit=1.0, deadband=0.1))


@dataclass
class MavlinkConfig:
    url: str = "udp:127.0.0.1:14550"    # SITL default; on the drone use the serial port
    baud: int = 921600
    live: bool = False                  # False: commands are computed and logged, never sent
    rate_hz: float = 20.0


@dataclass
class LogConfig:
    dir: str = "logs"
    csv: bool = True
    video: bool = False


@dataclass
class Config:
    camera: CameraConfig = field(default_factory=CameraConfig)
    detector: DetectorConfig = field(default_factory=DetectorConfig)
    tracker: TrackerConfig = field(default_factory=TrackerConfig)
    follow: FollowConfig = field(default_factory=FollowConfig)
    mavlink: MavlinkConfig = field(default_factory=MavlinkConfig)
    log: LogConfig = field(default_factory=LogConfig)


def _apply(obj: Any, values: dict, where: str = "") -> None:
    """Copy a nested dict onto a nested dataclass, rejecting names that do not exist."""
    names = {f.name for f in dataclasses.fields(obj)}
    for key, value in values.items():
        if key not in names:
            raise KeyError(f"unknown setting '{where}{key}'")
        current = getattr(obj, key)
        if dataclasses.is_dataclass(current):
            if not isinstance(value, dict):
                raise TypeError(f"'{where}{key}' must be a block of settings")
            _apply(current, value, f"{where}{key}.")
        else:
            setattr(obj, key, value)


def load_config(path: str | Path | None = None, overrides: dict | None = None) -> Config:
    """Defaults, then the YAML file if given, then any overrides (for command-line flags)."""
    cfg = Config()
    if path:
        text = Path(path).read_text(encoding="utf-8")
        _apply(cfg, yaml.safe_load(text) or {})
    if overrides:
        _apply(cfg, overrides)
    return cfg
