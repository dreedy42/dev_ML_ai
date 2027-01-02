"""Settings for the whole pipeline, loaded from a YAML file.

Every value has a default here, so a YAML file only needs the values it changes.
"""
from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import yaml


@dataclass
class CameraConfig:
    source: str = "webcam"          # webcam | file | synthetic | gstreamer | picamera2
    index: int = 0                  # webcam number
    path: str = ""                  # video file, for source: file
    pipeline: str = ""              # GStreamer pipeline, for source: gstreamer
    width: int = 640
    height: int = 480
    fps: float = 30.0
    hfov_deg: float = 62.0          # horizontal field of view; used until the camera is calibrated
    fx: float = 0.0                 # calibrated focal lengths and centre, in pixels at this resolution;
    fy: float = 0.0                 # leave at 0 to work them out from hfov_deg
    cx: float = 0.0
    cy: float = 0.0
    dist: list = field(default_factory=list)   # lens distortion k1, k2, p1, p2, k3 from the calibration
    tilt_down_deg: float = 0.0      # how far the camera points below the drone's nose
    focus_dioptres: Optional[float] = None     # picamera2 only: lock the focus (1 / distance in metres,
                                               # 0 = infinity). None leaves autofocus alone
    rotation: int = 0               # picamera2 only: 180 when the camera is mounted upside down, else 0
    sensor_size: Optional[list] = None  # picamera2 only: the sensor mode to read, [width, height]. None lets
                                        # picamera2 choose, which for 640 x 480 is a crop of the middle
    sensor_bit_depth: int = 0       # picamera2 only: 8 reads the IMX219's binned mode about twice as fast; 0: automatic
    view_size: Optional[list] = None    # picamera2 only: also deliver a bigger picture, [width, height], for the live page.
                                        # The follow code keeps using width x height. --stream asks for sensor_size
    synthetic_target: str = "aruco"  # aruco | ball
    lens_shading: bool = True       # picamera2 only: the stock correction for the Raspberry Pi's own lens. With another
                                    # lens it tints the picture pink towards the edges: then false
    read_timeout_s: float = 0.2     # picamera2 only: wait this long for a picture before calling it missed
    start_timeout_s: float = 10.0   # a live camera may take this long to send its first picture
    dropout_s: float = 1.0          # a live camera that sends no picture for this long ends the run;
                                    # shorter gaps are waited out with the drone told to hold still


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
class YoloConfig:
    model: str = ""                 # path to a YOLOv8 .onnx file
    input_size: int = 640           # the size the model was exported at
    conf: float = 0.4               # lowest score kept
    low_conf: float = 0.2           # boxes between this and conf only keep an existing track alive (ByteTrack's idea).
                                    # Hailo's own models drop everything under 0.2 on the chip
    iou: float = 0.5                # boxes overlapping more than this are one target
    class_id: int = 0               # 0 is "person" in the COCO classes YOLOv8 is trained on


@dataclass
class DetectorConfig:
    type: str = "aruco"             # aruco | color | person | yolo | hailo_yolo
                                    # hailo_yolo: YOLO on the AI HAT+ 2; yolo.model is then a .hef file
    aruco: ArucoConfig = field(default_factory=ArucoConfig)
    color: ColorConfig = field(default_factory=ColorConfig)
    person: PersonConfig = field(default_factory=PersonConfig)
    yolo: YoloConfig = field(default_factory=YoloConfig)


@dataclass
class TrackerConfig:
    process_noise: float = 400.0    # px/s^2, how hard the target can accelerate
    measurement_noise: float = 4.0  # px, detector jitter
    max_coast_s: float = 0.7        # keep predicting this long after losing the target
    size_smoothing: float = 0.4     # 0..1, higher follows size changes faster
    gate: float = 1.5               # a detection can join a track this many box sizes from its prediction
    weak_overlap: float = 0.5       # an unsure detection must overlap its track's prediction by this much
    confirm_hits: int = 3           # detections needed before a new track counts as real
    max_tracks: int = 16


@dataclass
class SelectorConfig:
    policy: str = "centre"          # first lock: centre | largest
    lock_after_s: float = 0.3       # a track must be this old before it can be locked
    reacquire_s: float = 8.0        # keep looking for the same target this long after losing it
    appearance: str = "hsv"         # hsv | clip | none: how a lost target is recognised again
                                    # (clip runs CLIP's image encoder on the AI HAT+ 2; see the hailo block)
    judge: str = "none"             # none | vlm: who settles a tie between two look-alikes
                                    # (vlm asks a vision-language model on the AI HAT+ 2; bench only, refused with --live)
    min_similarity: float = 0.6     # appearance match needed to take a target back (0..1)
    reacquire_checks: int = 3       # it must look right this many times running
    margin: float = 0.08            # the best candidate must beat the next one by this much
    template_rate: float = 0.05     # how fast the stored appearance follows the target
    reacquire_speed: float = 1.5    # m/s: how fast a lost person may have moved. Somebody farther from where the target
                                    # was last seen than that allows is somebody else. 0 turns the check off
    reacquire_gate: float = 2.0     # with no appearance model: box sizes from where it was last seen
    audit_s: float = 0.7            # a locked track that stops looking like the target for this long is dropped
    audit_slack: float = 0.1        # how far below min_similarity the locked track may fall before that counts
    # but not while the track runs on unbroken with nobody near it: then the light has changed, not the person
    steady_s: float = 0.2           # it must still look as it did this long ago: the camera changes its brightness in about
                                    # 0.3 s, and somebody passing in front changes the look faster. 0 turns this off
    steady_similarity: float = 0.5  # by at least this much (0..1). The camera's own changes went down to 0.51
    steady_grow: float = 1.5        # and not be this many times taller or shorter than then
    steady_widen: float = 2.0       # nor this many times wider or narrower: arms and turning round alone gave up to 1.8
    reid: str = "none"              # none | hailo: a re-identification network in the background, on top of the colour
                                    # check (see reid.py and hailo.reid_model). NOT FLOWN
    # The limits are for repvgg_a0_person_reid_512 with reid.even_out, and must be set again for another network. They were
    # set on an indoor video of two people in dark shirts, and checked on 88 others 54 pixels high (three looks each):
    # 75 % of those coming back reach reid_take, and 5 % of the others.
    reid_same: float = 0.84         # likeness from which it is the target (-1..1)
    reid_other: float = 0.5         # and up to which it is somebody else. Between the two the colour check decides alone,
    reid_take: float = 0.76         # but after a loss nobody below this is taken back: waiting is safer than a wrong person
    reid_colour_share: float = 0.0  # 0..1: how much of that likeness is the colour check's
    reid_votes: int = 3             # looks needed to be certain of the target again, or to let somebody ruled out back in
    reid_drop_votes: int = 3        # looks needed to let go of the one being followed. 0: never
    reid_keep: float = 0.72         # while it is not certain who is being followed, they are let go below this
    reid_wait_s: float = 0.0        # after giving up (reacquire_s) the drone holds still, and only a person re-ID is certain
                                    # of is still followed again, until this long after the loss. 0: never
    reid_lead: float = 0.1          # of two people who could both be the target, one must be this much more alike
    reid_min_views: int = 3         # no verdict before this many views of the target have been kept
    reid_max_views: int = 12
    reid_learn_s: float = 1.0       # time between views to keep
    reid_doubt_s: float = 0.1       # time between looks at the same person while there is doubt
    reid_min_height_px: int = 30    # a smaller person is not looked at: about 21 m away
    reid_min_light: float = 25.0    # nor a darker picture (0..255): in the dark everybody looks the same to the network


@dataclass
class PidConfig:
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    limit: float = 1.0              # output is clamped to +/- limit
    deadband: float = 0.0           # errors smaller than this are treated as zero
    d_filter_s: float = 0.08        # smoothing time of the derivative; 0 turns the smoothing off
    slew: float = 0.0               # largest change of the output per second; 0 means no limit


@dataclass
class ChaseConfig:
    """A fast chase that slows down as the gap closes. Off while near_limit is 0: then only forward.limit counts.

    gap is how much farther away than target_range_m the target may be, counted from the nearest it can be.
    """
    near_limit: float = 0.0         # m/s forward at the wanted distance; forward.limit is the most at any distance
    limit_per_m: float = 0.5        # m/s more for every metre of gap
    calm_limit: float = 0.0         # m/s: no faster than this while the gap is below calm_gap_m, and calm_per_m more for every
    calm_gap_m: float = 4.0         # metre beyond that: really fast only after somebody who is getting away. 0: off
    calm_per_m: float = 0.3
    closing_limit: float = 0.8      # m/s: the most the drone may gain on the target at the wanted distance. A target
                                    # that comes back at the drone uses this up, and the drone backs away
    closing_per_m: float = 0.35     # m/s more for every metre of gap
    back_limit: float = 0.0         # m/s backward; 0 means forward.limit
    back_near: float = 0.0          # m/s backward at the wanted distance, when that is less than back_limit; 0 means no less
    back_per_m: float = 0.5         # m/s more for every metre the target is nearer than that
    turn_accel: float = 6.0         # m/s2: how hard the target is taken to stop or turn when watching for that.
                                    # Higher notices it sooner, and brakes for noise more often
    brake: float = 0.0              # m/s2 for slowing down and backing away; 0 means forward.slew


@dataclass
class FollowConfig:
    target_range_m: float = 8.0         # hold this distance along the ground when a range is available
    min_range_m: float = 4.0            # never move towards the target inside this distance
    person_height_m: float = 1.7        # used with the drone's height to check a person's distance
    target_height_frac: float = 0.35    # with no range: hold the target at this fraction of frame height
    target_depression_deg: Optional[float] = None   # keep the target this far below the horizon;
                                                    # None means the camera's own tilt (image centre in level flight)
    hold_altitude: bool = False         # True: never climb or descend, the flight controller keeps the height
    feed_forward: float = 1.0           # 0..1: how much of the target's own estimated motion to match directly
    pace_slack: float = 0.0             # m/s. Above 0 the target's speed comes from the size of its box, and may differ this
                                        # much from what the angle to the head says; see FollowController._pace. 0: head only
    pace_check_accel: float = 0.8       # m/s2: how quickly that check by the head may change
    coast_fade_s: float = 0.7           # while the target is briefly unseen, the forward speed fades to zero over this
    chase: ChaseConfig = field(default_factory=ChaseConfig)
    # yaw: error is the target's bearing in radians (+ right), output is rad/s
    yaw: PidConfig = field(default_factory=lambda: PidConfig(kp=2.0, ki=0.0, kd=0.25, limit=1.0, deadband=0.015))
    # climb: error is radians below the wanted sight line, output is m/s, positive down
    climb: PidConfig = field(default_factory=lambda: PidConfig(kp=1.5, ki=0.0, kd=0.1, limit=0.5, deadband=0.02))
    # forward: error is metres, output is m/s
    forward: PidConfig = field(default_factory=lambda: PidConfig(
        kp=0.5, ki=0.0, kd=0.15, limit=3.0, deadband=0.3, d_filter_s=0.2, slew=2.0))


@dataclass
class BehaviourConfig:
    search_s: float = 8.0               # after losing the target, turn and look for this long
    search_yaw_rate: float = 0.5        # rad/s while looking
    search_turn_deg: float = 360.0      # turn no farther than this while looking, then hold still
    search_ahead_deg: float = 20.0      # a target lost within this angle of straight ahead is waited for first,
    search_wait_s: float = 1.5          # for this long, before turning to look elsewhere
    min_alt_m: float = 2.5              # never descend below this height above the take-off point
    floor_climb_rate: float = 0.0       # m/s: climb back this fast when a gust has pushed the drone to the floor. 0: off
    floor_margin_m: float = 0.3         # start climbing back this far above the floor
    max_alt_m: float = 30.0             # never climb above this
    battery_min_pct: float = 20.0       # stop following below this; the pilot brings it home. 0: off
    battery_min_v: float = 0.0          # the same, by pack voltage. 0: off
    battery_low_s: float = 5.0          # the voltage must stay low this long: hard throttle dips it briefly
    relock_on_guided: bool = True       # entering GUIDED picks the target afresh


@dataclass
class HeightConfig:
    """The camera's check on the height reading, see height.py."""
    min_seen_m: float = 0.0             # climb back while it is lower than this above the person's feet. 0: only watch
    climb_rate: float = 0.3             # m/s
    max_climb_m: float = 2.0            # no more than this each time the pilot hands over
    window_s: float = 8.0               # it goes by the middle value of this long
    warn_m: float = 1.0                 # say so, once, when the reading is this much higher than what the camera sees


@dataclass
class MavlinkConfig:
    url: str = "udp:127.0.0.1:14550"    # SITL default; on the drone use the serial port
    baud: int = 921600
    live: bool = False                  # False: commands are computed and logged, never sent
    rate_hz: float = 30.0               # most commands per second; one per camera frame at 30 fps
    telemetry_hz: float = 20.0          # how often to ask the flight controller for attitude and height
    heartbeat_timeout_s: float = 2.5    # no heartbeat for this long: stop sending
    stall_stop_s: float = 0.3           # no new command for this long while flying: a second thread sends zero speed.
                                        # 0 turns it off. GUID_TIMEOUT on the flight controller stays the last resort
    height_timeout_s: float = 1.0       # a height or speed older than this counts as missing: hold still


@dataclass
class HailoConfig:
    """The models that run on the AI HAT+ 2 (Hailo-10H). Only read when a setting above asks for them."""
    clip_model: str = ""            # CLIP image encoder .hef, for selector.appearance: clip
    clip_projection: str = ""       # optional .npy matrix applied to the encoder's output; usually not needed
    clip_every_n: int = 3           # run CLIP on every Nth frame only; the frames between reuse the decision
    vlm_model: str = ""             # vision-language model .hef, for selector.judge: vlm
    vlm_max_age_s: float = 3.0      # an answer older than this is thrown away: the scene has moved on
    vlm_min_interval_s: float = 1.0 # never ask the VLM more often than this
    vlm_max_tokens: int = 8         # the answer is one number; a short limit keeps it quick
    reid_model: str = ""            # re-identification .hef, for selector.reid: hailo
    timeout_ms: int = 200           # longest wait for one YOLO or CLIP inference (about 30 ms); no command goes out meanwhile


@dataclass
class LogConfig:
    dir: str = "logs"
    csv: bool = True
    video: bool = False
    box: bool = True                # the flight logger (blackbox.py): what the Pi was doing, to explain a freeze


@dataclass
class Config:
    camera: CameraConfig = field(default_factory=CameraConfig)
    detector: DetectorConfig = field(default_factory=DetectorConfig)
    tracker: TrackerConfig = field(default_factory=TrackerConfig)
    selector: SelectorConfig = field(default_factory=SelectorConfig)
    follow: FollowConfig = field(default_factory=FollowConfig)
    behaviour: BehaviourConfig = field(default_factory=BehaviourConfig)
    height: HeightConfig = field(default_factory=HeightConfig)
    mavlink: MavlinkConfig = field(default_factory=MavlinkConfig)
    hailo: HailoConfig = field(default_factory=HailoConfig)
    log: LogConfig = field(default_factory=LogConfig)
    bench: bool = False             # True: for the bench only, refused together with --live


def _apply(obj: Any, values: dict, where: str = "") -> None:
    """Copy a nested dict onto a nested dataclass, rejecting names that do not exist."""
    names = {f.name: f.type for f in dataclasses.fields(obj)}
    for key, value in values.items():
        if key not in names:
            raise KeyError(f"unknown setting '{where}{key}'")
        current = getattr(obj, key)
        if dataclasses.is_dataclass(current):
            if not isinstance(value, dict):
                raise TypeError(f"'{where}{key}' must be a block of settings")
            _apply(current, value, f"{where}{key}.")
        elif not _fits(names[key], value):
            raise TypeError(f"'{where}{key}' must be {names[key]}, not {value!r}")
        else:
            setattr(obj, key, value)


def _fits(kind: str, value: Any) -> bool:
    """kind is the setting's annotation as text, such as "float" or "Optional[list]"."""
    if kind.startswith("Optional["):
        return value is None or _fits(kind[9:-1], value)
    if isinstance(value, bool) or kind == "bool":       # Python counts True as the number 1
        return isinstance(value, bool) and kind == "bool"
    if kind == "float":
        return isinstance(value, (int, float)) and math.isfinite(value)
    return isinstance(value, {"int": int, "str": str, "list": (list, tuple)}[kind])


class _Loader(yaml.SafeLoader):
    """PyYAML keeps the last of two equal keys without a word: refuse them instead."""

    def construct_mapping(self, node, deep=False):
        keys = [k.value for k, _ in node.value]
        twice = sorted({k for k in keys if keys.count(k) > 1})
        if twice:
            raise ValueError(f"{', '.join(twice)} is given twice in one block{node.start_mark}")
        return super().construct_mapping(node, deep)


def _read(path: Path, cfg: Config, seen: tuple = ()) -> None:
    """Apply one YAML file. A file may start from another with `extends: other.yaml`
    (relative to itself); the other file is applied first, then this one on top."""
    path = Path(path).resolve()
    if path in seen:
        raise ValueError(f"config files extend each other in a loop: {path}")
    values = yaml.load(path.read_text(encoding="utf-8"), Loader=_Loader) or {}
    base = values.pop("extends", None)
    if base:
        _read(path.parent / base, cfg, seen + (path,))
    _apply(cfg, values)


def load_config(path: str | Path | None = None, overrides: dict | None = None) -> Config:
    """Defaults, then the YAML file if given, then any overrides (for command-line flags)."""
    cfg = Config()
    if path:
        _read(Path(path), cfg)
    if overrides:
        _apply(cfg, overrides)
    b, f = cfg.behaviour, cfg.follow
    if not 0 < b.min_alt_m < b.max_alt_m:
        raise ValueError("behaviour.min_alt_m must be above 0 and below behaviour.max_alt_m")
    if not 0 < f.min_range_m <= f.target_range_m:
        raise ValueError("follow.min_range_m must be above 0 and not above follow.target_range_m")
    return cfg
