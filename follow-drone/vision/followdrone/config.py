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
    reid_far_s: float = 0.0         # for turning round (behaviour.search_round): once it has given up, somebody is taken back
                                    # wherever they stand, but only if they looked like the target on average over at least
                                    # this many seconds. 0: off, they must stand where the target can have walked to
    reid_far: float = 0.88          # that average has to be this high after reid_far_s, and may be lower the longer it has looked:
    reid_far_long: float = 0.80     # this after reid_far_long_s. One short look at the target is often not good enough, and one
    reid_far_long_s: float = 4.0    # good moment of somebody else is not enough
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
class PlannerConfig:
    """Plans the forward speed a few seconds ahead (planner.py) instead of steering by the distance now."""
    enabled: bool = False           # False: the normal controller. It also takes over whenever the planner fails or is late
    steps: int = 20                 # the plan looks this many steps ahead,
    step_s: float = 0.2             # each this long
    delay_s: float = 0.24           # a command starts to work this much later (0.20 on the drone, 0.28 in ArduPilot's simulator)
    lag_s: float = 0.34             # and the speed then closes the difference with this time constant (both)
    reaction_s: float = 0.8         # how long it takes to notice that somebody has turned round
    person_runs: float = 3.0        # m/s: how fast they may then come at the drone
    still_runs: float = -0.7        # m/s, and how much of it is expected: this plus run_share of their speed, so 0.7 m/s for
    run_share: float = 1.0          # a walker and 2.3 for a runner. More is safer, but the drone then follows from farther off
    runner_s: float = 4.0           # somebody who ran counts as a runner for about this long
    person_turns: float = 6.0       # m/s2: how quickly they get to that speed
    person_stops_s: float = 8.0     # somebody who walks is expected to slow down over about this long. Less trails farther
    turn_slack: float = 0.2         # m/s: how far the quick estimate of their speed may fall below the steady one first
    gap_s: float = 1.0              # jumps of the measured distance are smoothed over about this long
    escape_accel: float = 2.5       # m/s2: how hard it counts on braking and backing away then. Less than it may use
    rush_stops_s: float = 1.5       # the same as person_stops_s for somebody who comes at the drone. Longer backs away farther
    safe_m: float = 5.0             # even if they turn round, they should stay this far away
    safe_weight: float = 200.0      # how much that counts against everything else
    deadband_m: float = 0.15        # no correction for a distance this little off
    distance_weight: float = 1.0    # cost of being off the wanted distance, per m2
    end_weight: float = 3.0         # the same at the end of the plan, as a multiple
    speed_weight: float = 3.0       # cost of flying at another speed than the person, per (m/s)2
    change_weight: float = 0.05      # cost of changing speed, per (m/s2)2
    rho: float = 20.0               # the solver's step sizes and number of steps
    rho_place: float = 4.0
    iterations: int = 50
    late_ms: float = 8.0            # a plan that took longer than this is late. When late_times have piled up (one that
    late_times: int = 5             # is in time takes a quarter off), the normal controller flies until the next hand-over


@dataclass
class PredictConfig:
    """Where the person is going, see predict.py. It is always worked out, for whoever looks for them once they are lost."""
    accel: float = 3.0              # m/s2: how quickly people are taken to change speed
    slow_s: float = 4.0             # out of sight they are taken to slow down over about this long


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
    planner: PlannerConfig = field(default_factory=PlannerConfig)
    predict: PredictConfig = field(default_factory=PredictConfig)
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
    # Turning all the way round to find them again, on the spot. Only while re-ID can still take them back (selector.reid_wait_s),
    # because turning shows it other people too. Off: after search_s it holds still, facing one way
    search_round: bool = False
    search_round_rate: float = 0.5      # rad/s
    search_face_rate: float = 1.0     # rad/s, to face somebody who may be them, or the place where they are predicted to be
    search_near_m: float = 5.0          # lost nearer than this they have probably gone past: turn at once, without search_wait_s
    search_look_s: float = 5.0          # stop and face somebody who may be them for this long, so that re-ID can look
    search_pause_s: float = 3.0         # after each full turn, wait this long where they were lost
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
class ObstacleConfig:
    """Slowing down, stopping and moving aside for walls, trees and other things (obstacles.py)."""
    enabled: bool = False
    act: bool = True                # False: measure and log only, the drone flies as if this were off
    model: str = "models/scdepthv3.hef"     # the depth network for the AI HAT+ 2
    every_n: int = 10               # look on every Nth picture: 10 is three times a second. Each look keeps the chip from
                                    # YOLO for 11 ms, and YOLOv8m leaves about 2 ms per picture to catch up
    margin_m: float = 2.2           # stop with the drone's centre this far away. The propellers reach 0.35 m out, and the
                                    # network can read a near thing 1 m too far
    half_width_m: float = 0.8       # half the width of the path that must be free
    band_m: float = 1.0             # things this far above and below the drone count
    range_m: float = 10.0           # farther than this, what the network says is not worth keeping
    unsure: float = 0.25            # share of a distance that is left open: free is only marked up to this much before it
    brake: float = 1.5              # m/s2 counted on for stopping; the flight controller can do 2.5 (WP_ACC)
    react_s: float = 0.8            # from something coming into view to the drone starting to brake
    blind_speed: float = 0.5        # m/s forward while there is no fresh measurement. 0 when pictures do come but
                                    # show no ground: then it may be right in front of something
    max_age_s: float = 0.7          # a measurement older than this is not fresh
    memory_s: float = 60.0          # forget what has not been seen for this long: the drone's own place drifts
    back_blind_m: float = 2.5       # back away at most this far into what it has neither seen nor flown through: keep 4 m clear
                                    # behind it. Less is safer for the drone, and lets somebody who walks at it get nearer. 0: no limit
    side_m: float = 1.5             # when something stands nearer than this beside the drone, it moves away from it sideways
    side_speed: float = 0.4         # m/s at most, and only over ground it has seen to be free. 0: never
    # How the network squeezes distances together: it reads gain * (distance / height) ** power heights. Measured on
    # 102 outdoor pictures with a laser's truth, 2 m up. NOT measured from 3.5 m or with this camera. 1 and 1: no correction
    squash_gain: float = 1.97
    squash_power: float = 0.4
    # Thin things such as poles fill only part of a cell of the depth picture, and read much too far. This adds so many times what they
    # stand out from their surroundings. Chosen in simulated flights past a 10 cm pole. 0: off. More brakes for nothing more often
    thin_gain: float = 1.0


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
    obstacles: ObstacleConfig = field(default_factory=ObstacleConfig)
    log: LogConfig = field(default_factory=LogConfig)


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
    if b.search_round and (cfg.selector.reid in ("", "none") or cfg.selector.reid_wait_s <= 0 or cfg.selector.reid_far_s <= 0):
        raise ValueError("behaviour.search_round needs selector.reid, selector.reid_wait_s and selector.reid_far_s: turning "
                         "round shows the drone other people too, and only re-ID can refuse them")
    if not 0 < f.min_range_m <= f.target_range_m:
        raise ValueError("follow.min_range_m must be above 0 and not above follow.target_range_m")
    q = f.predict
    if not (q.accel > 0 and q.slow_s > 0):
        raise ValueError("follow.predict: accel and slow_s must be above 0")
    p = f.planner
    if p.enabled:
        if f.pace_slack <= 0 or f.feed_forward <= 0:
            raise ValueError("follow.planner needs follow.pace_slack and follow.feed_forward above 0: it plans by the person's speed")
        if p.steps < 4 or p.iterations < 1 or not all(x > 0 for x in (
                p.step_s, p.lag_s, p.reaction_s, p.person_runs, p.person_turns, p.person_stops_s, p.rush_stops_s, p.runner_s,
                p.gap_s, p.escape_accel, p.safe_weight, p.rho, p.rho_place, p.late_ms, p.late_times)) or not all(x >= 0 for x in (
                p.delay_s, p.deadband_m, p.run_share, p.distance_weight, p.end_weight, p.speed_weight, p.change_weight)):
            raise ValueError("follow.planner: steps must be at least 4, and times, speeds, weights and step sizes above 0. Only delay_s, deadband_m, run_share and costs may be 0")
    return cfg
