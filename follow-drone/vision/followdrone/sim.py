"""A closed-loop simulation: a person walks, the drone follows, the real code is in the loop.

Nothing here is a model of the code under test. Each frame the simulation draws what the drone's
camera would see, and the real detector, tracker, selector, behaviour and controller turn that
picture into a velocity command, exactly as on the drone. The simulation then moves the drone
the way a velocity-controlled quadcopter moves: it accelerates towards the commanded velocity
in a fraction of a second, and it leans into the acceleration, which swings the camera.

    world frame   x north, y east, z down, metres; the ground is z = 0
    level frame   the drone's: x along its heading, y right, z down (see geometry.py)

It is not a flight simulator. It has no aerodynamics, no wind model beyond a random push, and no
motors: ArduPilot SITL is the next step for those. What it is good for is the part this repository
owns: whether the vision and control code keeps a moving target in view at the right distance,
with a lagging camera and a leaning drone, before any of it goes near real propellers.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import cv2
import numpy as np

from .camera import Intrinsics
from .config import Config
from .controller import Command
from .geometry import Attitude, AttitudeHistory, project, rot_z

G = 9.81


@dataclass
class SimConfig:
    duration_s: float = 60.0
    path: str = "walk"                  # walk | zigzag | jog | stop_go | still
    target: str = "aruco"               # aruco (a board carried at chest height) | ball
    board_m: float = 0.45               # with no settings file: marker size on the board, edge to edge of the black square
    target_height_m: float = 1.2        # centre of the board above the ground
    start_behind_m: float = 8.0         # where the drone starts, behind the person
    start_alt_m: float = 3.5
    tau_s: float = 0.35                 # how quickly the drone reaches a commanded velocity
    yaw_tau_s: float = 0.15
    max_accel: float = 6.0              # m/s^2, horizontal
    latency_frames: int = 2             # the picture the code sees is this many frames old
    gust: float = 0.6                   # m/s^2: size of the random push of the wind on the drone
    noise: float = 4.0                  # pixel noise in the drawn picture
    seed: int = 1


def person_path(kind: str, t: float) -> Tuple[float, float]:
    """Where the person is at time t, metres north and east of the start."""
    if kind == "still":
        return 0.0, 0.0
    if kind == "jog":
        return 2.5 * t, 0.0
    if kind == "zigzag":
        # walking north while weaving 4 m either side every 12 s
        return 1.4 * t, 4.0 * math.sin(2 * math.pi * t / 12.0)
    if kind == "stop_go":
        walked = 1.4 * sum(min(max(t - s, 0.0), 6.0) for s in (0.0, 10.0, 20.0, 30.0, 40.0, 50.0))
        return walked, 0.0
    # walk: north for 12 s, a 90 degree turn to the east over 4 s, east for 12 s, stop for 6 s,
    # then jog back west-south-west; the turn and the jog test the yaw loop and the top speed
    legs = [(12.0, 1.4, 0.0, 0.0), (4.0, 1.4, 0.0, 90.0), (12.0, 1.4, 90.0, 0.0), (6.0, 0.0, 90.0, 0.0),
            (14.0, 2.4, 240.0, 0.0), (1e9, 1.4, 240.0, 0.0)]
    n = e = 0.0
    left = t
    for length, speed, heading, turn in legs:
        step = min(left, length)
        if turn:
            r = speed * length / math.radians(turn)              # walk an arc
            a0, a1 = math.radians(heading), math.radians(heading + turn * step / length)
            n += r * (math.sin(a1) - math.sin(a0))
            e += r * (math.cos(a0) - math.cos(a1))
        else:
            n += speed * step * math.cos(math.radians(heading))
            e += speed * step * math.sin(math.radians(heading))
        left -= step
        if left <= 0:
            break
    return n, e


class World:
    def __init__(self, cfg: Config, sim: SimConfig):
        self.cfg, self.sim = cfg, sim
        self.rng = np.random.default_rng(sim.seed)
        self.t = 0.0
        self.pos = np.array([-sim.start_behind_m, 0.0, -sim.start_alt_m])
        self.vel = np.zeros(3)
        self.acc = np.zeros(3)
        self.psi = 0.0                   # heading, radians clockwise from north
        self.yaw_rate = 0.0
        self.gust = np.zeros(3)
        self.cmd = Command()
        self.t_cmd = -1e9
        self.history = AttitudeHistory()

    def clock(self) -> float:
        """The time stamped on a picture taken now."""
        return self.t

    @property
    def attitude(self) -> Attitude:
        c, s = math.cos(self.psi), math.sin(self.psi)
        a_fwd = c * self.acc[0] + s * self.acc[1]
        a_right = -s * self.acc[0] + c * self.acc[1]
        return Attitude(roll=math.atan2(a_right, G), pitch=-math.atan2(a_fwd, G), yaw=self.psi)

    def target(self, t: Optional[float] = None) -> np.ndarray:
        n, e = person_path(self.sim.path, self.t if t is None else t)
        return np.array([n, e, -self.sim.target_height_m])

    def step(self, dt: float):
        s = self.sim
        cmd = self.cmd if self.t - self.t_cmd < 3.0 else Command()     # ArduPilot stops after 3 s of silence
        c, sn = math.cos(self.psi), math.sin(self.psi)
        want = np.array([c * cmd.vx - sn * cmd.vy, sn * cmd.vx + c * cmd.vy, cmd.vz])
        acc = (want - self.vel) / s.tau_s
        h = math.hypot(acc[0], acc[1])
        if h > s.max_accel:
            acc[:2] *= s.max_accel / h
        acc[2] = max(-4.0, min(4.0, acc[2]))
        # wind: a push that wanders over a few seconds; the velocity loop above works against it
        self.gust += (-self.gust * dt / 2.0) + self.rng.normal(0, s.gust * math.sqrt(dt), 3) * np.array([1, 1, 0.3])
        self.acc = acc
        self.vel = self.vel + (acc + self.gust) * dt
        self.pos = self.pos + self.vel * dt
        self.pos[2] = min(self.pos[2], -0.3)                           # the ground
        self.yaw_rate += (cmd.yaw_rate - self.yaw_rate) * min(dt / s.yaw_tau_s, 1.0)
        self.psi += self.yaw_rate * dt
        self.t += dt
        self.history.add(self.t, self.attitude)

    def to_level(self, p_world: np.ndarray) -> np.ndarray:
        return rot_z(self.psi).T @ (np.asarray(p_world) - self.pos)

    def ground_distance(self) -> float:
        d = self.target() - self.pos
        return math.hypot(d[0], d[1])

    def bearing_error(self) -> float:
        d = self.target() - self.pos
        err = math.atan2(d[1], d[0]) - self.psi
        return math.atan2(math.sin(err), math.cos(err))


class SimCamera:
    """The camera source: draws the scene as the drone sees it, a few frames late."""

    def __init__(self, world: World):
        self.world = world
        cam = world.cfg.camera
        self.w, self.h, self.dt = cam.width, cam.height, 1.0 / max(cam.fps, 1.0)
        self.intr = Intrinsics.from_config(cam)
        self.tilt = cam.tilt_down_deg
        self.frames = deque()
        self.truth = None
        from .detector import aruco_dictionary, aruco_marker_image
        marker = aruco_marker_image(aruco_dictionary(world.cfg.detector.aruco.dictionary),
                                    world.cfg.detector.aruco.marker_id, 200)
        self.tile = cv2.cvtColor(cv2.copyMakeBorder(marker, 50, 50, 50, 50, cv2.BORDER_CONSTANT, value=255),
                                 cv2.COLOR_GRAY2BGR)

    def _draw(self) -> np.ndarray:
        wd, s = self.world, self.world.sim
        att = wd.attitude
        frame = np.empty((self.h, self.w, 3), np.uint8)
        # ground below the horizon, sky above: the horizon moves as the drone leans
        far = [project(wd.to_level(wd.pos + np.array([1000 * math.cos(wd.psi + a), 1000 * math.sin(wd.psi + a), -wd.pos[2]])),
                       self.intr, self.tilt, att) for a in (-0.6, 0.6)]
        frame[:] = (150, 150, 140)
        if all(p is not None for p in far):
            (x0, y0), (x1, y1) = far
            yy = np.arange(self.h)[:, None]
            xx = np.arange(self.w)[None, :]
            below = (yy - y0) * (x1 - x0) - (xx - x0) * (y1 - y0) > 0
            frame[below] = (70, 105, 85)
        frame = np.clip(frame + wd.rng.normal(0, s.noise, frame.shape), 0, 255).astype(np.uint8)

        tgt = wd.target()
        if s.target == "ball":
            centre = wd.to_level(tgt)
            p = project(centre, self.intr, self.tilt, att)
            if p is not None:
                r = self.intr.fx * 0.25 / max(np.linalg.norm(centre), 0.1)
                cv2.circle(frame, (int(round(p[0])), int(round(p[1]))), max(int(round(r)), 1), (0, 120, 255), -1, cv2.LINE_AA)
            return frame

        # a board held facing the drone: its four corners in the world, then on the picture
        d = wd.pos[:2] - tgt[:2]
        d = d / max(np.linalg.norm(d), 1e-6)
        across = np.array([-d[1], d[0], 0.0])
        half = 0.75 * wd.cfg.detector.aruco.marker_size_m   # the white border makes the board 1.5 x the marker
        up = np.array([0.0, 0.0, -half])                  # z is down
        # seen from the drone, `across` points to its left: top-left, top-right, bottom-right, bottom-left
        corners_w = [tgt + half * across + up, tgt - half * across + up, tgt - half * across - up, tgt + half * across - up]
        pix = [project(wd.to_level(c), self.intr, self.tilt, att) for c in corners_w]
        if any(p is None for p in pix):
            return frame
        dst = np.array(pix, np.float32)
        if (dst[:, 0].max() < 0 or dst[:, 0].min() > self.w or dst[:, 1].max() < 0 or dst[:, 1].min() > self.h):
            return frame
        n = self.tile.shape[0]
        src = np.array([[0, 0], [n, 0], [n, n], [0, n]], np.float32)
        H = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(self.tile, H, (self.w, self.h), flags=cv2.INTER_LINEAR)
        mask = cv2.warpPerspective(np.full((n, n), 255, np.uint8), H, (self.w, self.h))
        frame[mask > 127] = warped[mask > 127]
        return frame

    def read(self):
        wd = self.world
        wd.step(self.dt)
        stamp = wd.clock()
        self.frames.append((self._draw(), stamp))
        while len(self.frames) > wd.sim.latency_frames + 1:
            self.frames.popleft()
        frame, t_drawn = self.frames[0]
        self.truth = (wd.ground_distance(), wd.bearing_error())
        return frame, t_drawn            # stamped when it was taken, as the Pi camera does

    def release(self):
        pass


class SimVehicle:
    """The flight controller side: reports the drone's state and takes its commands."""
    mode = "SIM"
    link_ok = True
    battery_pct = None

    def __init__(self, world: World):
        self.world = world
        self.sent = 0

    @property
    def attitude(self) -> Attitude:
        return self.world.attitude

    def attitude_at(self, t: float) -> Attitude:
        return self.world.history.at(t) or self.world.attitude

    def picture_age(self, t: float) -> float:
        return self.world.t - t

    @property
    def alt_m(self) -> float:
        return -self.world.pos[2]

    @property
    def velocity(self) -> tuple:
        v = self.world.vel
        return float(v[0]), float(v[1]), float(v[2])

    def poll(self):
        pass

    def send(self, cmd: Command) -> bool:
        self.world.cmd, self.world.t_cmd = cmd, self.world.t
        self.sent += 1
        return True

    def close(self):
        pass


@dataclass
class SimReport:
    frames: int = 0
    seconds: float = 0.0
    following_pct: float = 0.0          # frames with a locked target
    in_view_pct: float = 0.0            # frames where the target was inside the picture
    distance_median_err_m: float = 0.0
    distance_p95_err_m: float = 0.0
    closest_m: float = 0.0
    farthest_m: float = 0.0
    bearing_p95_deg: float = 0.0
    max_speed_m_s: float = 0.0
    max_tilt_deg: float = 0.0
    lowest_alt_m: float = 0.0
    trace: List[tuple] = field(default_factory=list, repr=False)   # t, drone n, e, alt, target n, e, distance

    def summary(self) -> str:
        return (f"{self.seconds:.0f} s, followed {self.following_pct:.0f} % of frames, target in view {self.in_view_pct:.0f} %\n"
                f"distance error: median {self.distance_median_err_m:.2f} m, 95 % within {self.distance_p95_err_m:.2f} m "
                f"(closest {self.closest_m:.1f} m, farthest {self.farthest_m:.1f} m)\n"
                f"pointing error: 95 % within {self.bearing_p95_deg:.1f} deg\n"
                f"drone: top speed {self.max_speed_m_s:.1f} m/s, most lean {self.max_tilt_deg:.0f} deg, lowest {self.lowest_alt_m:.1f} m")


def simulate(cfg: Config, sim: Optional[SimConfig] = None, display: bool = False, settle_s: float = 5.0) -> SimReport:
    """Run the real follow loop against the simulated world and measure how well it follows."""
    from .app import run                     # here, so app.py can import this module too
    sim = sim or SimConfig()
    world = World(cfg, sim)
    camera = SimCamera(world)
    vehicle = SimVehicle(world)
    rows = []

    def record(source, det, track, cmd):
        tgt = world.target()
        lvl = world.to_level(tgt)
        p = project(lvl, camera.intr, camera.tilt, world.attitude)
        in_view = p is not None and 0 <= p[0] < camera.w and 0 <= p[1] < camera.h
        rows.append((world.t, world.pos.copy(), tgt.copy(), world.ground_distance(), world.bearing_error(),
                     track is not None, in_view, math.hypot(world.vel[0], world.vel[1]),
                     math.degrees(max(abs(world.attitude.roll), abs(world.attitude.pitch)))))

    frames = int(sim.duration_s * cfg.camera.fps)
    run(cfg, display=display, max_frames=frames, on_frame=record, source=camera, vehicle=vehicle)

    rep = SimReport(frames=len(rows), seconds=world.t)
    if not rows:
        return rep
    rep.following_pct = 100.0 * sum(r[5] for r in rows) / len(rows)
    rep.in_view_pct = 100.0 * sum(r[6] for r in rows) / len(rows)
    late = [r for r in rows if r[0] >= settle_s] or rows
    err = np.array([abs(r[3] - cfg.follow.target_range_m) for r in late])
    rep.distance_median_err_m = float(np.median(err))
    rep.distance_p95_err_m = float(np.percentile(err, 95))
    rep.closest_m = float(min(r[3] for r in late))
    rep.farthest_m = float(max(r[3] for r in late))
    rep.bearing_p95_deg = float(np.percentile([abs(math.degrees(r[4])) for r in late], 95))
    rep.max_speed_m_s = float(max(r[7] for r in rows))
    rep.max_tilt_deg = float(max(r[8] for r in rows))
    rep.lowest_alt_m = float(min(-r[1][2] for r in rows))
    rep.trace = [(r[0], r[1][0], r[1][1], -r[1][2], r[2][0], r[2][1], r[3]) for r in rows]
    return rep


def sim_config(base: Optional[Config] = None) -> Config:
    """Settings for the simulation: the drone's camera, tilted down, and a large marker board."""
    cfg = base or Config()
    if base is None:
        cfg.camera.tilt_down_deg = 15.0
        cfg.detector.aruco.marker_size_m = SimConfig.board_m
    elif cfg.detector.type != "aruco":
        print(f"simulating with a marker board: the {cfg.detector.type} detector and its distances are NOT tested")
    cfg.camera.source = "synthetic"
    cfg.detector.type = "aruco"
    cfg.log.csv = False
    return cfg
