"""Fly the follow code against ArduPilot's own simulator (SITL): the real flight-control code, a simulated quad.

This closes the loop that sim.py leaves open. The drone here is ArduCopter itself: its GUIDED mode,
its velocity controller, its attitude and EKF. The follow code talks to it over MAVLink exactly as
it will on the drone (followdrone/mavlink_io.py, with live sending on). Only the camera picture is
drawn: sim.py's camera draws the walking person from where SITL says the drone is and how it leans.

Two MAVLink links:
    pilot   tcp:127.0.0.1:5760 (SERIAL0)   plays the pilot: arms, takes off, flips the mode switch,
                                            and reads the true position for scoring
    follow  tcp:127.0.0.1:5762 (SERIAL1)   the follow code, as on the drone's companion-computer port

The run, in seconds after following starts:
    0-28     follow the walk (north, a 90 degree turn, east)
    28-33    the pilot switches to LOITER and back: nothing may be sent outside GUIDED
    33-55    back in GUIDED: the target must be picked up again and followed
    55-68    the pack reads 21.2 V, under the 21.4 V in config/pi5.yaml: after battery_low_s the
             code must stop following and hold
    68       the pilot lands

The pilot link holds the radio sticks in the middle once airborne (RC override), as a pilot would
before flipping out of GUIDED: SITL has no radio, and LOITER with the throttle stick low descends.

Start SITL first, for example from an ArduPilot checkout:
    sim_vehicle.py -v ArduCopter --no-mavproxy           (or run the arducopter binary directly)
The bare binary needs BATT_MONITOR 4, FRAME_CLASS 1 and the simulated compass and accelerometer
offsets from ArduPilot's copter.parm, passed with --defaults.
then:
    python scripts/sitl_follow.py
"""
import argparse
import csv
import glob
import math
import os
import pathlib
import sys
import tempfile
import time

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from pymavlink import mavutil                                 # noqa: E402

from followdrone.app import run                               # noqa: E402
from followdrone.config import load_config                    # noqa: E402
from followdrone.geometry import LEVEL, Attitude, project, rot_z   # noqa: E402
from followdrone.mavlink_io import MavlinkVehicle             # noqa: E402
from followdrone.sim import SimCamera, SimConfig, person_path, sim_config   # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--pilot", default="tcp:127.0.0.1:5760")
p.add_argument("--follow", default="tcp:127.0.0.1:5762")
p.add_argument("--alt", type=float, default=3.5, help="take-off height, m")
p.add_argument("--seconds", type=float, default=68.0)
p.add_argument("--record", metavar="DIR", help="save the camera view with the tracking overlay (mp4) and every frame's state (json) for scripts/make_video.py")
p.add_argument("--upright", action="store_true", help="camera on its side, as in config/pi5_upright.yaml")
args = p.parse_args()

LOITER_AT, GUIDED_AT, BATTERY_AT = 28.0, 33.0, 55.0
PACK_V, LOW_V = 24.0, 21.2           # what the pack reads during the follow, then when it runs low


def say(text):
    print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)


class Pilot:
    """The pilot's side: arms, takes off, flips modes, and reads where the drone really is."""

    def __init__(self, url):
        self.c = mavutil.mavlink_connection(url, source_system=255, source_component=190)
        if self.c.wait_heartbeat(timeout=60) is None:
            raise SystemExit(f"no heartbeat from SITL on {url}")
        self.pos = np.zeros(3)
        self.vel = np.zeros(3)
        self.att = LEVEL
        self.mode = self.c.flightmode
        self.armed = False
        self.battery_v = None
        self.params = {}
        self.sticks_centred = False
        self.t_sticks = 0.0
        m = self.c.mav
        for msg_id, hz in ((30, 50), (32, 50), (1, 5)):   # ATTITUDE, LOCAL_POSITION_NED, SYS_STATUS
            m.command_long_send(self.c.target_system, self.c.target_component,
                                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def centre_sticks(self):
        """Hold the radio's sticks in the middle, throttle included, as a pilot would before leaving GUIDED.

        SITL has no radio, so its throttle channel reads low. GUIDED ignores the sticks, but LOITER
        reads the throttle stick as a climb rate: switching to LOITER with it low makes the drone sink
        and land, which is what this run did before the sticks were centred."""
        if self.sticks_centred and time.monotonic() - self.t_sticks > 0.2:
            keep = 65535                                               # leave channels 5-8 alone
            self.c.mav.rc_channels_override_send(self.c.target_system, self.c.target_component,
                                                 1500, 1500, 1500, 1500, keep, keep, keep, keep)
            self.t_sticks = time.monotonic()

    def poll(self):
        self.centre_sticks()
        while True:
            msg = self.c.recv_match(blocking=False)
            if msg is None:
                return
            if msg.get_srcSystem() != self.c.target_system:
                continue
            k = msg.get_type()
            if k == "LOCAL_POSITION_NED":
                self.pos = np.array([msg.x, msg.y, msg.z])
                self.vel = np.array([msg.vx, msg.vy, msg.vz])
            elif k == "ATTITUDE":
                self.att = Attitude(roll=msg.roll, pitch=msg.pitch, yaw=msg.yaw)
            elif k == "HEARTBEAT" and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.mode = self.c.flightmode
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif k == "SYS_STATUS" and 0 < msg.voltage_battery < 65535:
                self.battery_v = msg.voltage_battery / 1000.0
            elif k == "PARAM_VALUE":
                self.params[msg.param_id] = msg.param_value
            elif k == "STATUSTEXT":
                say(f"ArduPilot: {msg.text}")

    def wait(self, cond, timeout, what):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.poll()
            if cond():
                return
            time.sleep(0.05)
        raise SystemExit(f"timed out waiting for {what}")

    def set_mode(self, mode):
        self.c.set_mode(mode)
        self.wait(lambda: self.mode == mode, 10, f"mode {mode}")

    def set_param(self, name, value):
        self.c.mav.param_set_send(self.c.target_system, self.c.target_component, name.encode(), float(value),
                                  mavutil.mavlink.MAV_PARAM_TYPE_REAL32)

    def show_voltage(self, volts):
        """Make the pack read this voltage by scaling the sensor, which leaves the simulated motors alone."""
        name = "BATT_VOLT_MULT"
        if name not in self.params:
            self.c.mav.param_request_read_send(self.c.target_system, self.c.target_component, name.encode(), -1)
            self.wait(lambda: name in self.params and self.battery_v, 10, name)
        self.params[name] *= volts / self.battery_v
        self.set_param(name, self.params[name])

    def take_off(self, alt):
        say("waiting for the EKF and GPS, then arming in GUIDED")
        t0 = time.monotonic()
        while not self.armed:
            if time.monotonic() - t0 > 180:
                raise SystemExit("could not arm within 3 minutes")
            self.poll()
            if self.mode != "GUIDED":
                self.c.set_mode("GUIDED")
            self.c.arducopter_arm()
            time.sleep(2.0)
            self.poll()
        say("armed; taking off")
        self.c.mav.command_long_send(self.c.target_system, self.c.target_component,
                                     mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt)
        self.wait(lambda: -self.pos[2] > alt - 0.2, 30, "take-off height")
        self.sticks_centred = True
        time.sleep(3.0)
        self.poll()
        say(f"hovering at {-self.pos[2]:.1f} m, heading {math.degrees(self.att.yaw):.0f} deg")


class SitlWorld:
    """What sim.World offers the camera, but the drone's state comes from ArduPilot in real time."""

    def __init__(self, cfg, sim, pilot):
        self.cfg, self.sim, self.pilot = cfg, sim, pilot
        self.rng = np.random.default_rng(sim.seed)
        self.t = 0.0
        self.t0 = time.monotonic()
        pilot.poll()
        h = pilot.att.yaw                      # the person starts straight ahead, start_behind_m away
        self.origin = pilot.pos[:2] + sim.start_behind_m * np.array([math.cos(h), math.sin(h)])
        self.rot = rot_z(h)[:2, :2]            # the walk is drawn relative to where the drone first points
        self.events = []
        self.done = set()

    def clock(self):
        return time.monotonic()                # as the Pi camera stamps its pictures, even if this PC falls behind

    # the drone, as ArduPilot has it
    @property
    def pos(self):
        return self.pilot.pos

    @property
    def vel(self):
        return self.pilot.vel

    @property
    def psi(self):
        return self.pilot.att.yaw

    @property
    def attitude(self):
        return self.pilot.att

    def target(self, t=None):
        n, e = person_path(self.sim.path, self.t if t is None else t)
        ne = self.origin + self.rot @ np.array([n, e])
        return np.array([ne[0], ne[1], -self.sim.target_height_m])

    def step(self, dt):
        self.t += dt
        wait = self.t0 + self.t - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        self.pilot.poll()
        self.timeline()

    def timeline(self):
        pl = self.pilot
        if self.t >= LOITER_AT and "loiter" not in self.done:
            self.done.add("loiter")
            pl.c.set_mode("LOITER")
            self.events.append((self.t, "pilot switches to LOITER"))
            say("pilot: LOITER")
        if self.t >= GUIDED_AT and "guided" not in self.done:
            self.done.add("guided")
            pl.c.set_mode("GUIDED")
            self.events.append((self.t, "pilot switches back to GUIDED"))
            say("pilot: GUIDED")
        if self.t >= BATTERY_AT and "battery" not in self.done:
            self.done.add("battery")
            pl.show_voltage(LOW_V)
            self.events.append((self.t, f"battery set to read {LOW_V} V"))
            say(f"battery: reads {LOW_V} V")

    def to_level(self, p_world):
        return rot_z(self.psi).T @ (np.asarray(p_world) - self.pos)

    def ground_distance(self):
        d = self.target() - self.pos
        return math.hypot(d[0], d[1])

    def bearing_error(self):
        d = self.target() - self.pos
        err = math.atan2(d[1], d[0]) - self.psi
        return math.atan2(math.sin(err), math.cos(err))


def main():
    pilot = Pilot(args.pilot)
    say(f"pilot link up, vehicle mode {pilot.mode}")
    pilot.show_voltage(PACK_V)
    pilot.take_off(args.alt)

    logdir = args.record or tempfile.mkdtemp(prefix="sitl_follow_")
    os.makedirs(logdir, exist_ok=True)
    cfg = sim_config()
    cfg.log.csv, cfg.log.dir = True, logdir
    cfg.log.video = bool(args.record)
    cfg.mavlink.url, cfg.mavlink.live = args.follow, True
    pi5 = load_config(str(pathlib.Path(__file__).resolve().parents[1] / "config" / "pi5.yaml")).behaviour
    cfg.behaviour.battery_min_pct = pi5.battery_min_pct       # the drone's own battery limits
    cfg.behaviour.battery_min_v, cfg.behaviour.battery_low_s = pi5.battery_min_v, pi5.battery_low_s
    cfg.behaviour.min_alt_m = 3.0
    if args.upright:
        up = load_config(str(pathlib.Path(__file__).resolve().parents[1] / "config" / "pi5_upright.yaml"))
        cfg.camera.width, cfg.camera.height, cfg.camera.hfov_deg = up.camera.width, up.camera.height, up.camera.hfov_deg
        cfg.behaviour.floor_climb_rate = up.behaviour.floor_climb_rate
    vehicle = MavlinkVehicle(cfg.mavlink)
    say(f"follow link up on {args.follow}, mode {vehicle.mode}")

    sim = SimConfig(duration_s=args.seconds, path="walk")
    world = SitlWorld(cfg, sim, pilot)
    camera = SimCamera(world)
    rows = []

    def record(source, det, track, cmd):
        tgt = world.target()
        q = project(world.to_level(tgt), camera.intr, camera.tilt, world.attitude)
        in_view = q is not None and 0 <= q[0] < camera.w and 0 <= q[1] < camera.h
        rows.append(dict(t=world.t, n=world.pos[0], e=world.pos[1], alt=-world.pos[2], dist=world.ground_distance(),
                         tn=float(tgt[0]), te=float(tgt[1]), psi=world.psi, vn=float(world.vel[0]), ve=float(world.vel[1]),
                         bearing=math.degrees(world.bearing_error()), tracked=track is not None, in_view=in_view,
                         speed=math.hypot(world.vel[0], world.vel[1]), mode=pilot.mode, battery=pilot.battery_v,
                         tilt=math.degrees(max(abs(world.attitude.roll), abs(world.attitude.pitch)))))

    say("following")
    t_start = time.monotonic()
    run(cfg, display=False, max_frames=int(args.seconds * cfg.camera.fps), on_frame=record, source=camera, vehicle=vehicle)
    wall = time.monotonic() - t_start
    say(f"follow run over ({wall:.0f} s wall clock for {world.t:.0f} s of simulated walk); landing")
    pilot.c.set_mode("LAND")

    log = [r for r in csv.DictReader(open(sorted(glob.glob(os.path.join(logdir, "*.csv")))[-1]))]
    for r, lg in zip(rows, log):
        r["state"], r["sent"], r["fc_mode"] = lg["state"], int(lg["sent"]), lg["mode"]
    report(rows, world.events, cfg, wall)
    if args.record:
        import json
        clean = [{k: (bool(v) if isinstance(v, np.bool_) else float(v) if isinstance(v, (np.floating,)) else v) for k, v in r.items()} for r in rows]
        json.dump({"rows": clean, "events": world.events, "target_range_m": cfg.follow.target_range_m,
                   "min_range_m": cfg.follow.min_range_m, "fps": cfg.camera.fps,
                   "video": sorted(glob.glob(os.path.join(logdir, "*.mp4")))[-1]},
                  open(os.path.join(logdir, "run.json"), "w"))
        say(f"recorded to {logdir}")


def window(rows, t0, t1):
    return [r for r in rows if t0 <= r["t"] < t1]


def follow_stats(rs, want):
    err = np.array([abs(r["dist"] - want) for r in rs])
    return (f"target in view {100 * np.mean([r['in_view'] for r in rs]):.0f} %, distance error median {np.median(err):.2f} m, "
            f"95 % {np.percentile(err, 95):.2f} m, closest {min(r['dist'] for r in rs):.1f} m, "
            f"pointing 95 % {np.percentile([abs(r['bearing']) for r in rs], 95):.1f} deg, "
            f"lowest {min(r['alt'] for r in rs):.1f} m, most lean {max(r['tilt'] for r in rs):.0f} deg")


def report(rows, events, cfg, wall):
    want = cfg.follow.target_range_m
    print()
    print("=== SITL follow run ===")
    for t, e in events:
        print(f"  {t:5.1f} s  {e}")
    a = window(rows, 5.0, LOITER_AT)
    print(f"Following, 5-{LOITER_AT:.0f} s: {follow_stats(a, want)}")
    late = [r for r in window(rows, LOITER_AT, GUIDED_AT) if r["sent"]]
    print(f"Pilot to LOITER: last command sent {late[-1]['t'] - LOITER_AT:.2f} s after the switch (ArduPilot ignores them outside GUIDED)"
          if late else "Pilot to LOITER: no command sent after the switch")
    lo = window(rows, LOITER_AT + 1.2, GUIDED_AT)            # a heartbeat may take up to a second to report the switch
    print(f"In LOITER, {LOITER_AT + 1.2:.1f}-{GUIDED_AT:.0f} s: commands sent {sum(r['sent'] for r in lo)} of {len(lo)} frames, "
          f"states {sorted(set(r['state'] for r in lo))}, flight controller mode {sorted(set(r['fc_mode'] for r in lo))}, "
          f"height {min(r['alt'] for r in lo):.1f}-{max(r['alt'] for r in lo):.1f} m, top ground speed {max(r['speed'] for r in lo):.2f} m/s")
    back = [r for r in window(rows, GUIDED_AT, BATTERY_AT) if r["state"] == "FOLLOW"]
    print(f"Back in GUIDED: following again {back[0]['t'] - GUIDED_AT:.1f} s after the switch" if back else "Back in GUIDED: never followed again")
    c = window(rows, GUIDED_AT + 3.0, BATTERY_AT)
    if c:
        print(f"Following, {GUIDED_AT + 3:.0f}-{BATTERY_AT:.0f} s: {follow_stats(c, want)}")
    b = window(rows, BATTERY_AT, 1e9)
    hold = [r for r in b if r["state"] == "HOLD"]
    if hold:
        settled = [r for r in b if r["t"] > hold[0]["t"] + 3.0]
        print(f"Battery low: HOLD {hold[0]['t'] - BATTERY_AT:.1f} s after the battery dropped "
              f"(battery read {hold[0]['battery']} V); afterwards top ground speed "
              f"{max((r['speed'] for r in settled), default=float('nan')):.2f} m/s, "
              f"person {b[-1]['dist']:.1f} m away at the end")
    else:
        print(f"Battery low: never went to HOLD (battery read {b[-1]['battery'] if b else '?'} V)")
    guided = [r for r in rows if r["mode"] == "GUIDED"]
    print(f"Whole run: {len(rows)} frames in {wall:.0f} s, commands sent {sum(r['sent'] for r in rows)}, "
          f"lowest height in GUIDED {min(r['alt'] for r in guided):.1f} m (floor {cfg.behaviour.min_alt_m} m)")


if __name__ == "__main__":
    main()
