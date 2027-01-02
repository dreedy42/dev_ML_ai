"""Talk to the flight controller (ArduPilot) over MAVLink: send velocity commands, read its state.

Safety rules built into this file:
  * It never arms, takes off or changes flight mode. The pilot does that from the radio.
  * It only sends commands while the vehicle is already in GUIDED mode. Flipping the radio's
    mode switch out of GUIDED takes control back at once. ArduPilot itself also ignores these
    commands outside GUIDED, so the up-to-one-second delay before this code notices a mode
    change (the mode arrives in a heartbeat about once a second) cannot move the drone.
  * With live=False nothing is sent at all; commands are only computed and logged.
  * If the program stalls in flight, a second thread sends zero speed after stall_stop_s. It sends only a
    few and then goes quiet, so GUID_TIMEOUT on the flight controller is still there when it cannot help:
    it cannot run while native code holds Python's interpreter lock, or when the whole computer hangs.
  * If the flight controller stops answering (no heartbeat for heartbeat_timeout_s), sending stops.
    Only the flight controller's heartbeat counts, not those of other devices on the link.

What it reads back, for the rest of the code:
    mode         flight mode name, e.g. "GUIDED"
    attitude     roll and pitch, so the camera's lean can be taken out of the picture
    alt_m        height above the take-off point; None when it has stopped arriving
    velocity     north, east, down in m/s, as the flight controller estimates it
    battery_pct  remaining charge as the flight controller estimates it
    battery_v    pack voltage
    link_ok      False when the heartbeat has stopped
"""
from __future__ import annotations

import sys
import threading
import time
from collections import deque
from typing import Optional

from .blackbox import BEAT, mark
from .config import MavlinkConfig
from .controller import Command
from .geometry import LEVEL, Attitude, AttitudeHistory

# SET_POSITION_TARGET_LOCAL_NED type_mask: a set bit means "ignore this field".
# Ignore position (1+2+4), acceleration (64+128+256) and yaw angle (1024);
# use velocity (8, 16, 32 clear) and yaw rate (2048 clear).
VELOCITY_YAWRATE_MASK = 0b0000_0101_1100_0111

# message ids for MAV_CMD_SET_MESSAGE_INTERVAL
MSG_ATTITUDE = 30
MSG_GLOBAL_POSITION_INT = 33
MSG_SYS_STATUS = 1
BATTERY_TIMEOUT_S = 5.0         # it comes once a second
MAX_GUID_TIMEOUT_S = 1.0
STALL_STOPS = 3                 # zero-speed commands per stall: more than one, in case one gets lost


class DryRunVehicle:
    """Stands in for the vehicle when nothing should be sent."""

    def __init__(self):
        self.mode = "DRY-RUN"
        self.attitude: Attitude = LEVEL
        self.alt_m: Optional[float] = None
        self.velocity: Optional[tuple] = None
        self.battery_pct: Optional[float] = None
        self.battery_v: Optional[float] = None
        self.link_ok = True
        self.last: Optional[Command] = None
        self.sent = 0

    def poll(self):
        pass

    def attitude_at(self, t: float) -> Attitude:
        return self.attitude

    def picture_age(self, t: float) -> float:
        return 0.0

    def send(self, cmd: Command) -> bool:
        self.last = cmd
        return False

    def close(self):
        pass


class ClockMatch:
    """Turns the flight controller's own time stamps into this computer's time.

    Messages wait in the serial buffer until the loop reads them, so the time they are read says
    little about when they were measured. The flight controller's stamp says it exactly, but on its
    own clock. The smallest gap between the two clocks belongs to a message that hardly waited, so
    that is the one to use. Only the last few seconds count, because the clocks drift apart and a gap
    from long ago would pair pictures with the wrong lean.
    """
    WINDOW_S = 3.0

    def __init__(self):
        self.gaps = deque()             # (when, gap), gaps rising: the first is the smallest still in the window

    def local(self, fc_s: float, now: float) -> tuple:
        """(local time of the stamp, True when the flight controller's clock has just started over)."""
        gap = now - fc_s
        restarted = bool(self.gaps) and abs(gap - self.gaps[-1][1]) > 2.0
        if restarted:
            self.gaps.clear()
        while self.gaps and self.gaps[-1][1] >= gap:
            self.gaps.pop()
        self.gaps.append((now, gap))
        while now - self.gaps[0][0] > self.WINDOW_S:
            self.gaps.popleft()
        return fc_s + self.gaps[0][1], restarted


class MavlinkVehicle:
    WATCH_EVERY_S = 0.03                # how often the stall is looked for
    MAX_PICTURE_AGE_S = 0.5             # an older stamp than this is not believed

    def __init__(self, cfg: MavlinkConfig, heartbeat_timeout_s: float = 10.0):
        from pymavlink import mavutil      # imported here so the vision code runs without it
        self.mavutil = mavutil
        self.cfg = cfg
        self.conn = mavutil.mavlink_connection(cfg.url, baud=cfg.baud, source_system=255)
        if self.conn.wait_heartbeat(timeout=heartbeat_timeout_s) is None:
            raise TimeoutError(f"no heartbeat from {cfg.url} within {heartbeat_timeout_s:.0f} s")
        self.mode = self.conn.flightmode
        self.on_ground = False          # disarmed, or landed, by the flight controller's own word
        self.attitude: Attitude = LEVEL
        self.history = AttitudeHistory()
        self.clock = ClockMatch()
        self._alt_m: Optional[float] = None
        self._velocity: Optional[tuple] = None
        self.t_position = -1e9          # when height and speed last arrived
        self._battery_pct: Optional[float] = None
        self._battery_v: Optional[float] = None
        self.t_battery = self.t_volts = -1e9    # when SYS_STATUS, and a real voltage in it, last arrived
        self.t_attitude = -1e9
        self.guid_timeout_s: Optional[float] = None
        self.t_param, self.param_asks = -1e9, 0
        self.t_heartbeat = time.monotonic()
        self.t_boot = time.monotonic()
        # a little under one period, so a camera frame that arrives a few ms early is not dropped
        self.min_period = 0.8 / max(cfg.rate_hz, 1.0)
        self.t_sent = 0.0
        self.sent = 0
        # two threads send on this link. pymavlink does not expect that, so every send holds this lock
        self.lock = threading.RLock()
        self.moving = False                     # whether the last command sent moves the drone
        self.t_moving: Optional[float] = None   # when the last command that moves the drone went out
        self.stall_stops = 0                    # zero-speed commands sent in the stall going on now
        self.overrode = False                   # True when the last send() put zero speed in place of its command
        self.watch_gap_s = 0.0                  # longest time the watching thread itself was held up
        self.closing = threading.Event()
        self.watcher: Optional[threading.Thread] = None
        self._request_streams()
        if cfg.live and cfg.stall_stop_s > 0:
            self.watcher = threading.Thread(target=self._watch, name="stall stop", daemon=True)
            self.watcher.start()

    def _request_streams(self):
        """Ask for attitude and height often enough to correct every camera frame."""
        self.t_request = time.monotonic()
        if self.cfg.telemetry_hz <= 0:
            return
        interval_us = 1e6 / self.cfg.telemetry_hz
        m = self.mavutil.mavlink
        for msg_id, us in ((MSG_ATTITUDE, interval_us), (MSG_GLOBAL_POSITION_INT, interval_us), (MSG_SYS_STATUS, 1e6)):
            with self.lock:
                self.conn.mav.command_long_send(self.conn.target_system, self.conn.target_component,
                                                m.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, us, 0, 0, 0, 0, 0)

    @property
    def link_ok(self) -> bool:
        return time.monotonic() - self.t_heartbeat < self.cfg.heartbeat_timeout_s

    @property
    def _position_fresh(self) -> bool:
        return time.monotonic() - self.t_position < self.cfg.height_timeout_s

    @property
    def alt_m(self) -> Optional[float]:
        return self._alt_m if self._position_fresh else None

    @property
    def attitude_ok(self) -> bool:
        return time.monotonic() - self.t_attitude < self.cfg.height_timeout_s

    @property
    def battery_v(self) -> Optional[float]:
        return self._battery_v if time.monotonic() - self.t_volts < BATTERY_TIMEOUT_S else None

    @property
    def battery_pct(self) -> Optional[float]:
        return self._battery_pct if time.monotonic() - self.t_battery < BATTERY_TIMEOUT_S else None

    @property
    def velocity(self) -> Optional[tuple]:
        return self._velocity if self._position_fresh else None

    def attitude_at(self, t: float) -> Attitude:
        """How the drone was leaning when the picture stamped t (time.monotonic seconds) was taken.

        A stamp from the future or from long ago cannot be right (a video file, a camera on another
        clock). Pairing by it would be worse than not pairing at all, so the newest attitude is used.
        """
        return (self.history.at(t) if self.picture_age(t) else None) or self.attitude

    def picture_age(self, t: float) -> float:
        """Seconds since the picture stamped t was taken; 0 when the stamp cannot be right."""
        age = time.monotonic() - t
        return age if 0.0 < age <= self.MAX_PICTURE_AGE_S else 0.0

    def poll(self):
        """Read every waiting message and keep the vehicle's state current."""
        self._read_waiting()
        # the request can get lost, and a flight controller that restarts forgets it: ask again
        now = time.monotonic()
        stale = (not self._position_fresh or not self.attitude_ok or now - self.t_battery > BATTERY_TIMEOUT_S)
        if stale and now - self.t_request > 2.0:
            self._request_streams()
        if self.cfg.live and self.guid_timeout_s is None and self.param_asks <= 3 and now - self.t_param > 1.0:
            self._ask_guid_timeout(now)

    def _ask_guid_timeout(self, now: float):
        """How long ArduPilot flies on at the last command when this program dies. Only read, never set."""
        self.t_param = now
        self.param_asks += 1
        if self.param_asks > 3:
            print("WARNING: could not read GUID_TIMEOUT from the flight controller. It should be 1.0 s: with the "
                  "default of 3 s the drone flies on for 3 s if this computer stops.", file=sys.stderr, flush=True)
            return
        with self.lock:
            self.conn.mav.param_request_read_send(self.conn.target_system, self.conn.target_component,
                                                  b"GUID_TIMEOUT", -1)

    def _read_waiting(self):
        while True:
            msg = self.conn.recv_match(blocking=False)
            if msg is None:
                break
            if msg.get_srcSystem() != self.conn.target_system:
                continue
            kind = msg.get_type()
            if kind == "HEARTBEAT" and self.conn.probably_vehicle_heartbeat(msg):
                # only the flight controller's own heartbeat counts. Other devices on the same
                # system id (a gimbal, a camera, an ADS-B receiver, a companion computer) send
                # heartbeats too, and they would keep the link looking alive after the flight
                # controller itself has gone quiet.
                self.t_heartbeat = time.monotonic()
                self.mode = self.conn.flightmode
                m = self.mavutil.mavlink
                # ArduCopter says STANDBY while it is landed. With a failsafe on it says CRITICAL either way
                self.on_ground = (not msg.base_mode & m.MAV_MODE_FLAG_SAFETY_ARMED
                                  or msg.system_status == m.MAV_STATE_STANDBY)
            elif kind == "ATTITUDE":
                self.t_attitude = time.monotonic()
                self.attitude = Attitude(roll=float(msg.roll), pitch=float(msg.pitch), yaw=float(msg.yaw))
                t, restarted = self.clock.local(msg.time_boot_ms / 1000.0, time.monotonic())
                if restarted:
                    self.history.clear()
                self.history.add(t, self.attitude)
            elif kind == "GLOBAL_POSITION_INT":
                self.t_position = time.monotonic()
                self._alt_m = msg.relative_alt / 1000.0
                self._velocity = (msg.vx / 100.0, msg.vy / 100.0, msg.vz / 100.0)
            elif kind == "PARAM_VALUE" and msg.param_id == "GUID_TIMEOUT":
                if self.cfg.live and self.guid_timeout_s is None and msg.param_value > MAX_GUID_TIMEOUT_S + 0.01:
                    print(f"WARNING: GUID_TIMEOUT is {msg.param_value:.1f} s: if this computer stops, the drone flies "
                          "on at its last speed for that long. Set it to 1.0 in Mission Planner.", file=sys.stderr, flush=True)
                self.guid_timeout_s = float(msg.param_value)
            elif kind == "SYS_STATUS":
                self.t_battery = time.monotonic()
                if msg.battery_remaining >= 0:
                    self._battery_pct = float(msg.battery_remaining)
                if 0 < msg.voltage_battery < 65535:             # millivolts; 65535 means not measured
                    self._battery_v = msg.voltage_battery / 1000.0
                    self.t_volts = time.monotonic()

    def send(self, cmd: Command) -> bool:
        """Send one velocity command. Returns True only if it actually went out.

        The first command after a stall was worked out from a picture taken before it, so zero speed goes
        out in its place. overrode is then True, and the caller has to tell the controller.
        """
        with self.lock:
            # the second condition is for a stall during which the watching thread could not run either
            self.overrode = self.stall_stops > 0 or (
                self.watcher is not None and self.t_moving is not None
                and time.monotonic() - self.t_moving >= self.cfg.stall_stop_s)
            self.stall_stops = 0
            self.t_moving = None
            if self.overrode:
                cmd = Command()
            if not self._may_send:
                return False
            now = time.monotonic()
            if now - self.t_sent < self.min_period and not self.overrode:
                self.t_moving = self.t_sent if self.moving else None    # the one before it still counts
                return False
            self._send_now(cmd, now)
            self.moving = any((cmd.vx, cmd.vy, cmd.vz, cmd.yaw_rate))
            self.t_moving = now if self.moving else None
            return True

    @property
    def _may_send(self) -> bool:
        return self.cfg.live and self.mode == "GUIDED" and self.link_ok

    def _send_now(self, cmd: Command, now: float):
        m = self.mavutil.mavlink
        self.conn.mav.set_position_target_local_ned_send(
            int((now - self.t_boot) * 1000),
            self.conn.target_system, self.conn.target_component,
            m.MAV_FRAME_BODY_OFFSET_NED,           # velocities relative to where the nose points
            VELOCITY_YAWRATE_MASK,
            0, 0, 0,
            cmd.vx, cmd.vy, cmd.vz,
            0, 0, 0,
            0, cmd.yaw_rate)
        self.t_sent = now
        self.sent += 1

    def _watch(self):
        """Stop the drone when the loop that steers it has gone quiet. Runs in a thread of its own."""
        before = time.monotonic()
        while not self.closing.wait(self.WATCH_EVERY_S):
            now = time.monotonic()
            self.watch_gap_s = max(self.watch_gap_s, now - before)
            before = now
            mark(BEAT)
            try:
                self._stop_if_stalled()
            except Exception as e:          # a broken link: the loop meets the same error and ends the run
                print(f"WARNING: could not stop the drone during a stall: {e}", file=sys.stderr, flush=True)
                return

    def _stop_if_stalled(self):
        with self.lock:
            now = time.monotonic()
            if (self.t_moving is None or now - self.t_moving < self.cfg.stall_stop_s
                    or self.stall_stops >= STALL_STOPS or not self._may_send):
                return
            self._send_now(Command(), now)
            self.stall_stops += 1

    def take_watch_gap(self) -> float:
        """Longest time the watching thread was held up since the last call, in seconds. Much more than
        WATCH_EVERY_S means that it could not run, so it could not have stopped the drone either."""
        gap, self.watch_gap_s = self.watch_gap_s, 0.0
        return gap

    def close(self):
        # leave the vehicle stopped rather than coasting on the last command
        self.closing.set()
        if self.watcher is not None:
            self.watcher.join(1.0)
        try:
            self.t_sent = 0.0
            if self.send(Command()):
                time.sleep(0.3)             # closing a TCP link at once can throw the command away
        finally:
            self.conn.close()


def open_vehicle(cfg: MavlinkConfig, connect: bool):
    return MavlinkVehicle(cfg) if connect else DryRunVehicle()
