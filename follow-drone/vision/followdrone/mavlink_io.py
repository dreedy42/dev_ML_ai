"""Talk to the flight controller (ArduPilot) over MAVLink: send velocity commands, read its state.

Safety rules built into this file:
  * It never arms, takes off or changes flight mode. The pilot does that from the radio.
  * It only sends commands while the vehicle is already in GUIDED mode. Flipping the radio's
    mode switch out of GUIDED takes control back at once. ArduPilot itself also ignores these
    commands outside GUIDED, so the up-to-one-second delay before this code notices a mode
    change (the mode arrives in a heartbeat about once a second) cannot move the drone.
  * With live=False nothing is sent at all; commands are only computed and logged.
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

import time
from typing import Optional

from .config import MavlinkConfig
from .controller import Command
from .geometry import LEVEL, Attitude

# SET_POSITION_TARGET_LOCAL_NED type_mask: a set bit means "ignore this field".
# Ignore position (1+2+4), acceleration (64+128+256) and yaw angle (1024);
# use velocity (8, 16, 32 clear) and yaw rate (2048 clear).
VELOCITY_YAWRATE_MASK = 0b0000_0101_1100_0111

# message ids for MAV_CMD_SET_MESSAGE_INTERVAL
MSG_ATTITUDE = 30
MSG_GLOBAL_POSITION_INT = 33
MSG_SYS_STATUS = 1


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

    def send(self, cmd: Command) -> bool:
        self.last = cmd
        return False

    def close(self):
        pass


class MavlinkVehicle:
    def __init__(self, cfg: MavlinkConfig, heartbeat_timeout_s: float = 10.0):
        from pymavlink import mavutil      # imported here so the vision code runs without it
        self.mavutil = mavutil
        self.cfg = cfg
        self.conn = mavutil.mavlink_connection(cfg.url, baud=cfg.baud, source_system=255)
        if self.conn.wait_heartbeat(timeout=heartbeat_timeout_s) is None:
            raise TimeoutError(f"no heartbeat from {cfg.url} within {heartbeat_timeout_s:.0f} s")
        self.mode = self.conn.flightmode
        self.attitude: Attitude = LEVEL
        self._alt_m: Optional[float] = None
        self._velocity: Optional[tuple] = None
        self.t_position = -1e9          # when height and speed last arrived
        self.battery_pct: Optional[float] = None
        self.battery_v: Optional[float] = None
        self.t_heartbeat = time.monotonic()
        self.t_boot = time.monotonic()
        # a little under one period, so a camera frame that arrives a few ms early is not dropped
        self.min_period = 0.8 / max(cfg.rate_hz, 1.0)
        self.t_sent = 0.0
        self.sent = 0
        self._request_streams()

    def _request_streams(self):
        """Ask for attitude and height often enough to correct every camera frame."""
        self.t_request = time.monotonic()
        if self.cfg.telemetry_hz <= 0:
            return
        interval_us = 1e6 / self.cfg.telemetry_hz
        m = self.mavutil.mavlink
        for msg_id, us in ((MSG_ATTITUDE, interval_us), (MSG_GLOBAL_POSITION_INT, interval_us), (MSG_SYS_STATUS, 1e6)):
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
    def velocity(self) -> Optional[tuple]:
        return self._velocity if self._position_fresh else None

    def poll(self):
        """Read every waiting message and keep the vehicle's state current."""
        self._read_waiting()
        # the request can get lost, and a flight controller that restarts forgets it: ask again
        if not self._position_fresh and time.monotonic() - self.t_request > 2.0:
            self._request_streams()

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
            elif kind == "ATTITUDE":
                self.attitude = Attitude(roll=float(msg.roll), pitch=float(msg.pitch), yaw=float(msg.yaw))
            elif kind == "GLOBAL_POSITION_INT":
                self.t_position = time.monotonic()
                self._alt_m = msg.relative_alt / 1000.0
                self._velocity = (msg.vx / 100.0, msg.vy / 100.0, msg.vz / 100.0)
            elif kind == "SYS_STATUS":
                if msg.battery_remaining >= 0:
                    self.battery_pct = float(msg.battery_remaining)
                if 0 < msg.voltage_battery < 65535:             # millivolts; 65535 means not measured
                    self.battery_v = msg.voltage_battery / 1000.0

    def send(self, cmd: Command) -> bool:
        """Send one velocity command. Returns True only if it actually went out."""
        if not self.cfg.live or self.mode != "GUIDED" or not self.link_ok:
            return False
        now = time.monotonic()
        if now - self.t_sent < self.min_period:
            return False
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
        return True

    def close(self):
        # leave the vehicle stopped rather than coasting on the last command
        try:
            self.t_sent = 0.0
            self.send(Command())
        finally:
            self.conn.close()


def open_vehicle(cfg: MavlinkConfig, connect: bool):
    return MavlinkVehicle(cfg) if connect else DryRunVehicle()
