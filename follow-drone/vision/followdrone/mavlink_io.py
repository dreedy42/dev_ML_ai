"""Send velocity commands to the flight controller (ArduPilot) over MAVLink.

Safety rules built into this file:
  * It never arms, takes off or changes flight mode. The pilot does that from the radio.
  * It only sends commands while the vehicle is already in GUIDED mode. Flipping the
    radio's mode switch out of GUIDED takes control back at once.
  * With live=False nothing is sent at all; commands are only computed and logged.
"""
from __future__ import annotations

import time
from typing import Optional

from .config import MavlinkConfig
from .controller import Command

# SET_POSITION_TARGET_LOCAL_NED type_mask: a set bit means "ignore this field".
# Ignore position (1+2+4), acceleration (64+128+256) and yaw angle (1024);
# use velocity (8, 16, 32 clear) and yaw rate (2048 clear).
VELOCITY_YAWRATE_MASK = 0b0000_0101_1100_0111


class DryRunVehicle:
    """Stands in for the vehicle when nothing should be sent."""
    mode = "DRY-RUN"

    def __init__(self):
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
        self.t_boot = time.monotonic()
        self.min_period = 1.0 / max(cfg.rate_hz, 1.0)
        self.t_sent = 0.0
        self.sent = 0

    def poll(self):
        """Read waiting messages so the flight mode stays current."""
        while True:
            msg = self.conn.recv_match(type="HEARTBEAT", blocking=False)
            if msg is None:
                break
            if msg.get_srcSystem() == self.conn.target_system:
                self.mode = self.conn.flightmode

    def send(self, cmd: Command) -> bool:
        """Send one velocity command. Returns True only if it actually went out."""
        if not self.cfg.live or self.mode != "GUIDED":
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
