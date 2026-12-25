"""The live MAVLink path, against a pretend ArduPilot vehicle on a local TCP port.

TCP on 127.0.0.1 is used because it behaves the same on Windows, Linux and the Pi, and it is
what the ArduPilot simulator offers (port 5760). UDP replies to an unbound socket were dropped on
Windows, which made this test fail there for a reason that had nothing to do with the code.
"""
import socket
import threading
import time

import pytest

mavutil = pytest.importorskip("pymavlink.mavutil")

from followdrone.config import MavlinkConfig                       # noqa: E402
from followdrone.controller import Command                         # noqa: E402
from followdrone.mavlink_io import VELOCITY_YAWRATE_MASK, MavlinkVehicle   # noqa: E402

GUIDED, LOITER = 4, 5       # ArduCopter mode numbers


class PretendVehicle:
    """Sends heartbeats, attitude, position and battery like ArduPilot, and records what it is sent."""

    def __init__(self, port):
        self.conn = mavutil.mavlink_connection(f"tcpin:127.0.0.1:{port}", source_system=1)
        self.custom_mode = LOITER
        self.beating = True
        self.position = True        # False: height and speed stop, everything else goes on
        self.peripheral = False     # True: a camera on the same system id also sends heartbeats
        self.received = []
        self.commands = []      # the number of every COMMAND_LONG that arrived
        self.seen = []          # every message type that arrived, for diagnosis
        self.error = None       # an exception that stopped the loop, if any
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        try:
            m = mavutil.mavlink
            while self.running:
                if self.beating:
                    self.conn.mav.heartbeat_send(m.MAV_TYPE_QUADROTOR, m.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                                 m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, self.custom_mode, 0)
                if self.peripheral:
                    own = self.conn.mav.srcComponent
                    self.conn.mav.srcComponent = m.MAV_COMP_ID_CAMERA
                    self.conn.mav.heartbeat_send(m.MAV_TYPE_CAMERA, m.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    self.conn.mav.srcComponent = own
                self.conn.mav.attitude_send(0, 0.1, -0.2, 1.5, 0, 0, 0)
                if self.position:
                    self.conn.mav.global_position_int_send(0, 0, 0, 0, 4200, 120, -50, 10, 0)
                self.conn.mav.sys_status_send(0, 0, 0, 0, 22200, 0, 77, 0, 0, 0, 0, 0, 0)
                end = time.monotonic() + 0.05
                while time.monotonic() < end:
                    msg = self.conn.recv_match(blocking=True, timeout=0.01)
                    if msg is None:
                        continue
                    self.seen.append(msg.get_type())
                    if msg.get_type() == "SET_POSITION_TARGET_LOCAL_NED":
                        self.received.append(msg)
                    elif msg.get_type() == "COMMAND_LONG":
                        self.commands.append(msg.command)
        except Exception as e:      # reported by the test instead of dying silently in a thread
            self.error = e

    def state(self, vehicle):
        return (f"pretend vehicle error={self.error!r}, alive={self.thread.is_alive()}, saw={self.seen}; "
                f"sender sent={vehicle.sent}, mode={vehicle.mode}, link={vehicle.cfg.url}")

    def stop(self):
        self.running = False
        self.thread.join(timeout=1)
        self.conn.close()


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def wait_for(condition, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


def test_commands_only_go_out_live_and_in_guided():
    port = free_port()
    fake = PretendVehicle(port)
    try:
        cfg = MavlinkConfig(url=f"tcp:127.0.0.1:{port}", live=True, rate_hz=200)
        vehicle = MavlinkVehicle(cfg, heartbeat_timeout_s=3)
        cmd = Command(vx=0.5, vy=0.0, vz=-0.2, yaw_rate=0.3)

        # not in GUIDED: nothing is sent
        assert vehicle.mode == "LOITER"
        assert vehicle.send(cmd) is False
        time.sleep(0.2)
        assert fake.received == []

        # pilot switches to GUIDED: commands flow
        fake.custom_mode = GUIDED
        assert wait_for(lambda: (vehicle.poll(), vehicle.mode == "GUIDED")[1])
        assert vehicle.send(cmd) is True
        assert wait_for(lambda: len(fake.received) == 1), fake.state(vehicle)
        msg = fake.received[0]
        assert msg.coordinate_frame == mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED
        assert msg.type_mask == VELOCITY_YAWRATE_MASK
        assert (msg.vx, msg.vz, msg.yaw_rate) == pytest.approx((0.5, -0.2, 0.3))

        # pilot switches away: sending stops at the next heartbeat
        fake.custom_mode = LOITER
        assert wait_for(lambda: (vehicle.poll(), vehicle.mode == "LOITER")[1])
        assert vehicle.send(cmd) is False

        # live flag off: nothing is sent even in GUIDED
        fake.custom_mode = GUIDED
        assert wait_for(lambda: (vehicle.poll(), vehicle.mode == "GUIDED")[1])
        vehicle.cfg.live = False
        assert vehicle.send(cmd) is False
        vehicle.close()
        time.sleep(0.2)
        assert len(fake.received) == 1
    finally:
        fake.stop()


def test_reads_attitude_height_velocity_and_battery_and_stops_when_the_link_goes_quiet():
    port = free_port()
    fake = PretendVehicle(port)
    try:
        cfg = MavlinkConfig(url=f"tcp:127.0.0.1:{port}", live=True, rate_hz=200, heartbeat_timeout_s=0.5)
        vehicle = MavlinkVehicle(cfg, heartbeat_timeout_s=3)
        assert wait_for(lambda: (vehicle.poll(), vehicle.battery_pct is not None and vehicle.alt_m is not None)[1])
        assert (vehicle.attitude.roll, vehicle.attitude.pitch, vehicle.attitude.yaw) == pytest.approx((0.1, -0.2, 1.5))
        assert vehicle.alt_m == pytest.approx(4.2)
        assert vehicle.velocity == pytest.approx((1.2, -0.5, 0.1))
        assert vehicle.battery_pct == 77
        assert vehicle.battery_v == pytest.approx(22.2)
        fake.custom_mode = GUIDED
        assert wait_for(lambda: (vehicle.poll(), vehicle.mode == "GUIDED")[1])
        assert vehicle.link_ok and vehicle.send(Command(0.1, 0, 0, 0))
        fake.beating = False                                    # the flight controller goes quiet
        assert wait_for(lambda: (vehicle.poll(), not vehicle.link_ok)[1], timeout=3.0)
        vehicle.t_sent = 0.0
        assert vehicle.send(Command(0.1, 0, 0, 0)) is False
        vehicle.close()
    finally:
        fake.stop()


def test_commands_at_camera_rate_are_not_dropped():
    """Known problem 5 in the old code: a 20 Hz cap on a 30 Hz loop dropped every third command."""
    port = free_port()
    fake = PretendVehicle(port)
    try:
        fake.custom_mode = GUIDED
        cfg = MavlinkConfig(url=f"tcp:127.0.0.1:{port}", live=True, rate_hz=30)
        vehicle = MavlinkVehicle(cfg, heartbeat_timeout_s=3)
        assert wait_for(lambda: (vehicle.poll(), vehicle.mode == "GUIDED")[1])
        sent = 0
        for _ in range(30):                                     # one second of frames at 30 fps
            vehicle.poll()
            sent += vehicle.send(Command(0.1, 0, 0, 0))
            time.sleep(1 / 30)
        assert sent >= 29
        vehicle.close()
    finally:
        fake.stop()


def test_another_devices_heartbeat_does_not_keep_the_link_alive():
    """A camera or gimbal on the same link sends heartbeats too. Only the flight controller's count."""
    port = free_port()
    fake = PretendVehicle(port)
    try:
        fake.custom_mode = GUIDED
        cfg = MavlinkConfig(url=f"tcp:127.0.0.1:{port}", live=True, rate_hz=200, heartbeat_timeout_s=0.5)
        vehicle = MavlinkVehicle(cfg, heartbeat_timeout_s=3)
        assert wait_for(lambda: (vehicle.poll(), vehicle.mode == "GUIDED")[1])
        fake.peripheral = True
        fake.beating = False                                    # the flight controller goes quiet
        assert wait_for(lambda: (vehicle.poll(), not vehicle.link_ok)[1], timeout=3.0), fake.state(vehicle)
        assert vehicle.mode == "GUIDED"                         # the camera's heartbeat did not change it
        assert vehicle.send(Command(0.1, 0, 0, 0)) is False
        vehicle.close()
    finally:
        fake.stop()


def test_without_live_the_only_thing_sent_is_the_request_for_telemetry():
    port = free_port()
    fake = PretendVehicle(port)
    fake.custom_mode = GUIDED               # even with the mode switch in GUIDED
    try:
        vehicle = MavlinkVehicle(MavlinkConfig(url=f"tcp:127.0.0.1:{port}"), heartbeat_timeout_s=3)
        for _ in range(20):
            vehicle.poll()
            assert vehicle.send(Command(vx=1.0, yaw_rate=0.5)) is False
            time.sleep(0.02)
        vehicle.close()
        time.sleep(0.2)
        assert set(fake.seen) == {"COMMAND_LONG"}, fake.state(vehicle)
        assert fake.commands == [mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL] * 3
    finally:
        fake.stop()


def test_a_height_that_stops_arriving_is_reported_as_missing_and_asked_for_again():
    port = free_port()
    fake = PretendVehicle(port)
    try:
        vehicle = MavlinkVehicle(MavlinkConfig(url=f"tcp:127.0.0.1:{port}", height_timeout_s=0.3), heartbeat_timeout_s=3)
        assert wait_for(lambda: (vehicle.poll(), vehicle.alt_m is not None)[1])
        fake.position = False                                   # heartbeats go on, the height does not
        assert wait_for(lambda: (vehicle.poll(), vehicle.alt_m is None)[1])
        assert vehicle.velocity is None and vehicle.link_ok
        assert wait_for(lambda: (vehicle.poll(), len(fake.commands) >= 6)[1], timeout=4.0), fake.state(vehicle)
        fake.position = True
        assert wait_for(lambda: (vehicle.poll(), vehicle.alt_m == pytest.approx(4.2))[1])
        vehicle.close()
    finally:
        fake.stop()
