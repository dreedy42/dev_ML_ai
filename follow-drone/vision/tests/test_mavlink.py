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
        self.armed, self.status = True, mavutil.mavlink.MAV_STATE_ACTIVE
        self.position = True        # False: height and speed stop, everything else goes on
        self.attitude = True        # False: the lean and heading stop
        self.battery_mv = 22200     # None: no battery message at all
        self.guid_timeout = None    # answered when somebody asks for the parameter
        self.asked = []             # the message numbers asked for, and the parameters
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
                                                 m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                                                 | (m.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0),
                                                 self.custom_mode, self.status)
                if self.peripheral:
                    own = self.conn.mav.srcComponent
                    self.conn.mav.srcComponent = m.MAV_COMP_ID_CAMERA
                    self.conn.mav.heartbeat_send(m.MAV_TYPE_CAMERA, m.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    self.conn.mav.srcComponent = own
                if self.attitude:
                    self.conn.mav.attitude_send(0, 0.1, -0.2, 1.5, 0, 0, 0)
                if self.position:
                    self.conn.mav.global_position_int_send(0, 0, 0, 0, 4200, 120, -50, 10, 0)
                if self.battery_mv is not None:
                    self.conn.mav.sys_status_send(0, 0, 0, 0, self.battery_mv, 0, 77, 0, 0, 0, 0, 0, 0)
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
                        self.asked.append(int(msg.param1))
                    elif msg.get_type() == "PARAM_REQUEST_READ":
                        self.asked.append(msg.param_id)
                        if self.guid_timeout is not None:
                            self.conn.mav.param_value_send(b"GUID_TIMEOUT", self.guid_timeout, 9, 1, 0)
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


@pytest.fixture
def pair():
    """A pretend flight controller in GUIDED, and a function that connects to it."""
    port, made = free_port(), []
    fake = PretendVehicle(port)
    fake.custom_mode = GUIDED

    def connect(**kw):
        made.append(MavlinkVehicle(MavlinkConfig(url=f"tcp:127.0.0.1:{port}", **kw), heartbeat_timeout_s=3))
        return made[-1]
    yield fake, connect
    for v in made:
        v.close()
    fake.stop()


def test_a_missing_attitude_is_noticed_and_asked_for_again(pair):
    fake, connect = pair
    fake.attitude = False
    vehicle = connect(height_timeout_s=0.5)
    assert wait_for(lambda: (vehicle.poll(), vehicle.alt_m is not None)[1])
    assert vehicle.attitude_ok is False
    assert wait_for(lambda: (vehicle.poll(), fake.asked.count(30) >= 2)[1], timeout=4.0), fake.state(vehicle)
    fake.attitude = True
    assert wait_for(lambda: (vehicle.poll(), vehicle.attitude_ok)[1])


@pytest.mark.parametrize("then", [None, 0])          # the message stops, or says "not measured"
def test_an_old_battery_voltage_is_not_believed(pair, monkeypatch, then):
    fake, connect = pair
    monkeypatch.setattr("followdrone.mavlink_io.BATTERY_TIMEOUT_S", 0.4)
    vehicle = connect()
    assert wait_for(lambda: (vehicle.poll(), vehicle.battery_v == 22.2)[1])
    fake.battery_mv = then
    assert wait_for(lambda: (vehicle.poll(), vehicle.battery_v is None)[1])
    assert vehicle.alt_m is not None


@pytest.mark.parametrize("seconds, warns", [(3.0, True), (1.0, False)])
def test_a_long_guid_timeout_is_warned_about_once(pair, capsys, seconds, warns):
    fake, connect = pair
    fake.guid_timeout = seconds
    vehicle = connect(live=True)
    assert wait_for(lambda: (vehicle.poll(), vehicle.guid_timeout_s is not None)[1], timeout=3.0), fake.state(vehicle)
    vehicle.poll()
    assert capsys.readouterr().err.count("GUID_TIMEOUT") == warns
    assert "PARAM_SET" not in fake.seen                       # only ever read


def test_an_unknown_guid_timeout_is_warned_about_once(pair, capsys):
    fake, connect = pair
    vehicle = connect(live=True)
    for _ in range(6):
        vehicle.t_param = -1e9
        vehicle.poll()
    assert capsys.readouterr().err.count("could not read GUID_TIMEOUT") == 1


def flying(connect, **kw):
    vehicle = connect(live=True, rate_hz=200, **kw)
    assert wait_for(lambda: (vehicle.poll(), vehicle.mode == "GUIDED")[1])
    return vehicle


def speeds(fake):
    return [round(m.vx, 2) for m in fake.received]


def test_a_stall_stops_the_drone_and_the_first_command_after_it_is_dropped(pair):
    fake, connect = pair
    vehicle = flying(connect)
    assert vehicle.send(Command(vx=1.5)) and not vehicle.overrode
    t = time.monotonic()
    assert wait_for(lambda: 0.0 in speeds(fake), timeout=0.8), fake.state(vehicle)
    assert 0.25 < time.monotonic() - t < 0.6
    time.sleep(0.5)
    assert speeds(fake) == [1.5, 0.0, 0.0, 0.0]         # then quiet, so that GUID_TIMEOUT can still act
    vehicle.poll()
    assert vehicle.send(Command(vx=1.5)) and vehicle.overrode       # worked out from an old picture
    time.sleep(0.02)
    assert vehicle.send(Command(vx=0.2)) and not vehicle.overrode
    assert wait_for(lambda: len(fake.received) == 6)
    assert speeds(fake)[-2:] == [0.0, 0.2]


@pytest.mark.parametrize("case", ["steady", "already still", "off", "pilot took over"])
def test_the_stall_stop_stays_out_of_the_way(pair, case):
    fake, connect = pair
    vehicle = flying(connect, stall_stop_s=0.0 if case == "off" else 0.3)
    if case == "steady":
        for _ in range(30):
            vehicle.poll()
            vehicle.send(Command(vx=1.0))
            time.sleep(0.025)
        assert vehicle.stall_stops == 0 and not vehicle.overrode and set(speeds(fake)) == {1.0}
        return
    vehicle.send(Command(vx=0.0 if case == "already still" else 1.0))
    if case == "pilot took over":
        fake.custom_mode = LOITER
        assert wait_for(lambda: (vehicle.poll(), vehicle.mode == "LOITER")[1], timeout=0.25)
    time.sleep(0.6)
    assert len(fake.received) == 1


def test_a_stall_that_holds_the_interpreter_lock_is_seen_in_the_log_number(pair):
    import ctypes
    fake, connect = pair
    vehicle = flying(connect)
    vehicle.send(Command(vx=1.0))
    vehicle.take_watch_gap()
    try:
        hold = ctypes.PyDLL(None).usleep                # PyDLL keeps the lock, CDLL would let go of it
    except (AttributeError, TypeError, OSError):
        pytest.skip("no usleep here")
    hold(700_000)
    vehicle.poll()
    assert vehicle.send(Command(vx=1.0)) and vehicle.overrode      # the old picture's command is dropped here too
    time.sleep(0.05)
    assert vehicle.take_watch_gap() > 0.5


def test_knows_when_the_drone_is_on_the_ground():
    m, port = mavutil.mavlink, free_port()
    fake = PretendVehicle(port)
    try:
        vehicle = MavlinkVehicle(MavlinkConfig(url=f"tcp:127.0.0.1:{port}"), heartbeat_timeout_s=3)

        def told(armed, status, on_ground):
            fake.armed, fake.status = armed, status
            return wait_for(lambda: (vehicle.poll(), vehicle.on_ground is on_ground)[1])
        assert told(True, m.MAV_STATE_ACTIVE, False)
        assert told(True, m.MAV_STATE_STANDBY, True)                # landed, motors still turning
        assert told(True, m.MAV_STATE_CRITICAL, False)              # a failsafe in the air
        assert told(False, m.MAV_STATE_CRITICAL, True)              # on the table with the battery out
        vehicle.close()
    finally:
        fake.stop()
