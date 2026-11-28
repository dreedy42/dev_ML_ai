# Follow drone: vision code

The onboard code for the follow drone. It finds a target in the camera image and turns its position into velocity commands for an ArduPilot flight controller.

```
camera -> detector -> tracker -> controller -> flight controller (MAVLink)
```

Today it runs on a PC with a webcam, a video file or a built-in synthetic scene. It has not run on the drone's computer yet, and nothing has flown.

## Set up (Windows, VS Code)

Open this folder in VS Code (File > Open Folder), open a terminal, then:

```
py -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
pytest
```

All 26 tests should pass. They need no camera and no drone.

## Try it

| What | Command |
|---|---|
| No hardware at all: a drawn target on a known path | `python -m followdrone.app --source synthetic` |
| Print a marker | `python scripts/make_marker.py --id 0` |
| Webcam, follow the printed marker | `python -m followdrone.app --source webcam --detector aruco` |
| Webcam, follow an orange object | `python -m followdrone.app --source webcam --detector color` |
| Webcam, follow a person (slow placeholder) | `python -m followdrone.app --source webcam --detector person` |
| Check a machine can run the code | `python scripts/check_setup.py` |
| Speed and accuracy of each detector | `python scripts/benchmark.py` |
| Radar on a USB serial adapter | `python scripts/radar_dump.py COM5` |

Press `q` to quit. Add `--no-display` to run without a window and `--max-frames N` to stop after N frames.

Each run writes a CSV to `logs/` with one row per frame: detection, track, command and loop time. Add `--record` to save the overlay video beside it.

## With the simulator

Start ArduPilot SITL, then:

```
python -m followdrone.app --source webcam --mavlink udp:127.0.0.1:14550
```

This connects and shows the vehicle's flight mode, but sends nothing. Add `--live` to send velocity commands. Move the marker in front of the webcam and the simulated drone turns and moves to follow it.

## Safety rules in the code

- Nothing is sent without `--live`.
- With `--live`, commands go out only while the vehicle is in GUIDED mode. Switching out of GUIDED on the radio takes control back.
- The code never arms, takes off or changes mode.
- Target lost: the command goes to zero. Target predicted but not seen: turn only.
- First tests on the real drone: propellers off.

## Layout

| File | Job |
|---|---|
| `followdrone/camera.py` | Frame sources: webcam, video file, GStreamer, synthetic scene |
| `followdrone/detector.py` | ArUco marker, colour blob, person (OpenCV HOG) |
| `followdrone/tracker.py` | Kalman filter on the target centre; coasts through short gaps |
| `followdrone/controller.py` | Three PID loops: yaw, climb, forward |
| `followdrone/mavlink_io.py` | Velocity and yaw-rate commands to ArduPilot |
| `followdrone/radar_ld2450.py` | Parser for the HLK-LD2450 radar frames |
| `followdrone/telemetry.py` | Overlay and CSV log |
| `followdrone/app.py` | The loop and the command line |
| `followdrone/config.py` | Every setting and its default |
| `config/default.yaml` | Settings for the PC |
| `config/radxa.yaml` | Leftover from an earlier plan, see below |
| `scripts/` | Marker printer, setup check, detector benchmark, radar dump |
| `tests/` | 26 tests: controller, tracker, radar parser, MAVLink gating, and the whole loop on the synthetic scene |

## On the drone's computer

The drone's computer is a Raspberry Pi 5 with an AI HAT+ 2 and a Camera Module V2. This code has not run on it yet.

The code was first written when the plan was a Radxa ZERO 3W. Two things are left over from that:

- `config/radxa.yaml` is an untested starting configuration for that board. It is kept as a pattern for the Pi 5 configuration, which is not written yet.
- Some comments still say "Radxa" where they mean "the drone's computer".

## Not done yet

- **Pi 5 camera pipeline.** The camera source for the Pi's camera is not written.
- **Person detector.** The HOG detector is a stand-in. The plan is a small neural network on the AI HAT+ 2 behind the same `detect(frame)` interface.
- **Camera calibration.** Range from the marker uses a field-of-view guess (`hfov_deg`). Calibrate the real camera and replace it.
- **Radar.** The parser matches the manual's frame format; it has not seen a real module yet.
- **Gains.** The PID numbers are starting values; tune them in SITL, then in flight.
- **Radar and camera fusion, precision landing.** Later projects; the tracker and the marker detector are the pieces they build on.

Known problems in the controller and the MAVLink link are listed in the [project README](../README.md#known-problems).
