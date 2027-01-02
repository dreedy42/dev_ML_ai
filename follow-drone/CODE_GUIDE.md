# Code guide: how the follow drone works

A plain-English tour of the code in this folder. Read it top to bottom once, with the files open beside it. Nothing here needs the drone, a camera or a flight controller: the tests and the simulation run on any PC.

## What is in this folder

| Folder | What it is | Language |
|---|---|---|
| [`vision/`](vision/) | The code that will run on the Raspberry Pi: camera in, velocity commands out. Most of this guide is about it. | Python |
| [`cad/`](cad/) | The whole drone as a 3D model, built by code, plus the checks and the STEP export. | Python (CadQuery) |
| [`printed-parts/`](printed-parts/) | The parts you 3D-print: the GPS bracket and the Pi deck with the camera and radar nose. | Python (CadQuery) |
| [`docs/`](docs/) | The CAD modelling guide and the pictures used in the READMEs. | Markdown |

## The idea in one paragraph

ArduPilot flies the drone. It keeps it level, holds its height and position, and can be told "move at this speed". The Pi's job is only to decide what speed to ask for. Thirty times a second it takes a picture, finds the person, works out where they are compared with where the drone is pointing, and sends three numbers back to ArduPilot: go forward or back this fast, climb or descend this fast, turn this fast. ArduPilot only listens while the pilot has the drone in GUIDED mode. Flipping the mode switch on the radio takes control back at once.

```
camera -> detector -> tracker -> target lock -> controller -> behaviour -> MAVLink -> ArduPilot
 picture   boxes       numbered   the one        speeds to     follow,      over the    flies it
                       targets    being followed follow it     search, hold serial wire
```

## One frame, step by step

This is the loop in [`vision/followdrone/app.py`](vision/followdrone/app.py), function `run`. It happens about every 33 ms.

1. **Get a picture.** `source.read()` returns the picture and the time it was taken. On the Pi it comes from the camera through picamera2; on a PC from a webcam, a video file or a drawn test scene. If a live camera misses a picture, the loop waits up to `camera.dropout_s` (1 s) with the drone told to hold still.
2. **Read the flight controller.** `vehicle.poll()` reads every message ArduPilot has sent since the last picture: the flight mode, how the drone is leaning (roll and pitch), its heading, height, speed and battery.
3. **Find candidates.** `detector.detect_all(frame)` returns a box for everything that looks like a target. For a printed marker it also returns the distance.
4. **Track them.** `tracker.update(...)` matches this frame's boxes to the targets it already knew, smooths the jitter, gives each target a number that stays the same, and keeps predicting a target for up to 0.7 s when the detector misses it.
5. **Pick the one to follow.** `selector.update(...)` locks on to one numbered target and stays with it. If that target disappears, it only takes back a target that looks the same.
6. **Work out the speeds.** `controller.step(...)` turns the target's place in the picture into angles over level ground, then runs three small control loops: turn, climb, forward. It also adds the target's own walking speed so the drone keeps pace.
7. **Decide what to do.** `behaviour.step(...)` chooses between following, searching (turning towards where the target was last seen), and holding still. It also applies the hard limits: height floor and ceiling, battery, lost link.
8. **Send.** `vehicle.send(cmd)` sends the command over MAVLink, but only if sending is switched on (`--live`) and the drone is in GUIDED.
9. **Log.** One row per frame goes into a CSV file in `logs/`, and the picture is drawn with boxes and numbers (the overlay).

## The files, in the order a frame meets them

All in [`vision/followdrone/`](vision/followdrone/). Each file starts with a docstring saying what it does; read that first.

| File | Read it for | Key names |
|---|---|---|
| `config.py` | Every setting and its default, with a comment on each. A YAML file in `vision/config/` changes only what it lists. | `Config`, `load_config` |
| `camera.py` | Where pictures come from, and the camera model that turns pixels into directions. | `open_source`, `Intrinsics` |
| `detector.py` | Four ways to find a target: ArUco marker, colour blob, OpenCV's person detector, YOLOv8. | `make_detector`, `Detection` |
| `tracker.py` | Kalman filters that smooth positions and keep each target's number. | `MultiTracker`, `Track` |
| `appearance.py` | A colour "fingerprint" of a person's upper body, to recognise them again. | `HsvHistogram` |
| `selector.py` | Which track is the target, and staying with it. | `TargetSelector` |
| `geometry.py` | Pixel to angle, with the drone's lean taken out. | `pixel_bearing`, `Attitude` |
| `controller.py` | The three PID loops and the feed-forward. | `FollowController`, `Pid`, `Command` |
| `planner.py` | Optional: plans the forward speed about 4 s ahead (model predictive control). | `Planner` |
| `predict.py` | Where the person is going: a guess for while they are out of sight. | `Predictor` |
| `behaviour.py` | Follow, search, hold, and the safety limits. | `Behaviour` |
| `obstacles.py` | Walls, trees and other things: turns the depth network's picture into metres, remembers what it saw where, and slows or stops the drone. Off unless `obstacles.enabled` is on. | `Guard`, `Sight`, `SpaceMap` |
| `height.py` | The camera's check on the height reading: warns, and climbs back slowly when the drone has sunk. | `HeightCheck` |
| `mavlink_io.py` | Talking to ArduPilot: commands out, state in. | `MavlinkVehicle`, `DryRunVehicle` |
| `telemetry.py` | The overlay, the live page's numbers and the CSV log. | `draw_overlay`, `live_state`, `RunLog` |
| `blackbox.py` | The flight logger: a program of its own that records what the Pi was doing, and names the cause of a freeze. | `mark`, `Box`, `record`, `explain` |
| `people.py` | Short, lasting numbers for everybody in view, for the page and the overlay only. | `People` |
| `shelf.py` | Shared memory between the follow program and the live page in flight, and who has the camera. | `Shelf`, `CameraClaim` |
| `page.py` | The live page as a program of its own, for flying. Shows the bare camera while nothing follows. | `serve`, `look` |
| `stream.py` | Serves the live page (`web/live.html`) and sends it each picture with its numbers. | `LiveView` |
| `app.py` | The loop that joins everything, and the command-line options. | `run`, `main` |
| `sim.py` | A pretend world: a walking person and a drone that moves like a quadcopter, with the real code in the loop. | `simulate` |
| `calibration.py` | Measuring the real camera from chessboard pictures. | `calibrate` |
| `radar_ld2450.py` | Reading the HLK-LD2450 radar over serial. Not used by the loop yet. | `FrameReader` |

The scripts in [`vision/scripts/`](vision/scripts/) are small programs that use these files: `simulate.py` (the closed-loop simulation), `sitl_follow.py` (the same code against ArduPilot's own simulator), `make_video.py` (turns a recorded SITL run into a video), `calibrate_camera.py`, `make_marker.py`, `benchmark.py`, `check_setup.py`, `radar_dump.py`.

The tests in [`vision/tests/`](vision/tests/) are the best examples of how each part is used. Each test name is a sentence saying what it checks, for example `test_target_to_the_right_yaws_clockwise`.

## Five ideas the code is built on

### 1. Angles over the ground, not pixels

The camera is bolted to the frame. To fly forward a quadcopter tips its nose down, so the camera tips too and the person slides up the picture even though nothing in the world moved. If the code steered by pixels it would chase its own lean.

[`geometry.py`](vision/followdrone/geometry.py) fixes this. It turns a pixel into a ray out of the lens, rotates that ray by the camera's fixed tilt (15° down on the drone) and then by the drone's roll and pitch from ArduPilot. What is left is two angles over level ground: **azimuth** (how far right of the nose) and **elevation** (how far above the horizon). The controller only ever sees those.

### 2. The Kalman filter (tracker.py)

A detector's boxes jitter by a few pixels and sometimes vanish for a frame. A Kalman filter keeps a best guess of where the target is and how fast it is moving, plus how sure it is. Each frame it **predicts** (moves the guess on by speed × time, and becomes less sure), then **corrects** (pulls the guess towards the new box, more if the box is trustworthy). The result is a smooth position and a speed that was never measured directly. When the detector misses, the prediction carries on for a short time; the track is then called **coasting**.

The same filter, in metres on the ground instead of pixels, is used again in `controller.py` (`TargetMotion`) to estimate how fast the person is walking.

### 3. PID loops (controller.py)

A PID turns an error into a command. Here there are three:

| Loop | Error | Command | Default gains |
|---|---|---|---|
| yaw | azimuth, radians (target to the right is +) | turn rate, rad/s | kp 2.0, kd 0.25 |
| climb | angle below the wanted sight line | climb speed, m/s | kp 1.5, kd 0.1 |
| forward | distance minus 8 m | forward speed, m/s | kp 0.5, kd 0.15 |

**P** pushes in proportion to the error. **D** reacts to how fast the error is changing, which stops overshoot. **I** (not used yet, ki = 0) adds up past error to remove a steady offset. The `Pid` class adds four practical details: a dead zone so noise does not twitch the drone, a smoothed derivative, no integral wind-up while the output is at its limit, and a limit on how fast the output may change (an acceleration limit).

### 4. Feed-forward: match the person's speed

A loop that only looks at distance has to fall behind before it moves at all, so it always trails. The controller therefore estimates the person's own velocity over the ground (where the camera sees them, plus where ArduPilot says the drone has moved) and adds it straight to the forward command. In the simulation this cut the median distance error from 2.24 m to 0.66 m. The setting is `follow.feed_forward` (1.0 = match fully, 0 = off).

That speed can go wrong on its own: the angle to the head jumps when the drone tips, the drone answers the jump by tipping again, and it rocks while the person stands still. With `follow.pace_slack` above 0 (the backyard files) the speed comes from the size of the person's box instead, which hardly changes when the drone tips, and the head only sets limits to it, because hidden legs shrink the box. See `FollowController._pace`.

### 5. Planning ahead (planner.py, off by default)

The loops above answer what they see now. A command takes about 0.24 s to start working, and then the speed follows with a time constant of 0.34 s, so they are always a little late. With `follow.planner.enabled` the forward speed comes from model predictive control (MPC) instead: the code rolls that delay and lag forward, works out the best speeds for the next 4 s, flies only the first bit, and plans again with the next picture.

Each plan has two endings. In one the person goes on and slowly comes to a stop, and the drone should end up at the wanted distance. In the other they turn round this moment and run at the drone, which notices 0.8 s later and backs away. The first command has to suit both, so the drone is fast only where it can still get out of the way. It is a small quadratic program, solved with plain numpy in the same number of steps each time.

The normal command is still worked out for every picture. It flies instead when a plan fails or plans keep being late, and when somebody comes at the drone the faster of the two ways back counts. The minimum range and the acceleration limits come after the planner, so it cannot get round them. The drone may back away fast only over ground it has just flown over (`FollowController._look_back`).

### 6. GUIDED mode and MAVLink

MAVLink is the message format ArduPilot speaks over the serial wire. The code sends one message type, `SET_POSITION_TARGET_LOCAL_NED`, with the velocity and turn-rate fields used and everything else masked off (`VELOCITY_YAWRATE_MASK`). Directions follow ArduPilot's convention: x forward, y right, **z down** (so climbing is a negative `vz`), turn rate positive clockwise.

ArduPilot only acts on these messages in GUIDED mode, and the code also refuses to send them outside GUIDED. The pilot arms, takes off and switches to GUIDED from the radio; the code never does any of those.

## Safety rules, and where they live

| Rule | Where |
|---|---|
| Never arms, takes off, lands or changes mode | `mavlink_io.py` (there is no code for it) |
| Sends only with `--live`, only in GUIDED, only while ArduPilot's own heartbeat is arriving | `MavlinkVehicle.send`, `poll` |
| Never moves towards the target inside 4 m (`follow.min_range_m`) | `FollowController.step` |
| Does not close in on a person who is partly hidden or cut off by the picture edge | `FollowController._distance` |
| Holds still when the height or the attitude is missing or old | `MavlinkVehicle.alt_m`, `attitude_ok`, `Behaviour.step` |
| Holds still when the AI HAT does not answer | `HailoNetwork.run`, `app.run` |
| Climbs back to `behaviour.min_alt_m` when pushed or handed over below it | `Behaviour.limit` |
| Handed over at 1 m or lower, holds still: no take-off, no skimming along the ground | `Behaviour.step` |
| Warns when `GUID_TIMEOUT` on the flight controller is above 1 s | `MavlinkVehicle.poll` |
| Never waits long for a frozen camera | `Picamera2Source.read` |
| Never descends below `behaviour.min_alt_m` or climbs above `max_alt_m` | `Behaviour._limit` |
| Battery below `battery_min_v` for `battery_low_s`, or below `battery_min_pct`: holds still until the pilot takes over, even if the reading recovers | `Behaviour.step` |
| Target lost: turns 45 degrees at most, never when they were straight ahead, then holds | `Behaviour.step` |
| Somebody standing where the lost target cannot have got to is never taken for them | `TargetSelector._can_be_there` |
| Two people who look alike: does not guess | `TargetSelector._recognise` |
| Camera stops: holds still, then ends the run | `app.run` |
| On exit, also when the terminal closes, sends one last zero command before anything else | `app.run`, `MavlinkVehicle.close` |

And one rule the pilot must follow: **centre the throttle stick before switching out of GUIDED.** LOITER reads a low stick as "descend"; in ArduPilot's simulator that landed the drone hard.

## Running it from VS Code

Open the repository folder (File > Open Folder) and pick a Python that has `vision/requirements.txt` installed, with the interpreter button at the bottom right. On David's laptop, the **Open the code in VS Code** file in the Follow Drone folder on the Desktop does both: it opens this project with the Python already set up in `Downloads\follow-drone\.venv`.

- **Tests:** the flask icon on the left (Testing), then run all. All of them should pass.
- **Terminal** (Terminal > New Terminal), then:

```
cd follow-drone\vision
python -m pytest                              # all the tests, one to two minutes
python scripts\simulate.py --display          # watch the code follow a simulated person
python scripts\simulate.py --all              # every walking pattern, scored
python -m followdrone.app --source synthetic  # the whole loop on a drawn test scene
python -m followdrone.app --source webcam --detector aruco   # your webcam and a printed marker
```

## Where to make changes

- **A setting** (distance to hold, speed limit, height limits): change it in `vision/config/default.yaml` for the PC or `vision/config/pi5.yaml` for the drone. Every setting is listed with its default in `config.py`.
- **A gain:** the `yaw`, `climb` and `forward` blocks under `follow`. Change one at a time and run `simulate.py --all` before and after; the numbers tell you if it got better.
- **A new detector:** write a class with `detect_all(frame)` returning a list of `Detection`, and add it to `DETECTORS` in `detector.py`. Nothing else changes.
- **After any change:** run the tests. If you change the controller or behaviour, also run `simulate.py --all` and `simulate.py --gust 1.2` (the windy run): a change can pass every test and still make the follow worse.

## Words used in the code

| Word | Meaning |
|---|---|
| azimuth | angle of the target to the right of the drone's nose |
| elevation, depression | angle above, or below, the horizon |
| attitude | the drone's roll, pitch and heading |
| bearing | azimuth and elevation together |
| coasting | a track running on its prediction because the detector missed |
| confirmed | a track seen in at least 3 frames, so probably real |
| dry run | everything computed and logged, nothing sent |
| feed-forward | adding the target's own speed instead of waiting for an error |
| GUIDED | the ArduPilot mode in which it obeys a companion computer |
| heartbeat | a message ArduPilot sends once a second to say it is alive and which mode it is in |
| intrinsics | the camera's focal length and centre, in pixels |
| NED | north, east, down: ArduPilot's directions |
| SITL | software in the loop: ArduPilot's real flight code running on a PC as a simulator |
| slew limit | the most an output may change per second |
