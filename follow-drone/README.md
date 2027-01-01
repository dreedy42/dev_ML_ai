# Follow drone

A 7-inch quadcopter that finds a target with an onboard camera and follows it.

![CAD model of the follow drone, revision 6](docs/images/render.png)

A Raspberry Pi 5 on the drone reads the camera, finds the target in each frame, and sends velocity commands to an ArduPilot flight controller over MAVLink. The pilot arms, takes off and switches into GUIDED mode from the radio; switching out of GUIDED takes control back.

## Status

**The drone flies by hand. It has not followed anyone yet.** The table says how far each part had got on 23 December 2026.

| Part | State |
|---|---|
| Vision pipeline (camera, detector, tracker, controller, MAVLink output) | Runs on a PC with a webcam, a video file, a built-in test scene or a closed-loop simulation that follows a walking person. 73 tests pass. |
| Target detectors | Printed ArUco marker and colour blob work. A YOLOv8 person detector runs on the CPU through OpenCV. It tracks several people at once and stays locked on one. |
| Neural-network person detector on the AI HAT+ 2 | Written, and first run on the Pi's AI HAT+ 2 on 18 December. It is in [pull request 3](https://github.com/dreedy42/dev_ML_ai/pull/3), not merged here yet. |
| Running on the Raspberry Pi 5 | Code and settings written (picamera2 camera source, `config/pi5.yaml`), tested against a stand-in for the camera library. The camera works on the Pi, but the full program has not been run with it there yet. |
| Simulator (ArduPilot SITL) | Flown against ArduCopter SITL: follows a walking person, sends nothing outside GUIDED, picks the person up again on switching back, holds still on low battery. See [`vision/`](vision/README.md#results-against-ardupilot-sitl). |
| Airframe CAD | Revision 6, updated on 23 December to match the drone: GPS bracket D3, camera and radar nose option 4G, and the regulator and USB-C cable that power the Pi. Passes its dimension, photo and collision checks (see [`cad/`](cad/)). |
| 3D-printed parts | GPS bracket D3 is printed and on the drone. Nose option 4G was printed on 23 December; the camera has not been tried in it yet. See [`printed-parts/`](printed-parts/). |
| Flight testing | Flown by hand in Stabilize and AltHold on 22 and 23 December, without the Pi on board. Loiter (GPS position hold) went wrong on the first try because the compass was mounted backwards. That is fixed and checked on the ground, and Loiter is the next flight. The follow code has not flown the drone. |

## How it works

```mermaid
flowchart LR
    CAM[Camera] --> DET[Detector<br/>marker, colour or person]
    DET --> TRK[Tracker<br/>Kalman filter]
    TRK --> CTL[Controller<br/>three PID loops]
    CTL -->|velocity and yaw rate<br/>over MAVLink| FC[Flight controller<br/>ArduPilot in GUIDED]
    RC[Pilot's radio<br/>mode switch] -.->|takes control back| FC
```

| Stage | What it does |
|---|---|
| Detector | Finds the target in one frame and returns its centre, size and, when it can, its range. |
| Tracker | One Kalman filter per person or marker, so each keeps the same id. Locks on to one target, takes it back after a gap only if its colours match, and coasts through short gaps. |
| Controller | Three PID loops. Target left or right of centre: turn. Above or below: climb or descend. Too far or too close: move forward or back. |
| MAVLink output | Sends body-frame velocity and yaw rate. Sends nothing unless started with `--live`, and then only while the vehicle is in GUIDED. |

The code never arms, takes off or changes flight mode.

## Hardware

| Item | Part |
|---|---|
| Frame | iFlight Chimera7 ECO, 7-inch, 327 mm motor to motor |
| Motors | EMAX ECO II 2807 1300KV |
| Propellers | HQProp 7 x 4, three-blade |
| Flight controller and ESC | MicoAir743 V2 with a MicoAir 55 A ESC, running ArduPilot |
| Onboard computer | Raspberry Pi 5 with Active Cooler and AI HAT+ 2 |
| Camera | Arducam 8 MP IMX219 autofocus (B0393), tilted 15° down on the nose |
| GPS and compass | MicoAir M10G-5883 |
| Receiver | RadioMaster XR1 |
| Radar (optional) | Hi-Link HLK-LD2450. Not wired yet. |
| Battery | 6S 2000 mAh |
| Also on board | Remote ID module; Matek BEC12S-PRO regulator, which feeds the Pi 5 V through its USB-C socket |

Estimated weight from published part weights and the slicer weights of the printed parts: 873 g without the battery, 1,212 g with it (from [`cad/facts.json`](cad/facts.json)).

![Where each part sits](docs/images/layout.png)

## What is in this folder

| Folder | Contents |
|---|---|
| [`vision/`](vision/) | The onboard code and its tests. About 3,400 lines of Python, plus 1,000 lines of tests. A [code guide](CODE_GUIDE.md) walks through it. |
| [`cad/`](cad/) | The aircraft as a CadQuery model, the scripts that check and export it, the STEP files and a 3D viewer. |
| [`printed-parts/`](printed-parts/) | The parts to 3D-print, their design and check scripts, STL files, and [how to use the printer](printed-parts/HOW_TO_PRINT.md). |
| [`docs/`](docs/) | The [CAD modelling guide](docs/CAD_modeling_guide.md) and the pictures used on this page. |

## Try the vision code

It needs Python 3 and no drone. On Windows:

```
cd follow-drone/vision
py -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
pytest
python -m followdrone.app --source synthetic
```

The last command opens a window with a drawn target moving on a known path, the detection, the track and the commands the drone would be given. Nothing is sent anywhere. Webcam, marker and simulator commands are in the [vision README](vision/README.md).

## The CAD model

The airframe is written as code: one Python file builds 106 unique parts and places 170 of them, and scripts check the result before anything is exported.

| Check | Result | Output |
|---|---|---|
| Published and measured dimensions (frame, motors, boards, battery, printed parts) | 31 of 31 within tolerance | [`cad/results/verify.txt`](cad/results/verify.txt) |
| Frame outline against 8 product photos | Overlap 0.86 to 0.91 (1.00 would be a perfect match) | [`cad/results/match.txt`](cad/results/match.txt) |
| Collisions | 170 placed parts, 332 neighbouring pairs tested, 29 pairs share more than 1 mm³ | [`cad/results/clash.txt`](cad/results/clash.txt) |

None of the 29 is two rigid parts colliding. Each one is a wire, cable, strap or the rubber battery pad drawn through its neighbour, or a screw inside the post it threads into.

What the model says about the layout:

- Overall size 340 x 417 x 107 mm.
- The flight stack is 17.4 mm tall in a 20 mm bay.
- Smallest gap from any part to a propeller's swept circle: 8.7 mm, from the printed nose to the front-left propeller. Propeller to propeller: 21.9 mm.
- The centre of gravity is 12.8 mm ahead of the centre of thrust.
- About 8 minutes of hovering on the 6S 2000 mAh battery, worked out from the motor maker's thrust table.

| | |
|---|---|
| ![Top view with propeller clearance](docs/images/top.png) | ![Side view with heights](docs/images/side.png) |
| ![Computer stack and camera](docs/images/stack.png) | ![Battery and power connector](docs/images/battery.png) |

**Still estimates, to be checked on the real drone:**

- The gap between the nose and the front-left propeller. Turn the propeller by hand past the nose before the first flight with it on.
- The gap between the battery and the Pi stack, 1.7 mm in the model.
- Where the 5 V regulator sits in the rear bay. Its size is the maker's.
- The heights inside the GPS, which decide how deep it sits in the bracket's 3 mm rim.
- Side-panel detail, exact arm-bolt positions, bumper thickness, and the slots hidden under the battery pad.

To look at the model:

- **In a browser:** download [`cad/viewer/FollowDrone_v6_3D_viewer.html`](cad/viewer/FollowDrone_v6_3D_viewer.html) and open it. It is one 5 MB file that works offline: rotate, explode, hide groups, point at a part for its name.
- **In CAD:** open [`cad/step/FollowDrone_7in_v6_grouped.step`](cad/step/FollowDrone_7in_v6_grouped.step) in SolidWorks, Fusion, FreeCAD or Onshape. Parts keep their names and colours and sit in five groups that can each be hidden.

![3D viewer, exploded](docs/images/viewer_exploded.png)

How the model was built, step by step, is in the [CAD modelling guide](docs/CAD_modeling_guide.md). How to re-run it is in the [CAD README](cad/README.md).

## Safety rules in the code

- Nothing is sent to the flight controller without `--live`.
- With `--live`, commands go out only while the vehicle is in GUIDED mode and its own heartbeat is arriving.
- The code never arms, takes off, lands or changes mode. The pilot does that from the radio.
- It never moves towards the person inside 4 m, never goes below the height floor, and holds still on a low battery until the pilot takes over.
- Target lost: it stops, turns at most 45 degrees towards where the target was last seen, and holds still after 3 to 6 s. Only somebody who looks right and stands where the target can have walked to is taken back.
- First tests on the real drone are with the propellers off.

The full list, with where each rule lives in the code, is in the [code guide](CODE_GUIDE.md#safety-rules-and-where-they-live).

## Known problems

Running the controller against a simulated target turned up five problems. Four are fixed: turn commands that flickered at the edge of the dead zone, a forward speed limit below walking pace, a forward loop that ran past the target range, and every third command being dropped. One is left:

- **The GUIDED check is slow to update.** The flight mode is read from heartbeats, which arrive about once a second, so the code can go on sending for up to a second after the pilot switches away. ArduPilot ignores those commands outside GUIDED, so they do not move the drone.

## Next steps

1. Fly Loiter by hand.
2. Fit nose option 4G with the Pi, camera and regulator. Check the front-left propeller clears it, then calibrate the compass again.
3. Run the whole program on the Pi: calibrate the camera, then connect the flight controller, with the propellers off.
4. Merge the AI HAT+ 2 person detector and test it on the bench.
5. First follow flights behind a large marker board on a pole, which is what `config/pi5.yaml` is set up for.
6. Later: radar and camera fusion, precision landing.

## Credits and notes

- The frame is iFlight's Chimera7 ECO. The model of it here was built independently from the published dimensions and product photos, to check that the other parts fit. It is not iFlight's CAD and it is not exact. The product photos are not in this repository.
- Bought parts are drawn as simple blocks at their published sizes. Product names belong to their makers.
- The 3D viewer file includes [three.js](https://threejs.org/) r128, under the MIT licence.
