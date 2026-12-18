# Follow drone

A 7-inch quadcopter that finds a target with an onboard camera and follows it.

![CAD model of the follow drone, revision 6](docs/images/render.png)

A Raspberry Pi 5 on the drone reads the camera, finds the target in each frame, and sends velocity commands to an ArduPilot flight controller over MAVLink. The pilot arms, takes off and switches into GUIDED mode from the radio; switching out of GUIDED takes control back.

## Status

**Nothing here has flown.** This is a project in progress, and the table says how far each part has got.

| Part | State |
|---|---|
| Vision pipeline (camera, detector, tracker, controller, MAVLink output) | Runs on a PC with a webcam, a video file, a built-in test scene or a closed-loop simulation that follows a walking person. 73 tests pass. |
| Target detectors | Printed ArUco marker and colour blob work. A YOLOv8 person detector runs on the CPU through OpenCV. It tracks several people at once and stays locked on one. |
| Neural-network person detector on the AI HAT+ 2 | Not started. |
| Running on the Raspberry Pi 5 | Code and settings written (picamera2 camera source, `config/pi5.yaml`), tested against a stand-in for the camera library. Not run on the Pi yet. |
| Simulator (ArduPilot SITL) | Flown against ArduCopter SITL: follows a walking person, sends nothing outside GUIDED, picks the person up again on switching back, holds still on low battery. See [`vision/`](vision/README.md#results-against-ardupilot-sitl). |
| Airframe CAD | Revision 6: the printed nose (option 4C, with the radar sliding in, open front and back, held by an M3 bolt and nut) and GPS bracket are in the model, and the front screws are where David's photos put them. Passes its dimension, photo and collision checks (see [`cad/`](cad/)). |
| 3D-printed parts | GPS bracket and three versions of the Pi deck with camera and radar nose printed. Not fitted yet. See [`printed-parts/`](printed-parts/). |
| Flight testing | Not started. |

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
| Radar (optional) | Hi-Link HLK-LD2450 |
| Battery | 6S 2000 mAh |
| Also on board | Remote ID module, 5 V BEC for the Pi |

Estimated weight from published part weights and the slicer weights of the printed parts: 864 g without the battery, 1,203 g with it (revision 6, from [`cad/facts.json`](cad/facts.json)).

![Where each part sits (drawn for revision 4; the Pi deck and nose have changed since)](docs/images/layout.png)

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

The airframe is written as code: one Python file builds 112 unique parts and places 182 of them, and scripts check the result before anything is exported.

| Check | Result | Output |
|---|---|---|
| Published dimensions (frame, motors, boards, battery) | 24 of 24 within tolerance | [`cad/results/verify.txt`](cad/results/verify.txt) |
| Frame outline against 8 product photos | Overlap 0.89 to 0.93 (1.00 would be a perfect match) | [`cad/results/match.txt`](cad/results/match.txt) |
| Collisions | 182 placed parts, 367 neighbouring pairs tested, 44 pairs share more than 1 mm3 | [`cad/results/clash.txt`](cad/results/clash.txt) |

None of the 44 is two rigid parts colliding. Each one is a wire, cable, strap, foam pad or surface marking drawn through its neighbour, or a screw inside the post it threads into.

What the model says about the layout:

- Overall size 340 x 417 x 94 mm.
- The flight stack is 17.4 mm tall in a 20 mm bay.
- Smallest gap from any part to a propeller's swept circle: 12.4 mm. Propeller to propeller: 21.9 mm.
- The centre of gravity is 13.7 mm ahead of the centre of thrust.

| | |
|---|---|
| ![Top view with propeller clearance](docs/images/top.png) | ![Side view with heights](docs/images/side.png) |
| ![Computer stack and camera](docs/images/stack.png) | ![Battery and power connector](docs/images/battery.png) |

**Still estimates, to be measured on the real frame before printing anything:**

- The bay width at the ESC. The model leaves 0.2 mm of spare room (44.2 mm against a 44.0 mm board), and that figure comes from photos.
- The rear battery-strap slot. It traces at 14 mm long and the strap is drawn 20 mm wide.
- The gap between the battery and the Pi stack, 1.7 mm in the model.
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
- Target lost: it turns towards where the target was last seen for a few seconds without moving, then holds still.
- First tests on the real drone are with the propellers off.

The full list, with where each rule lives in the code, is in the [code guide](CODE_GUIDE.md#safety-rules-and-where-they-live).

## Known problems

Found by running the controller against a simulated target. None is fixed yet.

1. **Turn commands flicker near the centre.** The PID takes its derivative after the dead zone is applied, so the derivative jumps each time the error crosses the edge of the dead zone.
2. **The forward speed limit is 1 m/s.** That is slower than walking pace, so the drone would fall behind a person walking away.
3. **The forward loop overshoots.** Its integral term carries it past the target range.
4. **The GUIDED check is slow to update.** The flight mode is read from heartbeats, which arrive about once a second.
5. **Commands are capped at 20 Hz on a 30 Hz loop.** Every third command is dropped, so their spacing is uneven.

## Next steps

1. Fix the five problems above and tune the gains in SITL.
2. Write the Raspberry Pi 5 camera pipeline and calibrate the camera.
3. Add a neural-network person detector on the AI HAT+ 2 behind the existing `detect(frame)` interface.
4. Measure the real frame against the model, then print the Pi deck and the nose mount.
5. Bench tests with the propellers off, then first hover tests.
6. Later: radar and camera fusion, precision landing.

## Credits and notes

- The frame is iFlight's Chimera7 ECO. The model of it here was built independently from the published dimensions and product photos, to check that the other parts fit. It is not iFlight's CAD and it is not exact. The product photos are not in this repository.
- Bought parts are drawn as simple blocks at their published sizes. Product names belong to their makers.
- The 3D viewer file includes [three.js](https://threejs.org/) r128, under the MIT licence.
