# Follow drone: vision code

The onboard code for the follow drone. It finds a target in the camera image, keeps hold of that one target among everything else it sees, and turns its position into velocity commands for an ArduPilot flight controller.

```
camera -> detector -> multi-target tracker -> target lock -> controller -> behaviour -> flight controller (MAVLink)
                                                  ^                ^
                                        how the target looks   drone's lean, height and speed from the flight controller
```

Today it runs on a PC with a webcam, a video file, a built-in test scene, or a **closed-loop simulation** in which a person walks and the real code follows them. The whole program has not run on the drone's computer yet. The drone flies by hand, but this code has not flown it.

## Set up (Windows, VS Code)

Open this folder in VS Code (File > Open Folder), open a terminal, then:

```
py -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
pytest
```

All the tests should pass, in one to two minutes. They need no camera and no drone. `pytest -m "not slow"` skips the 15-second simulation test.

## Try it

| What | Command |
|---|---|
| Watch the code follow a simulated person | `python scripts/simulate.py --display` |
| Watch a run live in a browser, from the Pi or a PC | add `--no-display --stream` to any run, then open the address it prints. Bench only: it is refused with `--live` |
| The live page at every power-on, also in flight | on the Pi `bash scripts/live_page.sh on` (and `off`), and add `--share` to the follow command |
| The same, every walking pattern, scored | `python scripts/simulate.py --all` |
| Plot a simulated run | `python scripts/simulate.py --plot sim.png` (needs matplotlib) |
| Follow, mode switch and low battery against ArduPilot's own simulator | start ArduCopter SITL, then `python scripts/sitl_follow.py` |
| No hardware: a drawn target on a known path | `python -m followdrone.app --source synthetic` |
| Print a marker | `python scripts/make_marker.py --id 0` |
| Webcam, follow the printed marker | `python -m followdrone.app --source webcam --detector aruco` |
| Webcam, follow an orange object | `python -m followdrone.app --source webcam --detector color` |
| Webcam, follow a person with a neural network | `python -m followdrone.app --source webcam --detector yolo --model yolov8n.onnx` |
| Calibrate the camera | `python scripts/calibrate_camera.py --print-board`, then `--images "calib/*.jpg"` |
| Check a machine can run the code | `python scripts/check_setup.py` |
| Speed and accuracy of each detector | `python scripts/benchmark.py` |
| Radar on a USB serial adapter | `python scripts/radar_dump.py COM5` |

In the window, `q` quits and `r` drops the target so the next one in the middle of the picture is picked. Add `--no-display` to run without a window and `--max-frames N` to stop after N frames.

Each run writes a CSV to `logs/` with one row per frame: detections, the locked target, its bearing and distance, the drone's lean and height, the command, the behaviour state and the loop time. Add `--record` to save the overlay video beside it (AVI, which can still be opened after a power cut; VLC plays it).

### When the follow program freezes

Beside each `run_*.csv` a second program saves `logs/box_*.csv`: what the Pi was doing, ten times a second (`followdrone/blackbox.py`). After a freeze, ask it for the cause:

```
python3 -m followdrone.blackbox logs/box_20270101_144438.csv
```

It lists every freeze longer than 0.25 s with its likely cause (the whole Pi, the AI HAT, the camera, the card, or the follow program itself) and the readings behind it. The cause is a deduction from those readings, not a certainty.

- The follow loop only writes the time into shared memory at each step, in well under 0.01 ms per picture. The logger starts and stops with it, and follow goes on when the logger fails.
- It saves every two seconds, so a power cut loses about that much. It keeps at most 200 MB of its own logs, deletes the oldest, and writes nothing when less than 300 MB is free.
- It cannot read the AI HAT's temperature, because asking the chip could itself hold up the follow program. Voltage is read twice a second, so a shorter dip only shows in the Pi's own "low voltage earlier" flag.
- `log.box: false` in the settings switches it off.

To get the YOLO model: `pip install ultralytics`, then `yolo export model=yolov8n.pt format=onnx imgsz=640`.

### The live page

`--stream` serves one page (`followdrone/web/live.html`) that needs no internet. The video is soft and small, so it is not the main thing on the page. The main thing is the plan: the drone at the bottom, looking up the page, and everybody where their distance and direction put them. The bright part is what the camera can see, the dashed line is the distance it keeps, and it backs off inside the red part. `V` or a tap on the video swaps the two.

Everybody wears a number like a runner's bib: the same one on the video, on the plan and in the list, where nobody's place ever moves. The colours mean the same everywhere:

| Colour | Meaning |
|---|---|
| Green | The person it is locked onto. Only ever one |
| White | Somebody else, found in at least three pictures. Dashed while they are hidden |
| Yellow with a number | The person it is locked onto or looking for, hidden or out of sight at the moment. On the plan, "Last seen here" is where they were |
| Yellow "?" | Not sure: a low score (20 to 40 %), only just appeared, or a person re-ID has not recognized yet |
| A red band at the top | Needs the pilot: battery low, no flight controller, holding still for safety, a black picture or no live data |

The big word at the top says what it is doing: Following (commands go out), Locked on (they do not: you are flying, or it is a bench run), Hidden, Searching, Waiting, Lost, Choosing. It changes to Hidden only after 0.4 s without a find, so a picture or two missed does not make it flicker.

The page brightens a dim picture by itself, up to about four times in the shadows, and leaves a bright one alone. Only the page does this: the detector and `/stream` get the camera's own picture, so it costs no frame rate and adds no motion blur. It makes noise in a dark picture easier to see too, and it cannot show what the camera did not catch. A saved picture is the brightened one.

Everybody in view is tracked and numbered from 1; the drone still follows only one of them. Somebody who leaves and comes back within 30 s keeps their number if their clothes look the same (`people.py`). A number can still change when two people are dressed alike, when somebody comes back in very different light, or after more than 30 s away. Then the lowest free number is used again, possibly for somebody else.

Under the plan are the distance with its last minute, the height, the battery and the speed, each with the limit that goes with it. "Details" has the commands, the angles, and the camera and detector speed. The page is light because that reads best in the sun; `N` makes it dark, and the browser remembers. `M` hides the boxes, `S` saves the picture, `F` is full screen. A person's distance is worked out from how tall their box is, as if they were 1.7 m tall and standing. Somebody sitting or partly hidden is nearer than it says, also with a calibrated lens. Until the camera is calibrated (`camera.fx` in the settings) the lens is a guess: distances are then shown in whole metres, and the plan and the page's Details say they are rough. The page can only watch: nothing on it changes what the code does.

On the Pi camera the page gets a picture of 1640 x 1232 while the follow code keeps its own 640 x 480; the camera delivers both, and the big one is copied outside the follow loop. The camera's choices:

| Camera mode | Up to | Why, or why not |
|---|---|---|
| 1640 x 1232 (used) | 81 a second in 8 bits | The whole view, at a speed that tracking can use |
| 1920 x 1080 | 47 a second | A crop: 59 % of the width and 44 % of the height. People at the sides are lost, and a lens calibration made on the whole view no longer fits |
| 3280 x 2464 | 21 a second | The whole view and four times the pixels, but the follow code would get 21 pictures a second too, and each one is 24 MB to copy |

**In flight** the page is a separate program (`page.py`, started at power-on by `scripts/live_page.sh on`), because inside the follow program its threads would compete with the follow loop. With `--share` the follow loop copies its own 640 x 480 picture and the numbers into shared memory (`shelf.py`), at most about 15 to 20 times a second and only while somebody is watching. It never waits for the page, which only gets processor time that nothing else wants, and the camera runs with the same settings as without the page. Before the follow program starts, the page shows the bare camera picture; the follow program takes the camera from it when it starts. Only the Wi-Fi network the Pi was on when `live_page.sh on` was run can open the page. The rest of this section is about `--stream`.

`camera.view_size` sets another size for the page. The browser draws the marks. The follow loop only collects the numbers, and only while somebody has the page open. When the network cannot keep up, the pictures get smaller before they get fewer (at most 15, then 8, then 4 a second on a weak signal). A new viewer starts with small pictures, and each picture has to arrive before a newer one is sent, so a weak link shows fewer pictures instead of old ones. After a dropout the page reconnects by itself. "Pictures shown" on the page is what reaches the browser, "Pictures searched" is how many the detector gets through. `config/pi5_yolo_fast.yaml` aims for 40 a second with the smaller network. `/stream` on the same port is the bare picture as MJPEG.

With no flight controller connected, a person who stays away for longer than `selector.reacquire_s` is forgotten, and the next one is followed. In flight the code still waits for the pilot to switch into GUIDED again.

## How it works

For a slower, plain-English tour of the code, start with the [code guide](../CODE_GUIDE.md).


| Stage | File | What it does |
|---|---|---|
| Camera | `camera.py` | Webcam, video file, GStreamer, the Pi camera through picamera2 (with the autofocus locked), or the test scene. |
| Detector | `detector.py` | Returns every candidate in the frame: printed ArUco marker (with range), colour blobs, OpenCV's HOG person detector, or YOLOv8 through OpenCV's DNN module. |
| Tracker | `tracker.py` | A Kalman filter per target. Detections are matched to tracks, so each person keeps the same number from frame to frame, and a track coasts through short gaps. |
| Target lock | `selector.py`, `appearance.py` | Locks on to one track and stays with it. When it is lost, only takes back a target that looks the same (a colour signature of the upper body), refuses to guess between two look-alikes, and drops the lock if the tracker has drifted on to somebody else. A slower judge (CLIP, a vision-language model) can be plugged in for ties. |
| Geometry | `geometry.py` | Turns a pixel into a direction over the ground, taking out the camera's tilt and the drone's roll and pitch, so the drone's own lean does not look like the target moving. |
| Controller | `controller.py` | Three PID loops (turn, climb, forward) on angles and metres, plus a feed-forward that estimates the target's own velocity and matches it. |
| Behaviour | `behaviour.py` | Follow, search (turn towards where the target was last seen), or hold. Height floor and ceiling, battery floor, loss of the flight controller's heartbeat. |
| MAVLink | `mavlink_io.py` | Velocity and yaw-rate commands out; mode, attitude, height, velocity and battery in. |
| Simulation | `sim.py` | Draws what the drone's camera would see each frame, runs the real code on it, and moves the drone like a velocity-controlled quadcopter that leans to accelerate. |

## Results in the simulation

The simulated person walks for 70 seconds: 12 s north, a 90° turn, 12 s east, a 6 s stop, then jogs back towards the drone at 2.4 m/s. The drone starts 8 m behind at 3.5 m height and is told to hold 8 m. The camera sees each picture two frames late and the wind pushes the drone about. These numbers are from before December 28, with a 62° lens and a 3 m/s speed limit. `python scripts/simulate.py` now flies with the drone's own settings (`config/pi5.yaml`: the measured lens, 2 m/s), so its numbers differ; `--seed` changes the wind. Somebody jogging away at 2.4 m/s gets away from a drone limited to 2 m/s.

| Run | Target in view | Distance error, median | Distance error, 95 % | Closest | Pointing error, 95 % |
|---|---|---|---|---|---|
| Calm | 100 % | 0.68 m | 1.80 m | 5.3 m | 2.5° |
| Windy (gusts twice as strong) | 100 % | 0.74 m | 3.47 m | 3.7 m | 2.7° |
| Calm, without the feed-forward (measured before December 26) | 100 % | 2.24 m | 3.86 m | 4.1 m | 9.5° |

In six windy runs with different gusts, one came inside 4 m (3.7 m). The code never flies closer than 4 m by itself, but a gust or a person walking at the drone can close the gap.

What the runs showed:

- **Matching the target's velocity is what makes it work.** Without the feed-forward the drone has to fall behind before it moves at all: it trails by over 2 m, and it points about four times further off the person. It still stayed 4.1 m away when the person turned back, because the minimum-range rule stops it moving closer than 4 m.
- **A fixed camera fails in strong wind.** With gusts three times the calm level the drone leans up to 30° and the person leaves the top or bottom of the picture. That is the case for a gimbal.
- **A wide lens is not the cheap fix.** A 100° lens kept the person in the frame but made the 0.45 m marker too small to read at 8 m: in view 27 % of the time in the windy run.
- **Correcting for the drone's lean changed little at these leans** (about 12°). It matters in the windy runs and when braking hard, and costs nothing.

It is a check of this code, not of the aircraft: there are no aerodynamics, motors or ArduPilot in it.

## Results against ArduPilot SITL

`scripts/sitl_follow.py` flies the same code against ArduCopter's software-in-the-loop simulator (the stable SITL build from firmware.ardupilot.org). Here the drone is ArduPilot's own flight code: its GUIDED mode, velocity controller and position estimate. The follow code talks to it over MAVLink with sending switched on, as it will on the drone. Only the camera picture is drawn, from where ArduPilot believes the drone is and how it leans, so bad GPS or a disturbed compass does not show up in this test. A second link plays the pilot.

One 68-second run on ArduCopter 4.7.3, 2,040 frames, December 23, 2026:

| Stage | What happened |
|---|---|
| Following the walk, 5–28 s | Target in view 100 %. Distance error median 0.47 m, 95 % within 0.81 m. Pointing within 3.0° 95 % of the time. Never lower than 3.3 m. |
| Pilot switches to LOITER, 28–33 s | No command sent after the switch. 0 of 114 frames sent while in LOITER, and the code sat in IDLE. ArduPilot held the drone at 3.4 m. |
| Pilot switches back to GUIDED, 33 s | The code picked the person up again within one camera frame and carried on. |
| Following again, 36–55 s (includes the person jogging back towards the drone) | Target in view 100 %. Distance error median 0.70 m, 95 % within 1.37 m. Closest 5.9 m (the limit is 4 m). Never lower than 3.0 m (the floor is 3.0 m). |
| Pack reads 21.2 V, 55 s | The code stopped following 5.6 s later (the limit is 21.4 V for 5 s) and held still. Top ground speed afterwards 0.04 m/s, while the person walked on. |

What the first SITL run showed: the pilot's link switched to LOITER with the simulated throttle stick at the bottom, and the drone sank and hit the ground. GUIDED ignores the sticks, but LOITER reads the throttle stick as a climb rate. On the real drone the same thing happens if the throttle stick is left low while the code is flying. The run above centres the sticks first, as a pilot should (see the safety rules).

The camera picture and the person are still simulated, and SITL's quad is not this airframe. The gains need checking again in flight.

Everybody on the home network can watch. Telling the drone something (who somebody is, or a note for later) needs a code of six digits, which the Pi makes once: `scripts/live_page.sh on` prints it, and it is kept in `~/.followdrone-code`. Five wrong tries from one device make it wait a minute. `followdrone/say.py` lets four kinds of message through: correct a number, undo that, follow somebody (only with an explicit confirmation), and a note. None of them can take off, land, arm, or change the mode or the speed. The code travels unencrypted over the Wi-Fi, so it is only as private as the Wi-Fi password.

### Strong wind, December 26, 2026

The same SITL run with an 11 m/s wind and turbulence 8 (`SIM_WIND_SPD`, `SIM_WIND_TURB`), from three directions, with the code before and after each picture was paired with the lean it was taken at:

| Wind from | Before: person in view, 36–55 s | After: person in view, 36–55 s |
|---|---|---|
| 200° | 87 %, lost at the end | 93 % |
| 90° | 100 % | 100 % |
| 320° | 0 %, lost early on | 97 % |

Three runs each is a small sample. In calm air the two came out about the same. In both versions gusts pushed the drone below the 3 m floor (2.0 m at worst): the floor stops the code from asking for a descent, but it does not ask for a climb.

Later the same day, three ideas from other follow drones were tried on this version and left out (the first is now in use, see below):

- **Climbing back above the floor** (ArduPilot's avoidance code and PX4's follow mode do this). Starting 0.3 m above the floor, it kept all 10 runs at 3.0 m or higher while following, where the code without it dips to 2.6–2.9 m. But the higher drone points less well at a person close by, and came slightly closer to them (nearest point 4.6 m on average against 4.9 m in 12 runs, which may be chance). Starting at the floor itself, it made no difference that could be measured.
- **Braking harder than speeding up.** No clear benefit, and more lean.
- **Tilting the camera down more than 15°.** At 20° and 25° the person was lost more often.

One of those 12 runs without the changes came within 3.4 m of the person, inside the 4 m limit. In a wind this strong, do not count on the limit.

### Climbing back to the height floor, December 27, 2026

Calibrating the camera showed that it sees about 103° across and 75° up and down, not the 62.2° by 48.7° the runs above assumed. The same strong-wind run (11 m/s, turbulence 8), 36–55 s, repeated with the measured lens:

| | Without climbing back, 17 runs | Climbing back, 23 runs |
|---|---|---|
| Person in view, average (worst run) | 99.9 % (98 %) | 99.9 % (98 %) |
| Closest to the person, average (worst run) | 4.9 m (4.0 m) | 5.0 m (4.1 m) |
| Lowest height, average (worst run; the floor is 3.0 m) | 2.8 m (2.4 m) | 3.0 m (2.9 m) |

With the wider view, climbing back no longer costs aim, so `behaviour.floor_climb_rate` is on in `config/pi5.yaml`. The figures do not include the first seconds after take-over, where the drone can still dip below the floor. At 15 m/s with turbulence 12 it dips below the floor either way (2.2 m at worst with it, 1.9 m without) and in 2 of 10 runs came within 4 m of the person: do not fly near people in that.

A camera turned on its side was tried too. With this lens it gained nothing at 11 m/s, so it was left out.

### Watch a run

![A frame from the SITL video: the drone's camera, the view from above, and the status bar](../docs/images/sitl_video_still.png)

A second run, recorded for a video, came out the same to within 0.01 m (distance error median 0.45 m, then 0.38 m). To record one and turn it into a video:

```
python scripts/sitl_follow.py --record runs/sitl1           # with SITL running; saves the overlay video, a CSV and run.json
python scripts/make_video.py runs/sitl1 --out follow_sitl.mp4
```

The video is 1920 × 1080 and shows the drone's camera as the follow code sees it, the drone and the person from above with the camera's view, and ArduPilot's mode, the follow state, distance, height, speed and battery. Captions mark the pilot's switches and the battery drop, and the last card gives the run's numbers. It needs ffmpeg.

## People crossing and hiding

`tracker.py` and `selector.py` were compared before and after borrowing from other projects, with made-up detections (200 runs of 10 s for each case, 30 pictures a second). No camera picture or network is involved, so this shows how the logic copes, not how often a real camera will see these cases. The figure is the share of the time the code was following the right person; in brackets, the wrong one.

| What happens | Recognises by look? | Before | After |
|---|---|---|---|
| The network is unsure of the person for 1 s | no | 84 % | 89 % |
| | yes | 95 % | 97 % |
| Somebody crosses in front while it is unsure | no | 62 % (30 %) | 91 % (3 %) |
| The person is hidden for 1.5 s, somebody stands beside them | no | 41 % (50 %) | 78 % (6 %) |
| The same, and the other person is dressed alike | yes | 75 % (16 %) | 89 % (0 %) |
| Somebody dressed alike crosses in front | yes | 98.5 % (1.0 %) | 97.9 % (1.3 %) |
| The person is hidden for 1.5 s, nobody near | yes | 89 % | 89 % |

What changed:

- **Unsure detections keep a track alive.** A box scoring between `yolo.low_conf` and `yolo.conf` can continue a steady track it overlaps, but never starts one. The idea is from [ByteTrack](https://github.com/FoundationVision/ByteTrack) (Zhang et al., MIT).
- **Somebody seen next to the target is not the target**, and a returning person has to look right three times running. Both ideas are from [capstone-robot-follow](https://github.com/HellWalker-hub/capstone-robot-follow) (MIT).
- **Since December 28,** anybody seen apart from the target while the target is in plain view is ruled out for the rest of the lock, and a target that was only covered for a moment is taken back. In a new and harder set of made-up cases (10 kinds, 120 runs each) the time on the wrong person fell from 16.6 % to 2.6 %, and the time on the right one rose from 73 % to 84 %.
- **The first look is kept.** The stored look follows the light, but the one from the moment of the lock never drifts.

The code here is our own; only the ideas are borrowed. One cost: when a person is half hidden, an unsure box is short too, so the distance from their height is off by more (5.8 m instead of 5.0 m, 95 % of the time). The check against the angle to the head (see the safety rules) is there for this.

## How old is the picture?

By the time a command goes out, its picture is 50 to 100 ms old, and the drone has leaned and turned since. The code pairs each picture with the attitude from the moment it was taken (`geometry.AttitudeHistory`, `mavlink_io.ClockMatch`). It uses that to shift the tracks by the camera's own turning, so a gust does not throw the target off its track, and to avoid turning by an angle the drone has already turned.

The summary at the end of a run and the CSV give the numbers to watch: `work_ms` is the time spent after the picture arrives, `age_ms` is how old the picture was when its command was ready. `loop_ms` includes waiting for the camera, so it sits near 33 ms however fast the code is. A picture stamped more than 0.5 s ago, or in the future, is paired with the newest attitude instead.

## Safety rules in the code

- Nothing is sent without `--live`. `mavlink.live: true` in a settings file is refused without it.
- **Set `GUID_TIMEOUT` to 1.0 on the flight controller** (Mission Planner, full parameter list). It is how long ArduCopter flies on at the last speed when the commands stop, for example because the Pi has lost power. At the default of 3 s that was 7.8 m of travel at 2 m/s in SITL, more than the distance to the person allows; at 1 s it was 3.7 m. The program reads it with `--live` and warns when it is higher.
- **A stall stops the drone sooner.** When no new command has gone out for `mavlink.stall_stop_s` (0.3 s), a second thread sends zero speed. It cannot run while native code holds Python's interpreter lock, so keep `GUID_TIMEOUT` at 1.0. In the CSV, `stalled` marks the first row after it stepped in, `poll_ms`, `detect_ms` and `steer_ms` show which part was slow, and a large `watch_ms` means that the second thread was held up too.
- When the program ends in any way it can notice (Ctrl+C, `kill`, a closed terminal, a lost SSH session, an error), its last command is to stop. To let a run survive a lost SSH session, start it in `tmux` or with `nohup`.
- If the AI HAT does not answer within `hailo.timeout_ms` (200 ms), the drone holds still and the next picture is tried; after 1 s without an answer the run ends.
- With `--live`, commands go out only while the vehicle is in GUIDED mode and its heartbeat is arriving. Switching out of GUIDED on the radio takes control back. ArduPilot also ignores these commands outside GUIDED.
- The code never arms, takes off, lands or changes mode.
- It never moves towards the target inside `follow.min_range_m` and never descends below `behaviour.min_alt_m`.
- **Handed over between 1 m and the height floor, it climbs by itself** (to about 3.3 m with `config/pi5.yaml`), also when nobody is in view or the battery is low. At 1 m or lower it holds still, also with a person in view, so it never takes off.
- When the pack stays below `behaviour.battery_min_v` for `battery_low_s`, or the charge falls below `battery_min_pct`, it holds still, and stays holding even if the battery reading recovers, until the pilot switches out of GUIDED.
- It stops sending when the flight controller's own heartbeat stops. Heartbeats from other devices on the same link (a camera, a gimbal) do not count.
- If a live camera stops sending pictures, the drone is told to hold still; after `camera.dropout_s` (1 s) the run ends. The Pi camera is never waited for longer than `camera.read_timeout_s` (0.2 s) at a time, so a frozen camera cannot freeze the program.
- If the flight controller's height is missing or older than `mavlink.height_timeout_s` (1 s), the drone holds still, because the height limits cannot work without it. The code keeps asking for the height, and following carries on when it returns.
- The same goes for its attitude (lean and heading).
- If the low-voltage stop is switched on but no voltage arrives, or it stops arriving, the program prints a warning. It does not stop the follow.
- A person's distance is worked out twice: from how tall they look, and from the angle down to their head and the drone's height. The nearer answer limits how far the drone closes in, so a person with hidden legs is not approached. With part of the person outside the picture, the drone does not move closer at all. This assumes level ground, and a height reading that is 0.5 m too low can leave the drone several metres farther back than wanted. Marker following does not use it.
- Target lost: it stops, and turns towards where the target was last seen, 45 degrees at most. If the target was nearly straight ahead it does not turn. After 3 s (up to 6 s if somebody is glimpsed where the target can be) it gives up and holds still until the pilot switches out of GUIDED and back.
- A lost target is only taken back if they look right **and** stand where they can have walked to since. So somebody who runs out of sight for more than about a second, or anybody gone for longer than 3 s, usually has to be locked again by hand. Somebody in the same clothes who steps out at the very same place can still be taken for them.
- Each time the pilot switches into GUIDED, the target is picked afresh.
- **Before switching out of GUIDED, put the throttle stick in the middle.** GUIDED ignores the sticks, so it is easy to leave the throttle low, and LOITER or ALT_HOLD then reads a low stick as "descend". In SITL this landed the drone hard.
- First tests on the real drone: propellers off.

## Settings

Every setting and its default is in `followdrone/config.py`. `config/default.yaml` is for a PC and a webcam. `config/pi5.yaml` is for the drone: Raspberry Pi 5 (4 GB), the Arducam 8 MP IMX219 autofocus camera on the nose, the flight controller on a UART. It has not been run on the drone yet.

## Not done yet

- **On the drone.** The picamera2 source is written and tested against a stand-in for the library, not against the real camera.
- **Check the distances with a tape.** The camera was calibrated on December 27, 2026 (`config/pi5.yaml`): the lens sees about 103° across and 75° up and down, not the 62° assumed before, which made people read about 1.4 times too far. Still assumed and not measured: the camera's 15° downward tilt and the person's height of 1.70 m. Do not fly a follow before people standing at taped marks read right. The numbers are for this picture size, sensor mode and rotation; calibrate again if any of them changes.
- **Person detector on the AI HAT+ 2.** Written (`detector.type: hailo_yolo`), with CLIP for recognising the target and a VLM for look-alike ties (bench only: refused with `--live`). See [HAILO.md](HAILO.md) and `config/pi5_hailo.yaml`.
- **ArduPilot SITL with the real camera.** The loop has been flown against SITL with a drawn camera picture (above). Next is the same run with the Pi and the real camera pointed at a screen or a person.
- **Radar.** The parser matches the manual's frame format; it has not seen a real module yet.
- **Gains.** Tuned in the simulation and checked in SITL. They will need checking again in flight.
