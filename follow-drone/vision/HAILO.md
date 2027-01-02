# Running the vision on the AI HAT+ 2

The AI HAT+ 2 (Hailo-10H) runs three networks for the follow loop. Each one plugs into a place
the loop already had, so nothing else changes and every setting is off unless a config turns it on.

| Network | Job | Runs | Plugs into | Setting |
|---|---|---|---|---|
| YOLO | find every person in the frame | every frame | `detector.py`, `HailoYoloDetector` | `detector.type: hailo_yolo` |
| CLIP (image half only) | a fingerprint of the person being followed, to recognise them again | every `clip_every_n` frames | `appearance.py`, the `clip` model | `selector.appearance: clip` |
| VLM | settle a tie when two people look equally like the target | rarely, in the background | `selector.py`'s `resolve` hook, through `judge.py` | `selector.judge: vlm` (off: bench only) |

```
camera -> YOLO (chip) -> tracker -> selector -> controller -> ...
                                     |   ^
                       CLIP (chip) --+   |  every Nth frame: is this still the same person?
                                         |
                       VLM (chip) -------+  only for a tie; answers seconds later, never blocks
```

`config/pi5_hailo.yaml` turns all three on. It starts from `pi5.yaml` (`extends: pi5.yaml`) and
only lists what is different, so a change to `pi5.yaml` applies to both.

`config/pi5_yolo.yaml` turns on YOLO alone. It needs only the model that `hailo-h10-all` installs,
so start with it: `pi5_hailo.yaml` will not start until the CLIP and VLM files are downloaded.

## Why it is built this way

- **CLIP is not a detector.** It cannot say where a person is, only how alike two pictures are.
  YOLO finds people; CLIP answers "is this the one we were following?".
- **Only the image half of CLIP is used.** Recognising the same person compares one picture with
  another, so no text and no tokens are needed.
- **CLIP runs on every Nth frame.** On the frames between, the appearance model says "no
  opinion", which the selector already treats as "this view proves nothing". The checks get
  rarer; what they decide does not change.
- **The VLM should not hold up the loop, but still can** (see "Not done yet"), so it is off for flight. It
  takes seconds per answer and the loop runs every 33 ms.
  The judge asks in a background thread and returns `None` ("do not guess, keep looking") until
  the answer arrives. An answer older than `vlm_max_age_s`, or naming a track that has gone, is
  thrown away.
- **All three share one chip.** `hailo.shared_vdevice()` opens it once; the chip's scheduler
  takes turns between the networks.
- **The laptop still works.** The Hailo library is only imported when one of these settings is
  on, so `pytest` and the simulation run anywhere. The tests use stand-ins for the chip.

## Setting up the Pi

1. Install the Hailo software for the AI HAT+ 2 (not `hailo-all`, which is for the older HAT):

   ```
   sudo apt update && sudo apt full-upgrade
   sudo apt install dkms hailo-h10-all python3-opencv python3-picamera2
   sudo reboot
   hailortcli fw-control identify          # should name the HAILO10H
   ```

2. Get the code and make a venv that can see the apt packages (`hailo_platform`, picamera2 and
   OpenCV come from apt, not pip):

   ```
   git clone https://github.com/dreedy42/dev_ML_ai.git
   cd dev_ML_ai
   git log -1 --format="%h %ad %s"         # check that this is the newest version
   cd follow-drone/vision
   python3 -m venv --system-site-packages .venv
   source .venv/bin/activate
   pip install pyyaml pymavlink pyserial pytest
   python3 -m pytest -q                    # every test should pass on the Pi too
   ```

3. Get the three `.hef` files. `hailo-h10-all` installs some Hailo-10H models (the ones whose names
   end in `_h10`) in `/usr/share/hailo-models`. Everything else there is for the older chips and
   will not load on the Hailo-10H.

   | Setting in `pi5_hailo.yaml` | Where it comes from |
   |---|---|
   | `detector.yolo.model` | Already installed: `/usr/share/hailo-models/yolov8m_h10.hef`. About 31 ms per frame on the Pi (measured, Dec 2026). `yolov11m_h10.hef` is the other choice there. |
   | `hailo.clip_model` | Not installed. Download a CLIP **image encoder** compiled for the **Hailo-10H** from the Hailo Model Zoo (github.com/hailo-ai/hailo_model_zoo, `docs/public_models/HAILO10H/HAILO10H_zero_shot_classification.rst`): the HEF link in the row for `clip_vit_b_32_image_encoder`. `clip_resnet_50_image_encoder` is faster, but release 5.1.0, the one that matches the Pi, has no download for it. Put it in `models/` (git ignores that folder). |
   | `hailo.vlm_model` | Not installed. A VLM for the Hailo-10H from Hailo's GenAI model zoo (github.com/hailo-ai/hailo_model_zoo_genai), for example Qwen2-VL-2B-Instruct. Put it in `models/`. |

   Pick the model zoo release that matches the HailoRT on the Pi (`hailortcli fw-control identify`
   shows the version, 5.1.1 at the time of writing): a `.hef` compiled by a newer compiler may
   refuse to load on an older HailoRT.

4. Check the chip and each model, on a photo with real people in it:

   ```
   wget -O people.jpg https://ultralytics.com/images/bus.jpg
   python3 scripts/check_hailo.py --config config/pi5_hailo.yaml --image people.jpg
   ```

   It prints each network's input and output shapes, the people YOLO finds, how long YOLO and
   CLIP take, and one VLM reply. Each model is checked on its own: one that is missing or fails
   is reported, and the others still run. Add `--skip-vlm` while there is no VLM file yet. If
   YOLO finds nobody in a photo with clear people in it, the output layout may differ from what
   `decode_hailo_nms` expects: send the printed shapes.

   Or run every bench check at once, camera and speed included, with prompts for when to stand where:

   ```
   python3 scripts/pi_bench.py
   ```

5. Run the loop with nothing sent to the flight controller, propellers off:

   ```
   python3 -m followdrone.app --config config/pi5_hailo.yaml --no-display
   ```

   The CSV in `logs/` has `work_ms` for every frame: it should stay under 33 ms (`loop_ms` also counts waiting for the camera). At the end the
   judge prints how often it was asked and used.

## Tuning

CLIP scores two *different* people much higher than the colour fingerprint does, so
`pi5_hailo.yaml` sets stricter thresholds (`min_similarity: 0.90`, `margin: 0.02`,
`audit_slack: 0.03`). These are starting guesses. To set them properly:

1. Record a video on the drone's camera of two people walking past each other, one of them in
   clothes like the other's.
2. Play it through the loop with `camera.source: file` and watch the `lock` column in the
   log: a lock that jumps to the wrong person means `min_similarity` is too low; a lock that is
   never taken back means it is too high.
3. Change one number at a time.

`clip_every_n` trades CPU and chip time against how fast a drifted lock is noticed. At 30 fps,
3 means a check every 0.1 s.

## Seeing walls and trees

A third network, `scdepthv3`, guesses from one picture how far away everything is. `followdrone/obstacles.py` uses the
ground (known height, known lean) to turn that into metres, keeps a map of what stood where for a minute, and limits
the speed forwards and backwards so that the drone can still stop. It moves away sideways from what is close beside it.
It never goes round anything, never speeds up and never backs away.
Off unless a settings file turns it on. **It has been timed on the Pi, but has not flown yet, and its distances have not been checked with the drone's camera.**

1. Get the network (15 MB; Hailo's release 5.1.0, which goes with HailoRT 5.1.1; the network it is made from is GPL-3.0):

   ```
   wget -P models https://hailo-model-zoo.s3.eu-west-2.amazonaws.com/ModelZoo/Compiled/v5.1.0/hailo10h/scdepthv3.hef
   sha256sum models/scdepthv3.hef     # 52a2e91e17f882140c4c56d80c273a4beb75f84bc2a010fe563c53d738c78008
   ```

2. Check its distances with a tape measure, propellers off, outdoors, level ground in front. Put the drone level at the very edge of something
   steady, so that the table is not in the picture, with the camera about 1.5 m up (at least 1 m). Point it straight at a wall 8 m away, then 5, then 3;
   then the same with a tree, a pole and a parked car. Farthest first: close to a wall it needs the scale it learned from farther away.

   ```
   python3 scripts/check_depth.py --tape --height 1.5
   ```

   It asks what stands there and how far it is, and says PASS or FAIL. At 6 m and nearer it fails what reads more than a quarter too far, or is not seen at all.
   After a FAIL do not fly it: it suggests a larger `obstacles.squash_gain` (brings things nearer); set that and measure again. The pictures are kept in `logs/tape_...`.
   Passing at 1.5 m up does not prove it at 3.5 m, where it flies: the watching flight in step 4 is for that.
3. Check that the Pi keeps up: the network shares the chip with YOLO, which already takes about 29 of the 33 ms. Stop the follow program, then

   ```
   python3 scripts/bench_depth.py
   ```

   It runs the real loop without and with the network, sends nothing, and ends in PASS or FAIL lines. On January 1, 2027 looking at every third picture was too much: each look kept the chip from YOLOv8m for 11 ms, and one picture in 14 was skipped. Every fifth still made 1.8 % late. Now it is every tenth (`obstacles.every_n`), three a second, and it starts right after YOLO: none late at about 31 ms of work per picture. Following a real person took about 32, which has not been tried with it. At 1.5 m/s the drone flies 0.5 m between two looks, and two must agree before it brakes.
4. Fly with `pi5_backyard_follow_watch.yaml` first. It measures and logs, and changes nothing. Compare `room_ahead_m` in the log with the real distances.
5. Only then `pi5_backyard_follow_obstacles.yaml`, which slows and stops.

What to expect of it:

- It sees only what the camera sees. Beside and behind it knows only what it flew past in the last minute. With nothing
  known behind, it backs up no further than 2.5 m: **keep 4 m clear behind it**, and know that somebody walking at it then gets closer than the usual 4 m
  (0.8 m, measured along the ground, in the worst simulated flight).
- On 198 outdoor photos with laser distances (another camera, 1.7 to 2.5 m high, blurred to the detail of the drone's, run on a PC), of 210 things nearer than 6 m it put
  14 more than half too far: trees with bare branches 8 of 28, hedges and bushes 5 of 52, walls 1 of 48, cars, posts and the rest none of 82. Of those nearer than 4 m, 12 of 76.
  The distance correction was fitted on half of these photos, so expect somewhat worse. Take glass, wires and single twigs as not seen at all.
- It also brakes for nothing: in about 1 in 6 directions that were free for 8 m, one photo showed something within 4 m. Two looks must agree before it counts, which removes some of these.
- It moves sideways, at 0.4 m/s or less, when something stands within 1.5 m beside it, and only over ground it has seen to be free.
- All distances hang on the height: 1.7 m too high, as at the end of the January 2 flight, makes everything read about half as far again. While a person
  is followed, the camera's own height (`height.py`) takes that out, and the last correction is kept when they are out of view. Before anybody has been
  followed there is no correction. It is the height above the person's feet: a wall on lower or higher ground is still off.
- Thin poles fill only part of a cell of the depth picture, so what is narrow and stands out is read nearer (`obstacles.thin_gain`). That was tuned in
  simulated flights only, so check a real pole with the tape too. Bare branches are still missed about as often as before.
- Backing away from somebody, it stops after 2.5 m of ground it has not seen, however fast it may back away. Then they get nearer than 4 m.
- Stopping can lose the person: when they walk on behind the tree, the drone stays where it is and looks for them.
- If the network stops answering, it still follows, at no more than 0.5 m/s forwards. If it answers but no ground is in view to measure by, it does not fly forwards at all: most likely something fills the picture.
- The pilot always overrules it: it only limits what the follow code asks for, not the sticks.

`Room` in `obstacles.py` is all the rest of the code sees, so a laser scanner can take the network's place later. It would measure bare branches and hedges instead of guessing, all round.

## Re-ID: recognising the walker in the background

`selector.reid: hailo` adds a small network trained to recognise people (`followdrone/reid.py`). It keeps up to twelve
views of the walker while they are in plain sight, and some of the other people about. After a loss, or when somebody has touched them, it compares whoever
is there with those views: a likeness counts for more when it is higher than the likeness to the others. Every picture of a
person is first brought to the same brightness, contrast and colour balance (`even_out`), because this camera's pictures are
tinted and somebody by a window is nearly black. The loop never waits for it. Until it knows the walker the colour check
decides alone, and after that nobody is taken back without its word.
`config/pi5_backyard_follow_reid.yaml` turns it on. **Not flown.**

Get the network once. Release 5.1.0 is the one that matches the Pi's 5.1.1:

    curl -fo models/repvgg_a0_person_reid_512.hef https://hailo-model-zoo.s3.eu-west-2.amazonaws.com/ModelZoo/Compiled/v5.1.0/hailo10h/repvgg_a0_person_reid_512.hef

Measured on a PC with the uncompressed network, 40 people the limits were not set on, 249 times somebody left and came
back with others about. "First choice" is how often the right person was the most alike of everybody there.

| Pictures of a person | Colour check | repvgg_a0 | osnet_x1_0 |
|---|---|---|---|
| daylight, 54 px tall (12 m) | 61 % | 90 % | 85 % |
| daylight, 34 px tall (19 m) | 60 % | 88 % | 80 % |
| the others in similar clothes, 54 px | 45 % | 87 % | 76 % |
| dusk, 54 px | 64 % | 84 % | 84 % |
| very dark, 54 px | 57 % | 50 % | 64 % |
| smeared over 11 px, 54 px | 54 % | 53 % | 40 % |
| from a drone high up, 31 px, 20 people | 62 % | 45 % | 76 % |

On the Pi (2 January 2027, props off, `scripts/bench_reid.py`, with YOLOv8m at 30 pictures a second), in ms:

| Looks a second | YOLO middle / 95 % / 99 % | Answer after | Pictures a second |
|---|---|---|---|
| none | 28.1 / 28.5 / 28.7 | | 29.79, and 29.33 at the end |
| repvgg_a0, 1 | 28.1 / 28.7 / 30.4 | 6 | 29.93 |
| repvgg_a0, 10 | 28.2 / 30.5 / 30.8 | 6 | 30.00 |
| repvgg_a0, 30 | 30.2 / 30.9 / 31.1 | 6 | 29.66 |
| osnet_x1_0, 10 | 28.2 / 30.3 / 30.7 | 9 | 29.32 |

A look costs the picture it meets about 2 ms. Re-ID takes one look a second while all is well and up to ten while there
is doubt. The runs differ among themselves by more than most of these rows, and a whole follow flight leaves only about
2 ms to spare, so watch `work_ms` in the first logs.

**Hidden for longer.** The flight settings give up 3 s after a loss, and then nobody is followed until SD goes off and on.
In the flight of January 2 that, not the colours, kept the drone from following again after three of four losses. With
`selector.reid_wait_s: 30` the drone holds still after giving up, and follows again only when re-ID is certain that it
is the same person, in a place they can have got to. Simulated with true boxes: 8 walkers hidden for about 9 s behind a
wall, with somebody in similar clothes coming out first.

| | The walker followed again | Somebody else followed for more than 2 s |
|---|---|---|
| Colour check | 0 of 8 | 5 of 8 |
| Re-ID | 0 of 8 | 1 of 8 |
| Re-ID, `reid_wait_s: 30` | 6 of 8 | 1 of 8 |

The run log's last columns say who was judged, their likeness by colour and by re-ID, why they were not taken, and why the
lock was let go.

**Two people in dark shirts.** An indoor video from this drone (2 January 2027, three minutes, two people), played through
the real code from 20 starting points. Part of the pictures in which the walker could be seen. The limits were set on this same
video, so expect somewhat worse elsewhere:

| | The walker followed | Somebody else followed | Nobody followed |
|---|---|---|---|
| Re-ID as it was on 2 January | 74 % in the walking part | 8 % | 14 % |
| The same part now | 68 % | 3 % | 27 % |
| Everybody shrunk to 78 px tall, as in flight, colour check alone | 73 % | 6 % | 20 % |
| The same with re-ID | 69 % | 2 % | 28 % |

**Lasting numbers** (`followdrone/roster.py`). Everybody seen gets a number that lasts until the program ends, whoever is being
followed: the same number on coming back, a new one for a stranger, and "?" while it is not clear. Nothing is kept
afterwards. Simulated with pictures of 57 people the limits were not set on, 54 px tall, four in each flight: of those coming back 7 in
10 got their own number, about 1 % somebody else's, and the rest a second number or "?". Of the strangers about 1 in 10 got the number of somebody
they look like. At 81 px tall that hardly happened. It goes by body and clothes, not by face, so a changed jacket is a new person.

**On the bench**, without radio, GUIDED or the flight battery: `config/pi5_bench_people.yaml` without `--mavlink`.

- It is no better than the colours in the dark and when the picture is smeared, so such pictures are skipped
  (`reid_min_light`, and `SHARP` in reid.py).
- It was worse from high up, looking steeply down. This drone looks nearly level, but nobody has checked its own pictures.
- The limits (`reid_same`, `reid_take`, `reid_other`) belong to repvgg_a0. Another network needs its own.
- The code of both networks is MIT, but they were trained on Market-1501, whose authors give no licence for its
  photos. Get advice before selling anything with them in it.

## Everything together

`config/pi5_backyard_all_watch.yaml` has planning ahead, re-ID and the look for walls and trees, which there only watches. It is for the bench, props off.

It runs at 25 pictures a second, because all three do not fit at 30 with YOLOv8m. Measured on the Pi on January 2, 2027, props off, with
`python3 scripts/bench_all.py` (about 6 minutes, without the flight controller), brought up to the 31 ms per picture of the flight that day:

| | Pictures a second | Late | Work, middle / 95 %, ms |
|---|---|---|---|
| follow alone | 30.00 | 0.0 % | 31.0 / 31.5 |
| with re-ID | 30.00 | 0.0 % | 31.7 / 33.6 |
| with the planner | 29.72 | 1.0 % | 32.4 / 33.0 |
| with re-ID and the planner | 28.93 | 3.7 % | 33.1 / 35.0 |
| all three | 27.45 | 9.3 % | 34.8 / 40.0 |
| all three, depth looks half as often | 27.75 | 8.1 % | 34.4 / 38.1 |
| **all three at 25** | **25.01** | **0.0 %** | 34.4 / 40.4 |
| all three at 30 with YOLOv8s | 30.00 | 0.0 % | 26.9 / 32.9 |

The planner takes 1.5 ms, so halving its work would not make 30 fit. YOLOv8m at 25 or YOLOv8s at 30: of the aerial photos on the chip, with the
person as large as at 8 m both found 15 of 18, at 12 m YOLOv8m found 26 of 34 and YOLOv8s 22. At about 12 m in low sun it was 87 % against 70 %.
In simulated flights 25 a second cost nothing that shows. So YOLOv8m at 25.

## Not done yet

- **Nothing here has run on the real chip.** The logic is tested on a laptop with stand-ins;
  the Hailo calls follow Hailo's documented Python API (HailoRT 5 on the Hailo-10H) but need
  checking on the Pi with `check_hailo.py`.
- **The thresholds above need tuning** on real video.
- **The VLM judge is off, and refused together with `--live`.** HailoRT 5.1.1 keeps Python's global lock while
  it starts an answer, so the whole follow loop can stand still meanwhile. The answer itself is now read in short
  pieces. Before allowing it in flight, set `selector.judge: vlm` on the bench and watch `work_ms` and `loop_ms`
  while the judge is busy. It also shares the chip with YOLO, which must answer within `hailo.timeout_ms` (200 ms).
- **YOLOv8m takes about 31 ms of the 33 ms frame.** With CLIP every 3rd frame on top, the loop
  will run a little under 30 fps. `config/pi5_yolo_small.yaml` uses YOLOv8s, which
  Hailo rates at about 2.1 times the speed; it has not been tried on the Pi yet.
- **31 ms may be all the chip can do.** Hailo's 79 pictures a second for YOLOv8m counts several pictures on
  their way at once, so it does not mean 13 ms each. To time one picture, stop the follow code and run
  `hailortcli run2 --measure-overall-latency set-net /usr/share/hailo-models/yolov8m_h10.hef`. Close to 31 ms means
  only a smaller network is quicker; well under it means the time is lost in our code. `sudo lspci -vv | grep LnkSta` should say 8GT/s.
  Stay on HailoRT 5.1.1: one user measured 5.3.0 slowing from 125 to 41 FPS until a reboot, which Hailo could
  not reproduce.
