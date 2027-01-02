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

**Corrections** (`followdrone/corrections.py`). Somebody watching can say "that is person 5, not person 1". The number changes at
once, what was learned by mistake moves to the right person, and a view like it is less likely to be taken for the wrong one again.
It can be undone, and never changes who is followed. Each one is a line in `run_<time>.people.jsonl` beside the run log, with the
likeness to everybody known at that moment and no pictures. Choosing another person to follow is refused with `--live`.

**On the bench**, without radio, GUIDED or the flight battery: `config/pi5_bench_people.yaml` without `--mavlink`.

- It is no better than the colours in the dark and when the picture is smeared, so such pictures are skipped
  (`reid_min_light`, and `SHARP` in reid.py).
- It was worse from high up, looking steeply down. This drone looks nearly level, but nobody has checked its own pictures.
- The limits (`reid_same`, `reid_take`, `reid_other`) belong to repvgg_a0. Another network needs its own.
- The code of both networks is MIT, but they were trained on Market-1501, whose authors give no licence for its
  photos. Get advice before selling anything with them in it.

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
