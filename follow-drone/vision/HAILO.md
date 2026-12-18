# Running the vision on the AI HAT+ 2

The AI HAT+ 2 (Hailo-10H) runs three networks for the follow loop. Each one plugs into a place
the loop already had, so nothing else changes and every setting is off unless a config turns it on.

| Network | Job | Runs | Plugs into | Setting |
|---|---|---|---|---|
| YOLO | find every person in the frame | every frame | `detector.py`, `HailoYoloDetector` | `detector.type: hailo_yolo` |
| CLIP (image half only) | a fingerprint of the person being followed, to recognise them again | every `clip_every_n` frames | `appearance.py`, the `clip` model | `selector.appearance: clip` |
| VLM | settle a tie when two people look equally like the target | rarely, in the background | `selector.py`'s `resolve` hook, through `judge.py` | `selector.judge: vlm` |

```
camera -> YOLO (chip) -> tracker -> selector -> controller -> ...
                                     |   ^
                       CLIP (chip) --+   |  every Nth frame: is this still the same person?
                                         |
                       VLM (chip) -------+  only for a tie; answers seconds later, never blocks
```

`config/pi5_hailo.yaml` turns all three on. It starts from `pi5.yaml` (`extends: pi5.yaml`) and
only lists what is different, so a change to `pi5.yaml` applies to both.

## Why it is built this way

- **CLIP is not a detector.** It cannot say where a person is, only how alike two pictures are.
  YOLO finds people; CLIP answers "is this the one we were following?".
- **Only the image half of CLIP is used.** Recognising the same person compares one picture with
  another, so no text and no tokens are needed.
- **CLIP runs on every Nth frame.** On the frames between, the appearance model says "no
  opinion", which the selector already treats as "this view proves nothing". The checks get
  rarer; what they decide does not change.
- **The VLM never holds up the loop.** It takes seconds per answer and the loop runs every 33 ms.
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
   cd dev_ML_ai && git checkout PI--AI
   cd follow-drone/vision
   python3 -m venv --system-site-packages .venv
   source .venv/bin/activate
   pip install pyyaml pymavlink pyserial pytest
   python3 -m pytest -q                    # every test should pass on the Pi too
   ```

3. Put the three `.hef` files in `follow-drone/vision/models/` (git ignores that folder):

   | File named in `pi5_hailo.yaml` | What to get |
   |---|---|
   | `models/yolov8s.hef` | YOLOv8s (or v8n / v8m) compiled **for the Hailo-10H**, with NMS. |
   | `models/clip_vit_b_32_image_encoder.hef` | CLIP ViT-B/32 **image encoder** for the Hailo-10H. |
   | `models/Qwen2-VL-2B-Instruct.hef` | A VLM for the Hailo-10H. |

   Hailo's examples (github.com/hailo-ai/hailo-apps) download these when they are installed. To
   find where they went: `find / -name "*.hef" 2>/dev/null`. Copy or link them into `models/`, or
   change the paths in `pi5_hailo.yaml`. A `.hef` compiled for the Hailo-8 will not load on the
   Hailo-10H.

4. Check the chip and each model:

   ```
   python3 scripts/check_hailo.py --config config/pi5_hailo.yaml --image someone.jpg
   ```

   It prints each network's input and output shapes, the people YOLO finds, how long YOLO and
   CLIP take, and one VLM reply. If YOLO finds nobody in a photo with a clear person in it, the
   output layout may differ from what `decode_hailo_nms` expects: paste the printed shapes into
   an issue.

5. Run the loop with nothing sent to the flight controller, propellers off:

   ```
   python3 -m followdrone.app --config config/pi5_hailo.yaml --no-display
   ```

   The CSV in `logs/` has `loop_ms` for every frame: it should stay under 33 ms. At the end the
   judge prints how often it was asked and used.

## Tuning

CLIP scores two *different* people much higher than the colour fingerprint does, so
`pi5_hailo.yaml` sets stricter thresholds (`min_similarity: 0.90`, `margin: 0.02`,
`audit_slack: 0.03`). These are starting guesses. To set them properly:

1. Record a video on the drone's camera of two people walking past each other, one of them in
   clothes like the other's.
2. Play it through the loop with `camera.source: file` and watch the `selector` column in the
   log: a lock that jumps to the wrong person means `min_similarity` is too low; a lock that is
   never taken back means it is too high.
3. Change one number at a time.

`clip_every_n` trades CPU and chip time against how fast a drifted lock is noticed. At 30 fps,
3 means a check every 0.1 s.

## Not done yet

- **Nothing here has run on the real chip.** The logic is tested on a laptop with stand-ins;
  the Hailo calls follow Hailo's documented Python API (HailoRT 5 on the Hailo-10H) but need
  checking on the Pi with `check_hailo.py`.
- **The thresholds above need tuning** on real video.
- **Running three networks on one chip** while the VLM is answering may slow YOLO down. Watch
  `loop_ms` while the judge is busy.
