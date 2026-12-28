"""Turn a recorded SITL run into a video to watch: what the drone's camera saw, a map, and what was going on.

    python scripts/sitl_follow.py --record runs/sitl1
    python scripts/make_video.py runs/sitl1 --out follow_sitl.mp4

Left: the camera view exactly as the follow code drew it (detections, the locked track, the command).
Right: a map from above: the person's path in green, the drone's in orange, the camera's view as a wedge,
and the 8 m follow distance as a ring round the person. Bottom: ArduPilot's flight mode, what the follow
code was doing, the distance, height and battery, and a caption whenever something happens.
Needs ffmpeg on the PATH.
"""
import argparse
import json
import math
import os
import subprocess

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

p = argparse.ArgumentParser()
p.add_argument("run", help="folder written by sitl_follow.py --record")
p.add_argument("--out", default="follow_sitl.mp4")
args = p.parse_args()

W, H = 1920, 1080
BG = (24, 26, 30)
PANEL = (34, 37, 43)
WHITE = (235, 235, 235)
GREY = (150, 155, 162)
GREEN = (90, 200, 120)        # person (RGB; converted for OpenCV where needed)
ORANGE = (245, 140, 40)       # drone
BLUE = (90, 160, 245)
RED = (235, 80, 70)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
f_title, f_big, f_mid, f_small = (ImageFont.truetype(BOLD, 34), ImageFont.truetype(BOLD, 30),
                                  ImageFont.truetype(FONT, 26), ImageFont.truetype(FONT, 21))

run = json.load(open(os.path.join(args.run, "run.json")))
rows, events = run["rows"], run["events"]
want, fps = run["target_range_m"], int(run["fps"])
cap = cv2.VideoCapture(run["video"] if os.path.exists(run["video"]) else os.path.join(args.run, os.path.basename(run["video"])))

# ---------------------------------------------------------------- layout
CAM = (24, 96, 1104, 906)                 # camera view box (x0, y0, x1, y1): 1080 x 810, 4:3
MAP = (1128, 96, 1896, 864)               # map box: 768 x 768
BAR = (24, 924, 1896, 1056)               # status bar

# map scale: the whole run fits, north up
N = np.array([[r["n"], r["e"]] for r in rows] + [[r["tn"], r["te"]] for r in rows])
lo, hi = N.min(0) - 6.0, N.max(0) + 6.0
span = max(hi - lo)
mx0, my0, mx1, my1 = MAP
S = (mx1 - mx0 - 40) / span               # pixels per metre
cn, ce = (lo + hi) / 2


def to_map(n, e):
    """North up, east right."""
    return (int((mx0 + mx1) / 2 + (e - ce) * S), int((my0 + my1) / 2 - (n - cn) * S))


def text(d, xy, s, font, fill=WHITE, anchor="la"):
    d.text(xy, s, font=font, fill=fill, anchor=anchor)


# static background: panels, map grid and labels
base = Image.new("RGB", (W, H), BG)
d = ImageDraw.Draw(base)
text(d, (24, 30), "Follow drone code flying ArduPilot's simulator (SITL)", f_title)
text(d, (W - 24, 34), "camera picture and person are simulated; the flight control is ArduPilot's own", f_small, GREY, "ra")
d.rectangle(MAP, fill=PANEL)
d.rectangle(BAR, fill=PANEL)
step = 5.0
g0n, g1n = math.floor(lo[0] / step) * step, math.ceil(hi[0] / step) * step
g0e, g1e = math.floor(lo[1] / step) * step, math.ceil(hi[1] / step) * step
for v in np.arange(g0n, g1n + 0.1, step):
    a, b = to_map(v, g0e), to_map(v, g1e)
    d.line([a, b], fill=(48, 52, 60), width=1)
for v in np.arange(g0e, g1e + 0.1, step):
    a, b = to_map(g0n, v), to_map(g1n, v)
    d.line([a, b], fill=(48, 52, 60), width=1)
d.rectangle(MAP, outline=(60, 64, 72), width=2)
bx, by = mx0 + 24, my1 - 30                # scale bar
d.line([(bx, by), (bx + 5 * S, by)], fill=WHITE, width=3)
text(d, (bx + 5 * S / 2, by - 8), "5 m", f_small, WHITE, "ms")
text(d, (mx1 - 24, my0 + 18), "N \u2191", f_mid, WHITE, "ra")
text(d, (mx0 + 18, my0 + 14), "From above", f_mid, WHITE)
text(d, (mx0 + 18, my1 + 14), "\u25cf person", f_small, GREEN)
text(d, (mx0 + 140, my1 + 14), "\u25b2 drone", f_small, ORANGE)
text(d, (mx0 + 250, my1 + 14), "wedge: camera view   ring: 8 m", f_small, GREY)
text(d, (CAM[0], CAM[3] + 6), "The drone's camera, as the follow code sees it (boxed: the locked target)", f_small, GREY)
base_np = np.asarray(base).copy()

# captions: the scripted events, plus what the follow code did
caps = [(t, e) for t, e in events]
prev = None
for r in rows:
    if r["state"] != prev and prev is not None:
        msg = {"FOLLOW": "Follow code: target locked, following", "IDLE": "Follow code: not in GUIDED, sends nothing",
               "HOLD": "Follow code: stopped following and holds still", "SEARCH": "Follow code: target lost, turning to look",
               "WAITING": "Follow code: waiting for a target"}.get(r["state"], r["state"])
        caps.append((r["t"], msg))
    prev = r["state"]
caps.sort()

trail_d, trail_p = [], []
MODE_COL = {"GUIDED": GREEN, "LOITER": BLUE, "LAND": RED}
STATE_COL = {"FOLLOW": GREEN, "IDLE": GREY, "HOLD": RED, "SEARCH": BLUE, "WAITING": GREY}

ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                       "-r", str(fps), "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "20",
                       "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.out], stdin=subprocess.PIPE)


def title_card(lines, frames):
    im = Image.new("RGB", (W, H), BG)
    dd = ImageDraw.Draw(im)
    y = H // 2 - 40 * len(lines)
    for i, (s, f, c) in enumerate(lines):
        text(dd, (W // 2, y + i * 80), s, f, c, "mm")
    raw = im.tobytes()
    for _ in range(frames):
        ff.stdin.write(raw)


title_card([("Follow drone: first flight in ArduPilot's simulator", f_title, WHITE),
            ("The follow code runs exactly as it will on the drone, talking MAVLink to ArduCopter SITL.", f_mid, GREY),
            ("A simulated person walks; a second link plays the pilot (mode switch, low battery).", f_mid, GREY)], 3 * fps)

for i, r in enumerate(rows):
    ok, frame = cap.read()
    if not ok:
        break
    img = base_np.copy()
    # camera view
    cam = cv2.resize(frame, (CAM[2] - CAM[0], CAM[3] - CAM[1]), interpolation=cv2.INTER_LINEAR)
    img[CAM[1]:CAM[3], CAM[0]:CAM[2]] = cam[:, :, ::-1]
    # map: trails, wedge, ring, drone and person
    trail_d.append(to_map(r["n"], r["e"]))
    trail_p.append(to_map(r["tn"], r["te"]))
    over = img.copy()
    pe, de = to_map(r["tn"], r["te"]), to_map(r["n"], r["e"])
    cv2.circle(over, pe, int(want * S), (70, 110, 80), 2, cv2.LINE_AA)
    h = r["psi"]
    wedge = [de]
    half = math.radians(run.get("hfov_deg", 62) / 2)
    for a in np.linspace(h - half, h + half, 16):
        wedge.append(to_map(r["n"] + 14 * math.cos(a), r["e"] + 14 * math.sin(a)))
    cv2.fillPoly(over, [np.array(wedge, np.int32)], (70, 80, 110))
    img = cv2.addWeighted(over, 0.55, img, 0.45, 0)
    if len(trail_p) > 1:
        cv2.polylines(img, [np.array(trail_p, np.int32)], False, GREEN, 2, cv2.LINE_AA)
        cv2.polylines(img, [np.array(trail_d, np.int32)], False, ORANGE, 2, cv2.LINE_AA)
    cv2.line(img, de, pe, (200, 200, 200), 1, cv2.LINE_AA)
    cv2.circle(img, pe, 9, GREEN, -1, cv2.LINE_AA)
    tri = [(1.2, 0.0), (-0.8, 0.7), (-0.8, -0.7)]
    pts = [to_map(r["n"] + a * math.cos(h) - b * math.sin(h), r["e"] + a * math.sin(h) + b * math.cos(h)) for a, b in tri]
    cv2.fillPoly(img, [np.array(pts, np.int32)], ORANGE, cv2.LINE_AA)
    # status bar and caption
    im = Image.fromarray(img)
    dd = ImageDraw.Draw(im)
    x = BAR[0] + 24
    yb = BAR[1] + 22
    mode, state = r["fc_mode"] if r.get("fc_mode") else r["mode"], r["state"]
    for label, value, col in (("ArduPilot mode", mode, MODE_COL.get(mode, WHITE)), ("Follow code", state, STATE_COL.get(state, WHITE)),
                              ("Distance", f"{r['dist']:.1f} m", WHITE), ("Height", f"{r['alt']:.1f} m", WHITE),
                              ("Speed", f"{math.hypot(r['vn'], r['ve']):.1f} m/s", WHITE),
                              ("Battery", f"{r['battery']:.1f} V" if r.get("battery") is not None else "-", RED if (r.get("battery") or 100) < 21.4 else WHITE)):
        text(dd, (x, yb), label, f_small, GREY)
        text(dd, (x, yb + 30), value, f_big, col)
        x += 250
    text(dd, (BAR[2] - 24, yb), f"t = {r['t']:5.1f} s", f_mid, GREY, "ra")
    live = [c for c in caps if 0 <= r["t"] - c[0] < 4.0]
    if live:
        cy = MAP[1] + 70
        for t0, msg in live[-3:]:
            text(dd, (MAP[0] + 18, cy), msg, f_small, WHITE)
            cy += 30
    ff.stdin.write(im.tobytes())

fol = [x for x in rows if x["state"] == "FOLLOW" and x["t"] > 5.0]
err = np.median([abs(x["dist"] - want) for x in fol]) if fol else float("nan")
inview = 100.0 * np.mean([x["in_view"] for x in fol]) if fol else float("nan")
loiter = [x for x in rows if (x.get("fc_mode") or x["mode"]) == "LOITER"]
sent_loiter = sum(x["sent"] for x in loiter)
t_bat = next((t for t, e in events if e.startswith("battery")), None)
hold = next((x["t"] for x in rows if t_bat is not None and x["t"] >= t_bat and x["state"] == "HOLD"), None)
lines = [("What happened in this run", f_title, WHITE),
         (f"Following: target in view {inview:.0f} % of the time, median {err:.2f} m off the {want:.0f} m distance", f_mid, GREY),
         (f"In LOITER: {sent_loiter} commands sent in {len(loiter)} frames", f_mid, GREY)]
if hold is not None:
    lines.append((f"Battery low: held still {hold - t_bat:.1f} s after it dropped", f_mid, GREY))
title_card(lines, 5 * fps)
ff.stdin.close()
ff.wait()
print("wrote", args.out, f"({len(rows)} frames)")
