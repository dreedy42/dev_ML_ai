"""Lay the chosen option's deck, with its four screw holes, over David's photos at the screws measured in them."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import json, math, os, sys
PHOTOS = os.environ.get("OWN_PHOTOS", "../../cad/own_photos")   # David's photos of the frame: not kept in the repository
import numpy as np, cv2
import cadquery as cq
from cadquery import Vector
from PIL import Image, ImageDraw, ImageFont
import cadkit, model as M, nose_opts as NO
M.build()
cams = json.load(open("../../cad/results/own_photo_cameras.json"))   # fitted by cad/match_own_photos.py; the cameras look at TARGET
TARGET = np.array((-40.0, 0.0, 25.0))
meas = json.load(open("results/screws_measured_from_photos.json"))   # from photo_measure.py
key = sys.argv[1] if len(sys.argv) > 1 else "4"
D = [d for d in NO.OPTIONS if d.key == key][0]
part = D.build().val()
sec = part.intersect(cq.Solid.makeBox(400, 400, 0.2, Vector(-200, -200, D.Z_DECKTOP - 1.0)))
loops = []
for f in sec.Faces():
    if abs(f.normalAt().z) < 0.99 or f.Center().z < D.Z_DECKTOP - 0.95:
        continue
    for w in [f.outerWire()] + f.innerWires():
        pts = []
        for e in w.Edges():
            n = max(4, int(e.Length() / 0.5))
            pts += [e.positionAt(t).toTuple() for t in np.linspace(0, 1, n)]
        loops.append((w.isSame(f.outerWire()), np.array(pts)))
font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 34)
tiles = []
for name in ("top", "front_noprops"):
    rgb = Image.open(os.path.join(PHOTOS, f"{name}.jpg")).convert("RGB")
    cam = cams[name]["cam"]
    m = meas[name]
    fmid = (np.array(m["front L"]) + np.array(m["front R"])) / 2
    dx, dy = fmid[0] - 48.8, fmid[1]
    W, H = rgb.size
    fill = Image.new("L", (W, H), 0)
    line = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    df, dl = ImageDraw.Draw(fill), ImageDraw.Draw(line)
    proj = []
    for outer, P in loops:
        Q = np.c_[P[:, 0] + dx, P[:, 1] + dy, np.full(len(P), 35.3)]
        px, py, _ = cadkit.project(Q, cam, TARGET)
        proj.append((outer, list(zip(px, py))))
    for outer, pts in proj:
        if outer:
            df.polygon(pts, fill=110)
    for outer, pts in proj:
        if not outer:
            df.polygon(pts, fill=0)
    for outer, pts in proj:
        dl.line(pts + [pts[0]], fill=(255, 120, 0, 255) if outer else (0, 230, 255, 255), width=3 if outer else 4)
    orange = Image.new("RGB", (W, H), (255, 120, 0))
    comp = Image.composite(orange, rgb, fill)
    comp.paste(line, (0, 0), line)
    allp = np.concatenate([np.array(p) for _, p in proj])
    x0, y0 = allp.min(0) - 80
    x1, y1 = allp.max(0) + 80
    c = comp.crop((int(x0), int(y0), int(x1), int(y1)))
    c = c.resize((int(c.width * 900 / c.height), 900))
    ImageDraw.Draw(c).text((14, 10), {"top": "Your top photo", "front_noprops": "Your front photo"}[name], fill=(255, 255, 255), font=font, stroke_width=3, stroke_fill=(0, 0, 0))
    tiles.append(c)
sheet = Image.new("RGB", (sum(t.width for t in tiles) + 12, 900), "white")
x = 0
for t in tiles:
    sheet.paste(t, (x, 0)); x += t.width + 12
sheet.save(f"../images/option_{key}_on_the_real_screws.jpg", quality=90)
print("saved", sheet.size)
