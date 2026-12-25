"""Measure the four front screws in David's top and front photos, with the cameras fitted by cad/match_own_photos.py.

Each screw head is found as the brightest grey blob near where the model puts it, and its centre is traced
back along the camera ray to the height of a screw head (z 35.3 mm). Run from this folder.
"""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import json, math, os
import numpy as np, cv2
PHOTOS = os.environ.get("OWN_PHOTOS", "../../cad/own_photos")   # David's photos of the frame: not kept in the repository
from PIL import Image
import cadkit, model as M
M.build()
cams = json.load(open("../../cad/results/own_photo_cameras.json")); TARGET = np.array((-40.0, 0.0, 25.0))
MODEL = {"front L": (48.8, 10.2), "front R": (48.8, -10.2), "nose L": (85.7, 18.3), "nose R": (85.7, -18.3)}


def ray_to_z(cam, px, py, z):
    az, el, roll, logd, s, tx, ty = cam
    D = math.exp(logd)
    r, u, f, d = cadkit._basis(az, el, roll)
    C = TARGET + D * d
    v = f + ((px - tx) / (D * s)) * r - ((py - ty) / (D * s)) * u
    t = (z - C[2]) / v[2]
    return C + t * v


def head_centre(rgb, px, py, win=45):
    x0, y0 = int(px) - win, int(py) - win - 25
    c = rgb[y0:y0 + 2 * win + 25, x0:x0 + 2 * win].astype(float)
    v = c.max(axis=2); sat = (c.max(axis=2) - c.min(axis=2)) / np.maximum(c.max(axis=2), 1)
    m = ((v > np.percentile(v, 93)) & (sat < 0.35)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    return (x0 + cen[i][0], y0 + cen[i][1], int(st[i, cv2.CC_STAT_AREA]))


out = {}
for name in ("top", "front_noprops"):
    rgb = np.asarray(Image.open(os.path.join(PHOTOS, f"{name}.jpg")).convert("RGB"))
    cam = cams[name]["cam"]
    res = {}
    for k, (x, y) in MODEL.items():
        px, py, _ = cadkit.project(np.array([[x, y, 35.3]]), cam, TARGET)
        h = head_centre(rgb, px[0], py[0])
        P = ray_to_z(cam, h[0], h[1], 35.3)
        res[k] = (round(P[0], 2), round(P[1], 2))
        print(f"{name:14s} {k:8s} pixel ({h[0]:.0f},{h[1]:.0f}) blob {h[2]:4d} px  ->  x {P[0]:6.2f}  y {P[1]:6.2f}   (model {x}, {y})")
    out[name] = res
    fl, fr, nl, nr = (np.array(res[k]) for k in ("front L", "front R", "nose L", "nose R"))
    print(f"   front pair apart {np.linalg.norm(fl - fr):.2f} (model 20.4)  nose pair apart {np.linalg.norm(nl - nr):.2f} (model 36.6)"
          f"  front->nose along x {((nl + nr) / 2 - (fl + fr) / 2)[0]:.2f} (model 36.9)")
json.dump(out, open("results/screws_measured_from_photos.json", "w"))
