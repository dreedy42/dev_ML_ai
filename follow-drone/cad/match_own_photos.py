"""Lay the model (revision 5) over David's photos of his own frame.

The frame in the photos is bare: no electronics, no side panels, no mast, the battery
standing on its edge at the rear, loose motor wires, and props on in some photos. So the
model drawn here is "as photographed": the v5 frame, the four motors, and the battery as a
standing block at its photographed place. Loose wires, props, the mouse and the furniture
are kept out of the score with a "care" mask, so only the frame, motors and battery count.

The photo outline (mask) is every low-saturation pixel (carbon, black, grey) that is not the
wall; thin things (wires) are opened away. Usage: match_v5.py [photo ...]
"""
import json
import math
import os
import sys

import cv2
import numpy as np
from PIL import Image
from scipy.optimize import minimize
import cadquery as cq
from cadquery import Location, Vector

import cadkit
import model

HERE = os.path.dirname(os.path.abspath(__file__))
# David's photos of his frame (top.jpg, front_noprops.jpg, side_front.jpg, side_rear.jpg), not kept in this repository
PHOTOS = os.environ.get("OWN_PHOTOS", os.path.join(HERE, "own_photos"))
OUT = os.path.join(HERE, "own_photo_match")
K = 4                                   # photos are 1932 x 2576; fit at a quarter
F_PX = 1850.0                           # focal length in pixels at full size: a phone's 26 mm-equivalent main camera,
                                        # and what the free fit of the front photo found (1848); fixed so the low photos fit
TARGET = (-40.0, 0.0, 25.0)

# the battery and its strap sit on the rear of the top plate in every photo, in a pose that is not known well enough
# to draw: the region they can occupy is left out of the score (and with it the top plate under them)
BATT_ZONE = cq.Solid.makeBox(105.0, 70.0, 95.0, Vector(-128.0, -35.0, model.Z_ROOF - 1.0))
_bv, _bt = BATT_ZONE.tessellate(1.0, 0.5)
BATT_TRIS = np.array([[p.x, p.y, p.z] for p in _bv])[np.array(_bt)]

# per photo: first camera guess (azimuth, elevation, roll), and boxes (fractions of width, height) left out of the score.
# The mouse, scissors and other loose things are separate blobs and drop out when only the largest blob is kept.
PHOTO = {
    "front_noprops": {"guess": (-5, 35, 0), "ignore": []},
    "top": {"guess": (0, 62, 0), "ignore": [(0.84, 0.37, 1.0, 1.0)]},        # the PC case, which the right prop touches
    "side_front": {"guess": (50, 10, 0), "ignore": [(0.0, 0.33, 0.16, 0.47)]},   # the box on the left, which the left prop touches
    "side_rear": {"guess": (-45, 18, 0), "ignore": []},
}


def as_photographed():
    PARTS, ASSY = model.build()
    top = [e for e in ASSY["Follow Drone 7-inch"] if e[0] == "Frame" or e[0].startswith(("Motor FL", "Motor FR", "Motor RL", "Motor RR", "Motor screw"))]
    ASSY["As photographed"] = top
    return PARTS, ASSY


def photo_mask(name):
    im = cv2.imread(os.path.join(PHOTOS, name + ".jpg"))
    hsv = cv2.cvtColor(cv2.GaussianBlur(im, (5, 5), 0), cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    obj = (((s < 85) & (v < 165)) | (v < 90)).astype(np.uint8)
    obj = cv2.morphologyEx(obj, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
    obj = cv2.morphologyEx(obj, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21)))      # wires go
    # fill enclosed holes (lighter weave patches), keeping only holes smaller than a few cm2 in the photo
    inv = (1 - obj).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(inv, 4)
    for i in range(1, n):
        x, y, w, hh, a = stats[i]
        if a < 6000 and x > 0 and y > 0 and x + w < obj.shape[1] and y + hh < obj.shape[0]:
            obj[lab == i] = 1
    n, lab, stats, _ = cv2.connectedComponentsWithStats(obj, 8)            # keep the drone: the largest blob
    obj = (lab == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))).astype(np.uint8)
    H, W = obj.shape
    care = np.ones_like(obj)
    for fx0, fy0, fx1, fy1 in PHOTO[name]["ignore"]:
        care[int(fy0 * H):int(fy1 * H), int(fx0 * W):int(fx1 * W)] = 0
    wall = (s < 60) & (v >= 165)
    rgb = cv2.cvtColor(im, cv2.COLOR_BGR2RGB)
    return rgb, obj, care, wall


def score(sil, mask, care):
    a, b = sil.astype(bool) & care, mask.astype(bool) & care
    return np.logical_and(a, b).sum() / max(np.logical_or(a, b).sum(), 1)


def fit(mask, care, tris, guess):
    """Camera pose for one photo with the focal length fixed: azimuth, elevation, roll, distance, image shift."""
    m, c = mask[::K, ::K], care[::K, ::K].astype(bool)
    H, W = m.shape
    f = F_PX / K
    ys, xs = np.nonzero(m & c)
    full = lambda q: [q[0], q[1], q[2], q[3], f / math.exp(q[3]), q[4], q[5]]
    cost = lambda q: 1.0 - score(cadkit.silhouette(tris, full(q), TARGET, W, H), m,
                                 c & ~cadkit.silhouette(BATT_TRIS, full(q), TARGET, W, H).astype(bool))

    def start(az, el, roll, logd):
        q = [az, el, roll, logd, 0.0, 0.0]
        x, y, z = cadkit.project(tris.reshape(-1, 3), full(q), TARGET)
        q[4] = (xs.max() + xs.min()) / 2 - (x.max() + x.min()) / 2
        q[5] = (ys.max() + ys.min()) / 2 - (y.max() + y.min()) / 2
        return q

    best = None
    for daz in (-20, -10, 0, 10, 20):
        for de in (-10, 0, 10):
            for dist in (250.0, 350.0, 450.0, 650.0, 900.0):
                q = start(guess[0] + daz, max(min(guess[1] + de, 89.5), -89.5), guess[2], math.log(dist))
                cst = cost(q)
                if best is None or cst < best[0]:
                    best = (cst, q)
    q = np.array(best[1])
    for _ in range(4):
        simplex = np.vstack([q] + [q + d for d in np.diag([4.0, 4.0, 2.0, 0.15, 6.0, 6.0])])
        res = minimize(cost, q, method="Nelder-Mead", options={"initial_simplex": simplex, "xatol": 0.02, "fatol": 1e-5, "maxiter": 700})
        q = res.x
    p = full(list(q))
    p[4] *= K
    p[5] *= K
    p[6] *= K
    return [float(v) for v in p], float(1 - res.fun)


def sheet(rgb, mask, care, tris, cam, out_png, crop=None):
    H, W = mask.shape
    sil = cadkit.silhouette(tris, cam, TARGET, W, H)
    care = care.astype(bool) & ~cadkit.silhouette(BATT_TRIS, cam, TARGET, W, H).astype(bool)
    edge = np.zeros_like(sil, bool)
    edge[1:-1, 1:-1] = (sil[1:-1, 1:-1] == 1) & ((sil[:-2, 1:-1] == 0) | (sil[2:, 1:-1] == 0) | (sil[1:-1, :-2] == 0) | (sil[1:-1, 2:] == 0))
    edge = cv2.dilate(edge.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    over = (rgb * 0.6 + 255 * 0.4).astype(np.uint8)
    over[~care.astype(bool)] = (over[~care.astype(bool)] * 0.6).astype(np.uint8)
    over[edge] = (225, 30, 30)
    a, b = Image.fromarray(rgb), Image.fromarray(over)
    if crop:
        a, b = a.crop(crop), b.crop(crop)
    scale = min(1.0, 1100 / a.height)
    a = a.resize((int(a.width * scale), int(a.height * scale)))
    b = b.resize((int(b.width * scale), int(b.height * scale)))
    out = Image.new("RGB", (a.width * 2 + 10, a.height), "white")
    out.paste(a, (0, 0))
    out.paste(b, (a.width + 10, 0))
    out.save(out_png, quality=88)
    return score(sil, mask, care)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    names = sys.argv[1:] or list(PHOTO)
    PARTS, ASSY = as_photographed()
    ml = cadkit.meshes(PARTS, ASSY, "As photographed", tol=0.25, ang=0.5)
    tris = np.concatenate([v[t] for path, v, t, col in ml])
    print("triangles", len(tris))
    results = json.load(open(os.path.join(OUT, "cams.json"))) if os.path.exists(os.path.join(OUT, "cams.json")) else {}
    for n in names:
        rgb, mask, care, wall = photo_mask(n)
        cam, ov = fit(mask, care, tris, PHOTO[n]["guess"])
        full = sheet(rgb, mask, care, tris, cam, os.path.join(OUT, f"{n}.jpg"))
        results[n] = {"cam": cam, "overlap_fit": round(ov, 3), "scored": "frame and motors, battery zone and ignore boxes left out", "overlap_full_res": round(full, 3)}
        print(f"{n:14s} azimuth {cam[0]:6.1f} elevation {cam[1]:5.1f} roll {cam[2]:5.1f} distance {math.exp(cam[3]):6.0f} mm  overlap {full:.3f}")
        json.dump(results, open(os.path.join(OUT, "cams.json"), "w"), indent=1)
        json.dump(results, open(os.path.join(HERE, "results", "own_photo_cameras.json"), "w"), indent=1)
