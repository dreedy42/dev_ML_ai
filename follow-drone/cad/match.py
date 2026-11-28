"""Lay the frame model over iFlight's eight product photos.

For each photo the camera is found by matching silhouettes (the arms are traced from the
top view, so they pin the camera down even where the body is still wrong). The model is
then drawn from that camera next to the photo. Usage: match.py [fit] [views...]
"""
import json
import math
import os
import pickle
import sys
import numpy as np
from numba import njit
from PIL import Image, ImageDraw
from scipy.optimize import minimize

HERE = os.path.dirname(os.path.abspath(__file__))
# The maker's eight product photos (1000 x 1000, transparent background), saved as img1.png ... img8.png.
# They are not kept in this repository: download them from the product page into photos/, or set FRAME_PHOTOS.
PHOTOS = os.environ.get("FRAME_PHOTOS", os.path.join(HERE, "photos"))
TARGET = np.array([-40.0, 0.0, 15.0])
# first guess for each photo: camera azimuth (0 = in front, 90 = on the left), elevation, roll
GUESS = {1: (35, 28, 0), 2: (0, 28, 0), 3: (0, -32, 0), 4: (0, 89, 0), 5: (150, 28, 0), 6: (180, -35, 0), 7: (95, 22, 0), 8: (180, 32, 0)}
# regions of the 1000 x 1000 photos worth a closer look: (left, top, right, bottom)
ZOOMS = {1: {"nose": (330, 440, 520, 610), "rear": (470, 340, 680, 530)},
         5: {"rear": (500, 400, 720, 610), "mid": (290, 370, 560, 560)},
         7: {"front": (280, 400, 520, 560), "rear": (490, 380, 740, 560)},
         2: {"body": (400, 370, 600, 640)}, 8: {"body": (420, 370, 580, 630)},
         4: {"rear": (420, 270, 600, 470), "front": (400, 560, 600, 730)},
         3: {"body": (400, 370, 610, 630)}, 6: {"body": (400, 340, 610, 660)}}
NAMES = {1: "front-left", 2: "front", 3: "underside from the front", 4: "top", 5: "rear-left", 6: "underside from the rear", 7: "left side", 8: "rear"}


def mat(loc):
    t = loc.wrapped.Transformation()
    m = np.eye(4)
    for i in range(3):
        for j in range(4):
            m[i, j] = t.Value(i + 1, j + 1)
    return m


def tessellate(tol=0.12):
    import model
    model.PARTS.clear(); model.ASSY.clear()
    model.build_frame()
    meshes = {}
    for pn, (shape, col) in model.PARTS.items():
        v, t = shape.tessellate(tol, 0.35)
        meshes[pn] = (np.array([[p.x, p.y, p.z] for p in v]), np.array(t), col)
    inst = []
    for name, ref, loc in model.ASSY["iFlight Chimera7 ECO frame"]:
        m = mat(loc)
        v, t, col = meshes[ref]
        inst.append((name, v @ m[:3, :3].T + m[:3, 3], t, col))
    pickle.dump(inst, open(os.path.join(HERE, "frame_mesh.pkl"), "wb"))
    return inst


def basis(az, el, roll):
    az, el, roll = np.radians([az, el, roll])
    d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    f = -d
    r = np.cross(f, [0, 0, 1.0]); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return math.cos(roll) * r + math.sin(roll) * u, -math.sin(roll) * r + math.cos(roll) * u, f, d


def project(P, p):
    az, el, roll, logd, s, tx, ty = p
    D = math.exp(logd)
    r, u, f, d = basis(az, el, roll)
    Q = P - (TARGET + D * d)
    zc = Q @ f
    return (Q @ r) / zc * D * s + tx, -(Q @ u) / zc * D * s + ty, zc


@njit(cache=True)
def fill(P, W, H, out):
    for i in range(P.shape[0]):
        x0, y0, x1, y1, x2, y2 = P[i, 0, 0], P[i, 0, 1], P[i, 1, 0], P[i, 1, 1], P[i, 2, 0], P[i, 2, 1]
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(area) < 1e-9:
            continue
        xa = max(int(np.floor(min(x0, x1, x2))), 0); xb = min(int(np.ceil(max(x0, x1, x2))), W - 1)
        ya = max(int(np.floor(min(y0, y1, y2))), 0); yb = min(int(np.ceil(max(y0, y1, y2))), H - 1)
        for y in range(ya, yb + 1):
            for x in range(xa, xb + 1):
                px, py = x + 0.5, y + 0.5
                w0 = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) / area
                w1 = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) / area
                if w0 >= -1e-6 and w1 >= -1e-6 and 1.0 - w0 - w1 >= -1e-6:
                    out[y, x] = 1


@njit(cache=True)
def raster(P, C, I, W, H, img, zbuf, ids):
    for i in range(P.shape[0]):
        x0, y0, z0 = P[i, 0, 0], P[i, 0, 1], P[i, 0, 2]
        x1, y1, z1 = P[i, 1, 0], P[i, 1, 1], P[i, 1, 2]
        x2, y2, z2 = P[i, 2, 0], P[i, 2, 1], P[i, 2, 2]
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(area) < 1e-9:
            continue
        xa = max(int(np.floor(min(x0, x1, x2))), 0); xb = min(int(np.ceil(max(x0, x1, x2))), W - 1)
        ya = max(int(np.floor(min(y0, y1, y2))), 0); yb = min(int(np.ceil(max(y0, y1, y2))), H - 1)
        for y in range(ya, yb + 1):
            for x in range(xa, xb + 1):
                px, py = x + 0.5, y + 0.5
                w0 = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) / area
                w1 = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) / area
                w2 = 1.0 - w0 - w1
                if w0 < -1e-6 or w1 < -1e-6 or w2 < -1e-6:
                    continue
                z = w0 * z0 + w1 * z1 + w2 * z2
                if z < zbuf[y, x]:
                    zbuf[y, x] = z
                    ids[y, x] = I[i]
                    img[y, x, 0] = C[i, 0]; img[y, x, 1] = C[i, 1]; img[y, x, 2] = C[i, 2]


def photo(i):
    im = Image.open(f"{PHOTOS}/img{i}.png").convert("RGBA")
    a = np.asarray(im)
    rgb = Image.new("RGBA", im.size, (255, 255, 255, 255)); rgb.alpha_composite(im)
    return np.asarray(rgb.convert("RGB")), (a[:, :, 3] > 128).astype(np.uint8)


def all_tris(inst, skip=()):
    T = [v[t] for n, v, t, c in inst if not any(s in n for s in skip)]
    return np.concatenate(T)


def fit(i, inst):
    rgb, mask = photo(i)
    k = 2                                             # fit at half size
    m = mask[::k, ::k]
    H, W = m.shape
    ys, xs = np.nonzero(m)
    T = all_tris(inst, skip=("screw", "bolt", "Logo", "markings"))
    T = T[::2]

    def sil(p):
        x, y, z = project(T.reshape(-1, 3), p)
        P = np.stack([x, y], 1).reshape(-1, 3, 2)
        out = np.zeros((H, W), np.uint8)
        fill(np.ascontiguousarray(P), W, H, out)
        return out

    def cost(p):
        s = sil(p)
        inter = np.logical_and(s, m).sum(); union = np.logical_or(s, m).sum()
        return 1.0 - inter / max(union, 1)

    def start(az, el, roll, logd):
        p = [az, el, roll, logd, 1.0, 0.0, 0.0]
        x, y, z = project(T.reshape(-1, 3), p)
        s = math.sqrt(((xs.max() - xs.min()) * (ys.max() - ys.min())) / max((x.max() - x.min()) * (y.max() - y.min()), 1e-6))
        p[4] = s
        x, y, z = project(T.reshape(-1, 3), p)
        p[5] = (xs.max() + xs.min()) / 2 - (x.max() + x.min()) / 2
        p[6] = (ys.max() + ys.min()) / 2 - (y.max() + y.min()) / 2
        return p

    az0, el0, roll0 = GUESS[i]
    best = None
    for daz in (-12, 0, 12):
        for de in (-8, 0, 8):
            for logd in (math.log(900.0), math.log(2500.0)):
                p = start(az0 + daz, max(min(el0 + de, 89.5), -89.5), roll0, logd)
                c = cost(p)
                if best is None or c < best[0]:
                    best = (c, p)
    p = np.array(best[1])
    for rounds in range(3):
        res = minimize(cost, p, method="Nelder-Mead",
                       options={"initial_simplex": np.vstack([p] + [p + d for d in np.diag([4.0, 4.0, 2.0, 0.25, 0.03 * p[4], 6.0, 6.0])]),
                                "xatol": 0.02, "fatol": 1e-5, "maxiter": 500})
        p = res.x
    p = p.copy(); p[4] *= k; p[5] *= k; p[6] *= k
    return [float(v) for v in p], float(1 - res.fun)


def shade(inst, p, W, H, ss=2):
    r, u, f, d = basis(p[0], p[1], p[2])
    light = d + 0.9 * u + 0.35 * r; light /= np.linalg.norm(light)
    tris, cols, ids = [], [], []
    for k, (n, v, t, col) in enumerate(inst):
        T = v[t]
        nrm = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
        ln = np.linalg.norm(nrm, axis=1); ok = ln > 1e-12
        T, nrm = T[ok], nrm[ok] / ln[ok, None]
        nrm = np.where((nrm @ d)[:, None] < 0, -nrm, nrm)
        dif = np.clip(nrm @ light, 0, 1)
        tris.append(T); cols.append(np.array(col)[None, :] * (0.62 + 0.55 * dif)[:, None]); ids.append(np.full(len(T), k + 1))
    T = np.concatenate(tris); C = np.clip(np.concatenate(cols), 0, 1); I = np.concatenate(ids).astype(np.int32)
    x, y, z = project(T.reshape(-1, 3), p)
    P = np.stack([x * ss, y * ss, z], 1).reshape(-1, 3, 3)
    img = np.ones((H * ss, W * ss, 3)); zbuf = np.full((H * ss, W * ss), 1e18); idb = np.zeros((H * ss, W * ss), np.int32)
    raster(np.ascontiguousarray(P), np.ascontiguousarray(C), I, W * ss, H * ss, img, zbuf, idb)
    zb = np.where(zbuf > 1e17, 1e6, zbuf)
    e = np.zeros(zb.shape, bool)
    e[1:-1, 1:-1] = (np.abs(zb[1:-1, 2:] - zb[1:-1, :-2]) + np.abs(zb[2:, 1:-1] - zb[:-2, 1:-1]) > 3.0) | \
                    (idb[1:-1, 2:] != idb[1:-1, :-2]) | (idb[2:, 1:-1] != idb[:-2, 1:-1])
    img = img * (1 - 0.45 * e[:, :, None])
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    edge = np.asarray(Image.fromarray((e * 255).astype(np.uint8)).resize((W, H), Image.BILINEAR)) > 60
    return np.asarray(im), edge, zbuf[::ss, ::ss] < 1e17


def compare(i, inst, p, out, zoom=None):
    rgb, mask = photo(i)
    H, W = mask.shape
    ren, edge, cov = shade(inst, p, W, H)
    ys, xs = np.nonzero(mask | cov)
    box = [max(xs.min() - 12, 0), max(ys.min() - 12, 0), min(xs.max() + 12, W), min(ys.max() + 12, H)]
    if zoom:
        box = zoom
    over = (rgb * 0.55 + 255 * 0.45).astype(np.uint8)
    over[edge] = (225, 30, 30)
    crop = lambda a: Image.fromarray(a).crop(box)
    tiles = [crop(rgb), crop(ren)] + ([] if zoom else [crop(over)])
    w, h = tiles[0].size
    sc = min(2.6, 760 / w) if not zoom else min(7.0, 780 / w)
    tiles = [t.resize((int(w * sc), int(h * sc)), Image.LANCZOS) for t in tiles]
    sheet = Image.new("RGB", (tiles[0].width * len(tiles) + 10 * (len(tiles) - 1), tiles[0].height), "white")
    for k, t in enumerate(tiles):
        sheet.paste(t, (k * (t.width + 10), 0))
    sheet.save(out)
    inter = np.logical_and(mask, cov).sum(); union = np.logical_or(mask, cov).sum()
    return inter / union


if __name__ == "__main__":
    args = sys.argv[1:]
    refit = "fit" in args
    views = [int(a) for a in args if a.isdigit()] or list(range(1, 9))
    inst = tessellate()
    cams_path = os.path.join(HERE, "match_cams.json")
    cams = json.load(open(cams_path)) if os.path.exists(cams_path) else {}
    os.makedirs(os.path.join(HERE, "cmp"), exist_ok=True)
    for i in views:
        if refit or str(i) not in cams:
            p, iou = fit(i, inst)
            cams[str(i)] = p
            json.dump(cams, open(cams_path, "w"))
        p = cams[str(i)]
        iou = compare(i, inst, p, os.path.join(HERE, "cmp", f"v{i}.png"))
        for zn, zb in ZOOMS.get(i, {}).items():
            compare(i, inst, p, os.path.join(HERE, "cmp", f"v{i}_{zn}.png"), zoom=zb)
        print(f"photo {i} ({NAMES[i]}): azimuth {p[0]:.1f}, elevation {p[1]:.1f}, roll {p[2]:.1f}, distance {math.exp(p[3]):.0f} mm, overlap {iou:.3f}")
