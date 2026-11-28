"""Chimera7 ECO top-view photo -> outlines in mm for every flat part. Build frame: x forward, y left, origin at the stack bay centre.

Kept to show how ref/trace.json was made. It needs the maker's top-view product photo as ref/top.png,
which is not kept in this repository. model.py only needs ref/trace.json.
"""
import cv2, json, numpy as np
im = cv2.imread("ref/top.png", cv2.IMREAD_GRAYSCALE)
H, W = im.shape
blur = cv2.GaussianBlur(im, (5, 5), 0)
cand = {"RL": (672, 95), "RR": (103, 95), "FL": (697, 551), "FR": (77, 551)}     # image right = drone left
mot = {}
for k, (x, y) in cand.items():
    roi = blur[y - 14:y + 15, x - 14:x + 15]
    ys, xs = np.nonzero(roi < 40)
    mot[k] = (x - 14 + xs.mean(), y - 14 + ys.mean())
cx = sum(p[0] for p in mot.values()) / 4
diag = (np.hypot(mot["RR"][0] - mot["FL"][0], mot["RR"][1] - mot["FL"][1]) + np.hypot(mot["RL"][0] - mot["FR"][0], mot["RL"][1] - mot["FR"][1])) / 2
S = 327.0 / diag
Y0 = 415.0
icx = int(round(cx))
X = lambda ypx: (ypx - Y0) * S
PY = lambda xmm: xmm / S + Y0


def symm(mask):
    """Mirror the image-left half (the right half carries a one-sided antenna tab)."""
    half = mask[:, :icx + 1]
    out = np.zeros_like(mask)
    out[:, :icx + 1] = half
    mir = half[:, ::-1]
    w = min(mir.shape[1], W - icx)
    out[:, icx:icx + w] = np.maximum(out[:, icx:icx + w], mir[:, :w])
    return out


def biggest(mask):
    c, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    return max(c, key=cv2.contourArea)


def mm(c, eps=0.8):
    c = cv2.approxPolyDP(c, eps, True)[:, 0, :].astype(float)
    return [[round((y - Y0) * S, 2), round((x - cx) * S, 2)] for x, y in c]


def rows(mask, x0, x1):
    m = np.zeros_like(mask)
    a, b = int(round(PY(x0))), int(round(PY(x1)))
    m[max(a, 0):b] = mask[max(a, 0):b]
    return m


sil = symm(cv2.morphologyEx((blur < 190).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)))
k41 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (41, 41))
body = cv2.morphologyEx(sil, cv2.MORPH_OPEN, k41)
n, lab = cv2.connectedComponents(body)
body = cv2.dilate((lab == lab[430, icx]).astype(np.uint8), np.ones((3, 3), np.uint8))
arms = cv2.morphologyEx(((sil == 1) & (body == 0)).astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
n, lab, stats, cent = cv2.connectedComponentsWithStats(arms)
big = sorted([(stats[i, cv2.CC_STAT_AREA], i) for i in range(1, n)], reverse=True)[:4]

# nose: the plate with its two lugs and U notch, without the thin camera-plate prongs
k9 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
nose_all = rows(sil, 38.0, 200.0).copy()
nose_all[:, :icx - 60] = 0; nose_all[:, icx + 60:] = 0
nose = cv2.morphologyEx(nose_all, cv2.MORPH_OPEN, k9)
plates = np.maximum(body, nose)                       # bottom plate footprint: body plus nose lugs

dark = symm(cv2.morphologyEx((cv2.GaussianBlur(im, (7, 7), 0) < 52).astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)))
cb, hier = cv2.findContours(dark, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
ti = max(range(len(cb)), key=lambda i: cv2.contourArea(cb[i]))
slots = [cb[i] for i in range(len(cb)) if hier[0][i][3] == ti and cv2.contourArea(cb[i]) > 120]

out = {"scale": S, "motors": {k: [round(X(p[1]), 2), round((p[0] - cx) * S, 2)] for k, p in mot.items()},
       "top_plate": mm(cb[ti], 0.7), "top_slots": [mm(h, 0.6) for h in slots],
       "bottom_plate": mm(biggest(rows(plates, -119.0, 200.0)), 0.9),
       "mid_plate": mm(biggest(rows(body, -56.0, 56.0)), 0.9),
       "nose_plate": mm(biggest(rows(plates, 39.0, 200.0)), 0.7),
       "shell_outer": mm(biggest(rows(body, -119.0, 60.0)), 0.9),
       "shell_inner": mm(biggest(cv2.erode(rows(body, -119.0, 60.0), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))), 0.9),
       "rear_mount": mm(biggest(rows(body, -200.0, -118.5)), 0.9),
       "arms": {}}
yy, xx = np.mgrid[0:H, 0:W]
for a, i in big:
    m = (lab == i).astype(np.uint8)
    name = ("F" if cent[i][1] > Y0 else "R") + ("L" if cent[i][0] > cx else "R")
    mx, my = mot[name]
    inner = cv2.erode(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11)))
    near = (np.hypot(xx - mx, yy - my) < 31.0 / S)
    # the bumper wraps the outer side of the motor mount: keep the half facing away from the frame centre
    ux, uy = mx - cx, my - PY(-40.0)
    un = np.hypot(ux, uy); ux, uy = ux / un, uy / un
    far = ((xx - mx) * ux + (yy - my) * uy) > -6.0 / S
    band = ((m == 1) & (inner == 0) & near & far).astype(np.uint8)
    band = cv2.morphologyEx(band, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    out["arms"][name] = {"carbon": mm(biggest(m), 0.6), "guard": mm(biggest(band), 0.5)}
json.dump(out, open("ref/trace.json", "w"))
print("scale", round(S, 4), "motors", out["motors"])
for kname in ("top_plate", "bottom_plate", "mid_plate", "nose_plate", "shell_outer", "shell_inner", "rear_mount"):
    p = np.array(out[kname]); print(f"{kname:13s} pts {len(p):3d} x {p[:,0].min():7.1f} {p[:,0].max():7.1f}  y {p[:,1].min():6.1f} {p[:,1].max():6.1f}")
for s in sorted(out["top_slots"], key=lambda s: (np.mean([q[0] for q in s]), np.mean([q[1] for q in s]))):
    p = np.array(s); print("slot x %.1f..%.1f  y %.1f..%.1f" % (p[:,0].min(), p[:,0].max(), p[:,1].min(), p[:,1].max()))
for kname, a in out["arms"].items():
    p = np.array(a["carbon"]); print(kname, "carbon pts", len(p), "x %.1f..%.1f y %.1f..%.1f" % (p[:,0].min(), p[:,0].max(), p[:,1].min(), p[:,1].max()), "guard pts", len(a["guard"]))
vis = cv2.cvtColor(im, cv2.COLOR_GRAY2BGR)
def draw(poly, col):
    pts = np.array([[q[1] / S + cx, q[0] / S + Y0] for q in poly]).round().astype(np.int32)
    cv2.polylines(vis, [pts], True, col, 1)
for kname, col in (("bottom_plate", (0, 0, 255)), ("mid_plate", (0, 200, 255)), ("nose_plate", (255, 0, 255)), ("top_plate", (0, 255, 0)), ("shell_inner", (255, 255, 0)), ("rear_mount", (255, 0, 0))):
    draw(out[kname], col)
for s in out["top_slots"]: draw(s, (0, 255, 0))
for a in out["arms"].values():
    draw(a["carbon"], (255, 128, 0))
    draw(a["guard"], (0, 128, 255))
cv2.imwrite("ref/trace3_vis.png", cv2.resize(vis, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))
