"""Software z-buffer renderer for checking the model. Usage: render.py out.png dx dy dz [zoom]"""
import pickle
import sys
import numpy as np
from numba import njit
from PIL import Image

data = pickle.load(open("mesh.pkl", "rb"))
meshes, instances = data["meshes"], data["instances"]


@njit(cache=True)
def raster(P, C, W, H, img, zbuf):
    for i in range(P.shape[0]):
        x0, y0, z0 = P[i, 0, 0], P[i, 0, 1], P[i, 0, 2]
        x1, y1, z1 = P[i, 1, 0], P[i, 1, 1], P[i, 1, 2]
        x2, y2, z2 = P[i, 2, 0], P[i, 2, 1], P[i, 2, 2]
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(area) < 1e-9:
            continue
        xa = max(int(np.floor(min(x0, x1, x2))), 0)
        xb = min(int(np.ceil(max(x0, x1, x2))), W - 1)
        ya = max(int(np.floor(min(y0, y1, y2))), 0)
        yb = min(int(np.ceil(max(y0, y1, y2))), H - 1)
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
                    img[y, x, 0] = C[i, 0]
                    img[y, x, 1] = C[i, 1]
                    img[y, x, 2] = C[i, 2]


def render(out, d, zoom=1.0, W=1600, H=1100, ss=2, hide=()):
    d = np.array(d, float)
    d /= np.linalg.norm(d)
    f = -d
    up = np.array([0, 1.0, 0])
    if abs(f @ up) > 0.99:
        up = np.array([0, 0, 1.0])
    r = np.cross(f, up); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    light = np.array([0.35, 0.85, 0.45]); light /= np.linalg.norm(light)
    fill = np.array([-0.6, 0.3, -0.5]); fill /= np.linalg.norm(fill)
    tris, cols = [], []
    for path, pn, m, tl in instances:
        if any(h in path for h in hide):
            continue
        v, t, col = meshes[pn]
        vw = v @ m[:3, :3].T + m[:3, 3]
        T = vw[t]
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
        ln = np.linalg.norm(n, axis=1); ok = ln > 1e-12
        T, n = T[ok], n[ok] / ln[ok, None]
        facing = n @ d
        n = np.where(facing[:, None] < 0, -n, n)
        dif = np.clip(n @ light, 0, 1) * 0.62 + np.clip(n @ fill, 0, 1) * 0.18
        h = light + d; h /= np.linalg.norm(h)
        spec = np.clip(n @ h, 0, 1) ** 24 * 0.22
        c = np.array(col)[None, :] * (0.30 + dif)[:, None] + spec[:, None]
        tris.append(T); cols.append(c)
    T = np.concatenate(tris); C = np.clip(np.concatenate(cols), 0, 1)
    X = T @ r; Y = T @ u; Z = T @ f
    Ws, Hs = W * ss, H * ss
    span = max((X.max() - X.min()) / Ws, (Y.max() - Y.min()) / Hs) * 1.10 / zoom
    cx, cy = (X.max() + X.min()) / 2, (Y.max() + Y.min()) / 2
    P = np.stack([(X - cx) / span + Ws / 2, Hs / 2 - (Y - cy) / span, Z], axis=2)
    yy = np.linspace(0, 1, Hs)[:, None, None]
    img = np.ones((Hs, Ws, 3)) * (np.array([0.93, 0.94, 0.96]) * (1 - yy) + np.array([0.78, 0.80, 0.84]) * yy)
    zbuf = np.full((Hs, Ws), 1e18)
    raster(np.ascontiguousarray(P), np.ascontiguousarray(C), Ws, Hs, img, zbuf)
    # darken depth discontinuities for a clean CAD outline
    zb = np.where(zbuf > 1e17, zbuf[zbuf < 1e17].max() + 50, zbuf)
    g = np.zeros_like(zb)
    g[1:-1, 1:-1] = (np.abs(zb[1:-1, 2:] - zb[1:-1, :-2]) + np.abs(zb[2:, 1:-1] - zb[:-2, 1:-1]))
    edge = np.clip((g - 1.5) / 4.0, 0, 1)[:, :, None]
    img = img * (1 - 0.55 * edge)
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    im.save(out)


if __name__ == "__main__":
    out = sys.argv[1]
    d = [float(a) for a in sys.argv[2:5]]
    zoom = float(sys.argv[5]) if len(sys.argv) > 5 else 1.0
    hide = sys.argv[6].split(",") if len(sys.argv) > 6 else ()
    render(out, d, zoom, hide=hide)
