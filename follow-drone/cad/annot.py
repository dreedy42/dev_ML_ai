"""Annotated renders of the model for the project map."""
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import render as R

F = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
font = lambda s, b=False: ImageFont.truetype(FB if b else F, s)
INK, EDGE = (25, 28, 35), (120, 126, 138)
RED, ORANGE, BLUE, GREEN = (200, 45, 40), (225, 135, 20), (30, 100, 200), (20, 140, 90)


def shot(d, zoom=1.0, W=1600, H=1000, hide=(), ss=2, focus=None, top=0):
    """focus: world point placed at the centre of the drawing area. top: band (px) kept clear above the drawing."""
    H_full, H = H, H - top
    d = np.array(d, float); d /= np.linalg.norm(d)
    f = -d
    up = np.array([0, 1.0, 0])
    if abs(f @ up) > 0.99:
        up = np.array([0, 0, 1.0])
    r = np.cross(f, up); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    light = np.array([0.35, 0.85, 0.45]); light /= np.linalg.norm(light)
    fill = np.array([-0.6, 0.3, -0.5]); fill /= np.linalg.norm(fill)
    tris, cols = [], []
    for path, pn, m, tl in R.instances:
        if any(h in path for h in hide):
            continue
        v, t, col = R.meshes[pn]
        T = (v @ m[:3, :3].T + m[:3, 3])[t]
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
        ln = np.linalg.norm(n, axis=1); ok = ln > 1e-12
        T, n = T[ok], n[ok] / ln[ok, None]
        n = np.where((n @ d)[:, None] < 0, -n, n)
        dif = np.clip(n @ light, 0, 1) * 0.62 + np.clip(n @ fill, 0, 1) * 0.18
        hh = light + d; hh /= np.linalg.norm(hh)
        spec = np.clip(n @ hh, 0, 1) ** 24 * 0.22
        tris.append(T); cols.append(np.array(col)[None, :] * (0.30 + dif)[:, None] + spec[:, None])
    T = np.concatenate(tris); C = np.clip(np.concatenate(cols), 0, 1)
    X, Y, Z = T @ r, T @ u, T @ f
    Ws, Hs = W * ss, H * ss
    span = max((X.max() - X.min()) / Ws, (Y.max() - Y.min()) / Hs) * 1.10 / zoom
    cx, cy = (X.max() + X.min()) / 2, (Y.max() + Y.min()) / 2
    if focus is not None:
        cx, cy = float(np.array(focus) @ r), float(np.array(focus) @ u)
    P = np.stack([(X - cx) / span + Ws / 2, Hs / 2 - (Y - cy) / span, Z], axis=2)
    img = np.ones((Hs, Ws, 3)) * np.array([0.97, 0.975, 0.98])
    zbuf = np.full((Hs, Ws), 1e18)
    R.raster(np.ascontiguousarray(P), np.ascontiguousarray(C), Ws, Hs, img, zbuf)
    zb = np.where(zbuf > 1e17, zbuf[zbuf < 1e17].max() + 50, zbuf)
    g = np.zeros_like(zb)
    g[1:-1, 1:-1] = np.abs(zb[1:-1, 2:] - zb[1:-1, :-2]) + np.abs(zb[2:, 1:-1] - zb[:-2, 1:-1])
    img = img * (1 - 0.55 * np.clip((g - 1.5) / 4.0, 0, 1)[:, :, None])
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    if top:
        full = Image.new("RGB", (W, H_full), (247, 248, 249))
        full.paste(im, (0, top))
        im = full
    proj = lambda p: (float(((np.array(p) @ r - cx) / span + Ws / 2) / ss), float((Hs / 2 - (np.array(p) @ u - cy) / span) / ss) + top)
    return im, proj


def centre(prefix):
    lo, hi = np.full(3, 1e9), np.full(3, -1e9)
    for path, pn, m, tl in R.instances:
        if path.startswith(prefix):
            v = R.meshes[pn][0] @ m[:3, :3].T + m[:3, 3]
            lo, hi = np.minimum(lo, v.min(0)), np.maximum(hi, v.max(0))
    assert lo[0] < 1e8, prefix
    return (lo + hi) / 2


def label(dr, xy, text, fnt, anchor="l", pad=6):
    w, h = dr.textbbox((0, 0), text, font=fnt)[2:]
    x, y = xy
    x0 = x if anchor == "l" else x - w - 2 * pad
    dr.rounded_rectangle([x0, y - h / 2 - pad, x0 + w + 2 * pad, y + h / 2 + pad + 2], 6, fill=(255, 255, 255), outline=EDGE)
    dr.text((x0 + pad, y - h / 2 - 2), text, font=fnt, fill=INK)
    return x0, x0 + w + 2 * pad


def callouts(im, proj, items, title, W=1600, H=1000, margin=40, top=110, keep_order=False):
    dr = ImageDraw.Draw(im)
    dr.text((margin, 28), title, font=font(34, True), fill=INK)
    fnt = font(24)
    # item: (point, text) or (point, text, {"y": label height, "side": "l" or "r"})
    pts = [(proj(it[0]), it[1], it[2] if len(it) > 2 else {}) for it in items]
    for side in ("l", "r"):
        grp = [q for q in pts if q[2].get("side", "l" if q[0][0] < W / 2 else "r") == side]
        if not keep_order:
            grp = sorted(grp, key=lambda q: q[2].get("y", q[0][1]))
        if not grp:
            continue
        step = (H - top - 60) / max(len(grp), 1)
        for k, ((px, py), t, o) in enumerate(grp):
            ly = o.get("y", top + step * (k + 0.5))
            lx = margin if side == "l" else W - margin
            x0, x1 = label(dr, (lx, ly), t, fnt, anchor=side)
            ex = x1 if side == "l" else x0
            dr.line([(ex, ly), (px, py)], fill=EDGE, width=2)
            dr.ellipse([px - 6, py - 6, px + 6, py + 6], fill=INK, outline=(255, 255, 255), width=2)
    return im
