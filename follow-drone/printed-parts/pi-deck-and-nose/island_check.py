"""Find regions that would print in mid-air: slice the part as the printer will (0.2 mm layers, print orientation)
on a 0.1 mm grid, and list every connected region of a layer that touches nothing in the layer below."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import sys, json
import numpy as np
from numba import njit
from scipy import ndimage

D, LH = 0.1, 0.2


@njit(cache=True)
def _hits(T, x0, y0, nx, ny, d, maxh, H, C):
    for t in range(T.shape[0]):
        ax, ay, az = T[t, 0, 0], T[t, 0, 1], T[t, 0, 2]
        bx, by, bz = T[t, 1, 0], T[t, 1, 1], T[t, 1, 2]
        cx, cy, cz = T[t, 2, 0], T[t, 2, 1], T[t, 2, 2]
        den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(den) < 1e-12:
            continue
        i0 = max(int((min(ax, bx, cx) - x0) / d) - 1, 0)
        i1 = min(int((max(ax, bx, cx) - x0) / d) + 1, nx - 1)
        j0 = max(int((min(ay, by, cy) - y0) / d) - 1, 0)
        j1 = min(int((max(ay, by, cy) - y0) / d) + 1, ny - 1)
        for j in range(j0, j1 + 1):
            py = y0 + (j + 0.5) * d + 1.3e-5
            for i in range(i0, i1 + 1):
                px = x0 + (i + 0.5) * d + 0.7e-5
                w0 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) / den
                w1 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) / den
                w2 = 1.0 - w0 - w1
                if w0 < 0 or w1 < 0 or w2 < 0:
                    continue
                k = C[j, i]
                if k < maxh:
                    H[j, i, k] = w0 * az + w1 * bz + w2 * cz
                    C[j, i] = k + 1


def islands(shape, min_area=0.05):
    v, t = shape.tessellate(0.02, 0.2)
    V = np.array([[p.x, p.y, p.z] for p in v])
    T = V[np.array(t)]
    bb = shape.BoundingBox()
    x0, y0 = bb.xmin - 1, bb.ymin - 1
    nx, ny = int((bb.xlen + 2) / D) + 1, int((bb.ylen + 2) / D) + 1
    H = np.full((ny, nx, 24), np.inf, np.float32)
    C = np.zeros((ny, nx), np.int32)
    _hits(np.ascontiguousarray(T), x0, y0, nx, ny, D, 24, H, C)
    assert C.max() < 24
    H.sort(axis=2)
    nl = int(np.ceil(bb.zmax / LH))
    occ = np.zeros((nl, ny, nx), bool)
    for k in range(nl):
        occ[k] = (np.sum(H < (k + 0.5) * LH, axis=2) % 2) == 1
    odd = int(((C % 2) == 1).sum())
    out = []
    for k in range(1, nl):
        lab, n = ndimage.label(occ[k], np.ones((3, 3)))
        if n == 0:
            continue
        sup = set(np.unique(lab[occ[k - 1]]).tolist())
        for r in range(1, n + 1):
            if r in sup:
                continue
            ys, xs = np.nonzero(lab == r)
            a = len(xs) * D * D
            if a >= min_area:
                out.append(dict(layer=k, print_z=round((k + 0.5) * LH, 2), area_mm2=round(a, 2),
                                print_xy=(round(x0 + (xs.mean() + 0.5) * D, 1), round(y0 + (ys.mean() + 0.5) * D, 1))))
    return out, odd, occ


if __name__ == "__main__":
    import deck_nose as DN, model as M
    M.build()
    flat = DN.to_print(DN.build().val())
    res, odd, occ = islands(flat)
    print("columns with an odd hit count (mesh leaks):", odd)
    print("layers:", occ.shape[0], " first-layer area mm2:", round(occ[0].sum() * D * D))
    print("regions with nothing under them:", len(res))
    for r in res:
        print("  ", r)


def overhangs(occ, reach=0.25, min_area=1.0):
    """Areas printed further than `reach` mm out from the layer below (steeper than about 50 degrees),
    grouped into connected features: [(area mm2, first layer, last layer, (x0, x1, y0, y1) print mm on the grid)]."""
    r = int(round(reach / D))
    st = np.zeros((2 * r + 1, 2 * r + 1), bool)
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    st[yy * yy + xx * xx <= r * r] = True
    un = np.zeros_like(occ)
    for k in range(1, occ.shape[0]):
        un[k] = occ[k] & ~ndimage.binary_dilation(occ[k - 1], st)
    lab, n = ndimage.label(un, np.ones((3, 3, 3)))
    out = []
    for i, sl in enumerate(ndimage.find_objects(lab), 1):
        a = (lab[sl] == i).sum() * D * D
        if a >= min_area:
            out.append((round(a, 1), sl[0].start, sl[0].stop - 1, (sl[2].start * D, sl[2].stop * D, sl[1].start * D, sl[1].stop * D)))
    return sorted(out, reverse=True)
