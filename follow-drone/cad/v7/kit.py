"""Shared checks for the rev 7 printed parts. The fixed hardware is cached, so a check loads in a couple of seconds.
  python kit.py                      rebuild the cache (needed after base.py changes)
  from kit import *;  B = load();  report("name", shape, B, allow=("Frame/Top plate",))
"""
import os, sys, pickle, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import cadquery as cq
from cadquery import Vector, Location
from concurrent.futures import ThreadPoolExecutor
CACHE = os.environ.get("V7_CACHE", "/home/user/v7cache")
ASA = 1.07                                    # g/cm3
PROPS = {"FL": (59.615, 134.96), "FR": (59.615, -134.96), "RL": (-139.84, 124.165), "RR": (-139.84, -124.165)}
PROP_R, PROP_Z = 88.9, (31.0, 41.5)           # swept disc (blades z 31.2 to 38, hub and nut above)


def save():
    import base, cadkit as C
    base.build()
    os.makedirs(CACHE, exist_ok=True)
    out = []
    for i, (path, tl, pn, loc) in enumerate(C.placed(base.ASSY, base.TOP)):
        s = base.PARTS[pn][0].moved(loc)
        s.exportBrep(f"{CACHE}/{i}.brep")
        b = s.BoundingBox()
        out.append(dict(i=i, path=path, tl=tl, part=pn, rgb=base.PARTS[pn][1], bb=(b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)))
    pickle.dump(out, open(f"{CACHE}/index.pkl", "wb"))
    return len(out)


def load(skip=("Prop",)):
    """[dict(path, part, rgb, bb, shape)] of the fixed hardware, placed. Propellers are checked as swept discs instead."""
    out = pickle.load(open(f"{CACHE}/index.pkl", "rb"))
    out = [o for o in out if not o["path"].startswith(skip)]
    for o in out:
        o["shape"] = cq.Shape.importBrep(f"{CACHE}/{o['i']}.brep")
    return out


def solid(s):
    s = s.val() if isinstance(s, cq.Workplane) else s
    return s


def item(path, shape, rgb=(0.95, 0.42, 0.08)):
    """Wrap one of your own parts so it can be appended to the list from load()."""
    s = solid(shape); b = s.BoundingBox()
    return dict(path=path, part=path, rgb=rgb, bb=(b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax), shape=s)


def near(shape, B, gap):
    b = shape.BoundingBox(); q = (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)
    return [o for o in B if all(q[k] - gap < o["bb"][k + 1] and o["bb"][k] - gap < q[k + 1] for k in (0, 2, 4))]


def clashes(shape, B, min_mm3=0.5):
    s = solid(shape); out = []
    for o in near(s, B, 0.0):
        v = s.intersect(o["shape"]).Volume()
        if v > min_mm3:
            out.append((round(v, 1), o["path"]))
    return sorted(out, reverse=True)


def gaps(shape, B, under=2.0):
    """Parts closer than `under` mm (0 = touching)."""
    s = solid(shape)
    out = [(round(s.distance(o["shape"]), 2), o["path"]) for o in near(s, B, under)]
    return sorted(x for x in out if x[0] < under)


def prop_gap(shape):
    s = solid(shape); best = 999.0
    for x, y in PROPS.values():
        d = cq.Solid.makeCylinder(PROP_R, PROP_Z[1] - PROP_Z[0], Vector(x, y, PROP_Z[0]))
        best = min(best, s.distance(d))
    return round(best, 1)


def mass(shape, rho=ASA):
    return round(solid(shape).Volume() / 1000 * rho, 1)


def printable(shape, layer=0.4, reach=0.6, max_bridge=12.0):
    """shape turned as it prints (z up). Looks for material that starts in mid-air: at each layer, areas more than `reach`
    beyond the layer below (about 56 degrees from vertical). Returns [(z, mm2, x, y, 'island' or 'overhang')], worst first.
    An 'overhang' under ~12 mm wide between two walls is a bridge and is fine; an 'island' is never fine."""
    import cv2
    import trimesh
    s = solid(shape); b = s.BoundingBox()
    v, t = s.tessellate(0.05, 0.3)
    m = trimesh.Trimesh([(p.x - b.xmin, p.y - b.ymin, p.z - b.zmin) for p in v], t)
    px = 0.15; W, H = int(b.xlen / px) + 20, int(b.ylen / px) + 20
    zs = np.arange(layer / 2, b.zlen, layer)
    prev, out = None, []
    r = int(round(reach / px)); ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    secs = m.section_multiplane((0, 0, 0), (0, 0, 1), zs)
    for z, sec in zip(zs, secs):
        im = np.zeros((H, W), np.uint8)
        if sec is not None:
            T = sec.metadata["to_3D"] if "to_3D" in sec.metadata else np.eye(4)
            loops = [((np.c_[d, np.zeros(len(d)), np.ones(len(d))] @ T.T)[:, :2] / px + 10).round().astype(np.int32) for d in sec.discrete]
            cv2.fillPoly(im, loops, 1)
        if prev is not None:
            new = im & ~cv2.dilate(prev, ker) & 1
            n, lab, st, cen = cv2.connectedComponentsWithStats(im)
            for k in range(1, n):
                if not (prev[lab == k]).any() and st[k][4] * px * px > 0.3:
                    out.append((round(z, 1), round(st[k][4] * px * px, 1), round(cen[k][0] * px, 1), round(cen[k][1] * px, 1), "island"))
            n, lab, st, cen = cv2.connectedComponentsWithStats(new)
            for k in range(1, n):
                a = st[k][4] * px * px
                if a > 2.0:
                    out.append((round(z, 1), round(a, 1), round(cen[k][0] * px, 1), round(cen[k][1] * px, 1), "overhang"))
        prev = im
    return sorted(out, key=lambda q: (q[4] != "island", -q[1]))


def report(name, shape, B, allow=(), printed=None):
    s = solid(shape); b = s.BoundingBox()
    print(f"== {name}: {len(s.Solids())} solid, valid {s.isValid()}, {mass(s)} g solid ASA, box x {b.xmin:.1f}..{b.xmax:.1f} y {b.ymin:.1f}..{b.ymax:.1f} z {b.zmin:.1f}..{b.zmax:.1f}")
    c = [x for x in clashes(s, B) if not x[1].startswith(tuple(allow) or ("\0",))]
    print("   overlaps:", c or "none"); print("   closer than 1.5 mm:", gaps(s, B, 1.5)[:14]); print("   propeller gap:", prop_gap(s))
    if printed is not None:
        print("   print (z, mm2, x, y):", printable(printed)[:8] or "clean")
    return c


def view(B, extra, direction, png, W=1400, H=950, hide=(), zoom=1.0, focus=None):
    """Picture of the fixed hardware plus extra = [(name, shape, rgb)]."""
    import cadkit as C
    ml = []
    for path, s, rgb in [(o["path"], o["shape"], o["rgb"]) for o in B] + [(n, solid(s), c) for n, s, c in extra]:
        v, t = s.tessellate(0.15, 0.4)
        ml.append((path, np.array([(p.x, p.y, p.z) for p in v]), np.array(t), rgb))
    im, proj = C.render(ml, direction, W=W, H=H, hide=hide, zoom=zoom, focus=focus)
    im.save(png); return proj


sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
if __name__ == "__main__":
    print(save(), "parts cached in", CACHE)
