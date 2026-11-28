"""Interference check: which placed parts share volume. Usage: clash.py [min_mm3]

Every pair of parts whose bounding boxes overlap is intersected; pairs sharing more than
min_mm3 (default 1.0) are listed, largest first. Pairs inside the same bought sub-assembly
(a motor, the Pi stack) are skipped: those are drawn as touching blocks on purpose.
"""
import sys
import itertools
from cadquery import Location
import model

PARTS, ASSY = model.build()
TOP = "Follow Drone 7-inch"
MIN = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
SAME_UNIT = ("Motor ", "Propeller ", "Stack", "Pi 5 computer stack", "Camera", "GPS", "Radar", "Battery", "Receiver", "Remote ID")

placed = []                     # (path, top-level instance, located shape, bounding box)


def walk(an, loc, path, tl):
    for n, ref, l in ASSY[an]:
        ll = loc * l
        t = tl or n
        if ref in ASSY:
            walk(ref, ll, path + [n], t)
        else:
            s = PARTS[ref][0].moved(ll)
            placed.append(("/".join(path + [n]), t, s, s.BoundingBox()))


walk(TOP, Location(), [], None)


def boxes_meet(a, b, slack=0.02):
    return (a.xmin < b.xmax - slack and b.xmin < a.xmax - slack and a.ymin < b.ymax - slack and
            b.ymin < a.ymax - slack and a.zmin < b.zmax - slack and b.zmin < a.zmax - slack)


hits, tried = [], 0
for (pa, ta, sa, ba), (pb, tb, sb, bb) in itertools.combinations(placed, 2):
    if ta == tb and ta.startswith(SAME_UNIT):
        continue
    if not boxes_meet(ba, bb):
        continue
    tried += 1
    try:
        v = sa.intersect(sb).Volume()
    except Exception as e:                      # a failed boolean is reported, not hidden
        hits.append((float("nan"), pa, pb, f"boolean failed: {type(e).__name__}"))
        continue
    if v > MIN:
        hits.append((v, pa, pb, ""))
hits.sort(key=lambda h: -(h[0] if h[0] == h[0] else 1e18))
print(f"{len(placed)} placed parts, {tried} pairs tested, {len(hits)} sharing more than {MIN} mm3")
for v, a, b, note in hits:
    print(f"{v:9.1f} mm3  {a}  <->  {b}  {note}")
