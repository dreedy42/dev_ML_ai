"""Clash check of the whole rev 7 drone, new parts against everything. python check.py [share i of n]"""
import sys, itertools
import assemble as A, cadkit as C
from kit import prop_gap
i, n = (int(sys.argv[1]), int(sys.argv[2])) if len(sys.argv) > 2 else (0, 1)
A.build()
P = [(p, t, pn, A.PARTS[pn][0].moved(l)) for p, t, pn, l in C.placed(A.ASSY, A.TOP)]
BB = [s.BoundingBox() for *_, s in P]
new = lambda p: p.startswith(("5", "6", "7", "3 Electronics and sensors/Camera", "3 Electronics and sensors/Radar", "3 Electronics and sensors/Matek", "3 Electronics and sensors/Receiver", "4 Battery/Battery lead"))
k = tried = 0; out = []
for a, b in itertools.combinations(range(len(P)), 2):
    if not (new(P[a][0]) or new(P[b][0])): continue
    x, y = BB[a], BB[b]
    if not (x.xmin < y.xmax and y.xmin < x.xmax and x.ymin < y.ymax and y.ymin < x.ymax and x.zmin < y.zmax and y.zmin < x.zmax): continue
    k += 1
    if k % n != i: continue
    na, nb = P[a][0].split("/", 1)[1], P[b][0].split("/", 1)[1]
    if na.startswith("Wire - ") and nb.startswith("Wire - ") and na.rstrip("0123456789 ") == nb.rstrip("0123456789 "): continue
    if na.split("/")[0] == nb.split("/")[0] and "/" in na: continue
    tried += 1
    v = P[a][3].intersect(P[b][3]).Volume()
    if v > 0.5: out.append((round(v, 1), na, nb))
print("tested", tried)
for o in sorted(out, reverse=True): print(*o, sep=" | ")
if i == 0:
    for (p, _, pn, s) in P:
        if p.startswith(("5", "6")): 
            g = prop_gap(s)
            if g < 12: print("prop gap", g, p)
