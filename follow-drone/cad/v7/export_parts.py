"""STEP and print-ready STL of each printed part, plus the mass table. python export_parts.py OUTDIR"""
import sys, os, json
import assemble as A, cadquery as cq
from kit import mass
d = sys.argv[1]; os.makedirs(d, exist_ok=True); seen = {}; rows = []
for n, s, p, mat in A.new_parts():
    kind = n.rstrip("FLR12 ") if n.startswith("Arm") else n.rstrip("12 ") if n.startswith("Mast") else n
    g = round(s.Volume() / 1000 * (1.21 if "TPU" in mat else 1.07), 2)
    if kind in seen: seen[kind]["qty"] += 1; continue
    b = p.BoundingBox(); p = p.translate(cq.Vector(-b.xmin, -b.ymin, -b.zmin))
    seen[kind] = dict(name=kind, qty=1, material=mat, grams_each=g, print_size=[round(v, 1) for v in (b.xlen, b.ylen, b.zlen)], solids=len(s.Solids()), valid=s.isValid())
    if n == "Pi hat": continue                       # the hat's own thread exports it
    cq.exporters.export(cq.Workplane().add(s), f"{d}/{kind}.step"); cq.exporters.export(cq.Workplane().add(p), f"{d}/{kind}.stl", tolerance=0.02, angularTolerance=0.15)
json.dump(list(seen.values()), open(d + "/parts.json", "w"), indent=1)
for r in seen.values(): print(r)
