"""Check the combined Pi deck + camera/radar nose against model v5. Every number is measured from the solids."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import json
import math

import numpy as np
import cadquery as cq
from cadquery import Location, Vector

import cadkit
import deck_nose as D
import model as M

PARTS, ASSY = M.build()
design = D.build().val()
# on the real frame the part sits where its holes land on the screws: model revision 6 has the standoffs where
# David's photos put them, PART_DX behind the drawing (0 on earlier model revisions)
DX = getattr(M, "PART_DX", 0.0)
SHIFT = Location(Vector(DX, 0, 0))
part = design.moved(SHIFT)
out = {"volume_cm3": round(part.Volume() / 1000, 2), "mass_g_est": round(part.Volume() / 1000 * 9.09 / 10.51, 1), "valid": part.isValid()}
REPLACED = ("Pi deck", "Nose camera mount", "Camera", "Radar (optional)", "Deck spacers", "Deck screw", "Camera cable")
FRONT_TOP_SCREWS = ("Frame/Nose post screw L top", "Frame/Nose post screw R top", "Frame/Front post screw L top", "Frame/Front post screw R top")
others = []
for path, tl, pn, loc in cadkit.placed(ASSY, "Follow Drone 7-inch"):
    if tl.startswith(REPLACED) or path in FRONT_TOP_SCREWS:
        continue
    s = PARTS[pn][0].moved(loc)
    others.append((path, s, s.BoundingBox()))

# the four front screws, now M3x12 from the top of the deck (button head 5.7 x 1.65)
screws = []
for x, y in getattr(M, "DECK_SCREWS", None) or (D.FRONT + [((D.NOSE_SLOT[0] + D.NOSE_SLOT[1]) / 2 + dx, s * D.NOSE_Y) for s in (1, -1) for dx in (-2.5, 0.0, 2.5)]):
    sh = cq.Solid.makeCylinder(1.45, 12.0, Vector(x, y, D.Z_DECKTOP - 12.0), Vector(0, 0, 1))
    screws.append(((x, y), sh))
out["screw_shank_in_part_mm3"] = round(max(part.intersect(sh).Volume() for _, sh in screws), 3)
out["screw_thread_into_standoff_mm"] = round(12.0 - (D.Z_DECKTOP - M.Z_TOP), 1)

mounted = [(n, s.moved(SHIFT)) for n, s in D.camera_and_radar()]
items = [("printed part", part)] + mounted
hits = []
for name, s in items:
    b = s.BoundingBox()
    for path, o, ob in others:
        if ob.xmin > b.xmax + 1 or b.xmin > ob.xmax + 1 or ob.ymin > b.ymax + 1 or b.ymin > ob.ymax + 1 or ob.zmin > b.zmax + 1 or b.zmin > ob.zmax + 1:
            continue
        v = s.intersect(o).Volume()
        if v > 0.01:
            hits.append((name, path, round(v, 2)))
out["overlaps_with_drone"] = hits
self_hits = [(n, round(part.intersect(s).Volume(), 3)) for n, s in mounted]
out["camera_radar_inside_printed_part_mm3"] = [h for h in self_hits if h[1] > 0.01]
near = {}
for path, o, ob in others:
    if "Camera plate" in path or "Nose post" in path or "Top plate" in path or "Upper plate" in path:
        near[path] = round(part.distance(o), 2)
out["gaps_mm"] = near
bb = part.BoundingBox()
facts = json.load(open("../../cad/facts.json"))["facts"]          # written by cad/verify.py
out["lowest_point_of_part_z"] = round(min(bb.zmin, min(s.BoundingBox().zmin for _, s in mounted)), 1)
out["drone_lowest_point_z"] = facts["lowest_point"]
# propellers: plan-view distance to each front disc, for the piece in the propeller's height band
zb, zt = M.Z_PROP - 8.0, M.Z_PROP + M.HUB_H + 10.0
allp = part
for _, s in mounted:
    allp = allp.fuse(s)
piece = allp.intersect(cq.Solid.makeBox(1000, 1000, zt - zb, Vector(-500, -500, zb)))
out["prop_clearance_mm"] = {k: round(piece.distance(cq.Edge.makeLine(Vector(*M.MOTORS[k], zb), Vector(*M.MOTORS[k], zt))) - M.PROP_R, 1) for k in ("FL", "FR")}

# camera view: is anything inside the 103.0 x 75.0 degree view (Arducam B0393), out to 1 m?
t = math.radians(D.TILT)
lens = np.array(D.to_drone(6.2, D.Y_CAM, D.LENS[2])) + np.array([DX, 0.0, 0.0])
fwd = np.array([math.cos(t), 0, -math.sin(t)])
up = np.array([math.sin(t), 0, math.cos(t)])
right = np.cross(fwd, up)
H, V = math.radians(103.0 / 2), math.radians(75.0 / 2)
pts = []
for path, o, ob in others:
    v, _ = o.tessellate(0.5, 0.5)
    pts += [(path, np.array([[p.x, p.y, p.z] for p in v]))]
vp, _ = part.tessellate(0.3, 0.3)
pts.append(("printed part", np.array([[p.x, p.y, p.z] for p in vp])))
for _, s in mounted:
    pass
for k in M.MOTORS:                                  # spinning propellers as discs
    a = np.linspace(0, 2 * math.pi, 360)
    for r in np.linspace(10, M.PROP_R, 12):
        pts.append((f"propeller disc {k}", np.stack([M.MOTORS[k][0] + r * np.cos(a), M.MOTORS[k][1] + r * np.sin(a), np.full_like(a, M.Z_PROP + M.HUB_H / 2)], 1)))
seen = {}
for path, P in pts:
    d = P - lens
    depth = d @ fwd
    ok = (depth > 1.0) & (depth < 1000)
    if not ok.any():
        continue
    ah = np.abs(np.arctan2(d[ok] @ right, depth[ok]))
    av = np.abs(np.arctan2(d[ok] @ up, depth[ok]))
    inside = (ah < H) & (av < V)
    if inside.any():
        seen[path] = int(inside.sum())
out["things_in_camera_view"] = seen
out["camera_axis_deg_below_level"] = round(math.degrees(math.asin(-fwd[2])), 1)

# print check, upside down
flat = D.to_print(design)
vv, tt = flat.tessellate(0.05, 0.1)
P = np.array([[q.x, q.y, q.z] for q in vv]); T = np.array(tt)
A, B, C = P[T[:, 0]], P[T[:, 1]], P[T[:, 2]]
n = np.cross(B - A, C - A); ar = np.linalg.norm(n, axis=1) / 2
ok = ar > 1e-9
nz = n[ok, 2] / (2 * ar[ok]); zc = (A[ok, 2] + B[ok, 2] + C[ok, 2]) / 3
bed = (zc < 0.02) & (nz < -0.99)
steep = (nz < -math.cos(math.radians(46))) & ~bed
fb = flat.BoundingBox()
out["print_size_mm"] = [round(fb.xlen, 1), round(fb.ylen, 1), round(fb.zlen, 1)]
out["print_bed_contact_mm2"] = round(float(ar[ok][bed].sum()))
out["print_overhang_past_45deg_mm2"] = round(float(ar[ok][steep].sum()), 1)
if steep.any():
    cen = ((A[ok] + B[ok] + C[ok]) / 3)[steep]
    out["overhang_where_print_z"] = sorted({round(float(z)) for z in cen[:, 2]})[:20]
for k, v in out.items():
    print(f"{k:38s} {v}")
json.dump(out, open("results/deck_nose_checks.json", "w"), indent=1, default=str)
cq.exporters.export(cq.Workplane().add(flat), "stl/superseded/Pi deck with camera and radar nose (solid).stl", tolerance=0.01, angularTolerance=0.1)
print("STL written")
