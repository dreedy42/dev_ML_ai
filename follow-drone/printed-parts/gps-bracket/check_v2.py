"""Check the bracket options against the drone model and against the first bracket David printed.

Usage: python check_v2.py [option ...], for example python check_v2.py D3 for the bracket on the drone.

Everything below is measured from the built solids. Mass is scaled from the first print
(slicer: 9.09 g for 10.51 cm3 at 4 walls, 30 % cubic infill), except for an option printed solid, which gives its
own density (g_per_cm3). Stiffness is the post's bending stiffness for a load at the platform, from its real
cross-sections every 1 mm, relative to the first print. It compares shapes only: plastic and infill are left out.
"""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import json
import math
import sys

import numpy as np
import cadquery as cq
from cadquery import Vector
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

import cadkit                     # noqa: E402
import gps_bracket as GB          # noqa: E402  the printed geometry
import gps_mast_v2 as V           # noqa: E402
import model                      # noqa: E402


def untrimmed_pad():
    """The kit's anti-slip pad as it really is: model.py trims its corner round the printed bracket, this does not."""
    pad = model.prism(model.TRACE["top_plate"], model.Z_ROOF, model.Z_PAD).intersect(
        model.box(-35.0, 0, model.Z_ROOF + model.Z_PAD / 2, 170.0, 31.0, model.Z_PAD))
    for s in model.TRACE["top_slots"]:
        pad = pad.cut(model.prism(s, model.Z_ROOF - 1.0, model.Z_PAD + 2.0))
    return pad.val()



G_PER_CM3 = 9.09 / 10.51

PAD = untrimmed_pad()          # the real pad is not trimmed
PARTS, ASSY = model.build()
SKIP = ("GPS mast bracket", "GPS", "GPS foam pad", "GPS lead", "Receiver antenna", "Frame/Battery pad")
others = []
for path, tl, pn, loc in cadkit.placed(ASSY, "Follow Drone 7-inch"):
    if tl in SKIP or path in SKIP:
        continue
    s = PARTS[pn][0].moved(loc)
    others.append((path, s, s.BoundingBox()))


def sections(solid, z0, z1, step=1.0):
    """I about x (side sway) and about y (fore-aft sway) of the horizontal cross-section, every `step` mm."""
    out = []
    for z in np.arange(z0 + step / 2, z1, step):
        sec = solid.intersect(cq.Solid.makeBox(400, 400, 0.01, Vector(-300, -200, z)))
        faces = [f for f in sec.Faces() if abs(f.normalAt().z) > 0.99 and abs(f.Center().z - z) < 0.02]
        if not faces:
            out.append((z, 0.0, 0.0, 0.0))
            continue
        gp = GProp_GProps()
        for f in faces:
            p = GProp_GProps()
            BRepGProp.SurfaceProperties_s(f.wrapped, p)
            gp.Add(p)
        m = gp.MatrixOfInertia()
        out.append((z, gp.Mass(), m.Value(1, 1), m.Value(2, 2)))
    return out


def compliance(secs, z_load):
    """Tip deflection per unit load and unit E: integral of (z_load - z)^2 / I dz, for side and fore-aft loads."""
    cs = cf = 0.0
    for z, a, ix, iy in secs:
        if z > z_load:
            continue
        cs += (z_load - z) ** 2 / ix
        cf += (z_load - z) ** 2 / iy
    return cs, cf


def check(name, solid, plat_z, gps_xyz, rise, density=G_PER_CM3):
    r = {"name": name, "rise_mm": rise}
    r["valid"] = solid.isValid()
    r["volume_cm3"] = round(solid.Volume() / 1000, 2)
    r["mass_g"] = round(solid.Volume() / 1000 * density, 1)
    b = solid.BoundingBox()
    r["size_mm"] = [round(b.xlen, 1), round(b.ylen, 1), round(b.zlen, 1)]
    foot = solid.intersect(cq.Solid.makeBox(400, 400, V.FOOT_T + 0.01, Vector(-300, -200, V.Z0 - 0.005)))
    fb = foot.BoundingBox()
    r["base_footprint_mm"] = [round(fb.xlen, 1), round(fb.ylen, 1)]
    r["base_area_mm2"] = round(foot.Volume() / V.FOOT_T, 0)
    inter = solid.intersect(PAD).Volume()
    r["battery_pad_overlap_mm3"] = round(inter, 1)
    r["battery_pad_gap_mm"] = round(solid.distance(PAD), 2) if inter < 0.01 else 0.0
    hits = []
    for path, s, sb in others:
        if sb.xmin > b.xmax + 1 or b.xmin > sb.xmax + 1 or sb.ymin > b.ymax + 1 or b.ymin > sb.ymax + 1 or sb.zmin > b.zmax + 1 or b.zmin > sb.zmax + 1:
            continue
        v = solid.intersect(s).Volume()
        if v > 0.01:
            hits.append((path, round(v, 2)))
    r["overlaps_with_other_parts"] = hits
    # propeller: plan-view distance to the disc, for the piece within the propeller's height band (verify.py's method)
    zb, zt = model.Z_PROP - 8.0, model.Z_PROP + model.HUB_H + 10.0
    piece = solid.intersect(cq.Solid.makeBox(1000, 1000, zt - zb, Vector(-500, -500, zb)))
    mx, my = model.MOTORS["RL"]
    r["prop_clearance_mm"] = round(piece.distance(cq.Edge.makeLine(Vector(mx, my, zb), Vector(mx, my, zt))) - model.PROP_R, 1)
    # hex key straight down onto the screw, and the screw head's seat
    key = cq.Solid.makeCylinder(2.5, 150.0, Vector(V.HOLE[0], V.HOLE[1], V.Z0 + V.FOOT_T + 1.7), Vector(0, 0, 1))
    r["hex_key_5mm_shaft_clash_mm3"] = round(solid.intersect(key).Volume(), 2)
    head = cq.Solid.makeCylinder(5.7 / 2, 3.0, Vector(V.HOLE[0], V.HOLE[1], V.Z0 + V.FOOT_T + 0.02), Vector(0, 0, 1))
    r["screw_head_clash_mm3"] = round(solid.intersect(head).Volume(), 2)
    seat = foot.intersect(cq.Solid.makeCylinder(5.7 / 2, V.FOOT_T, Vector(V.HOLE[0], V.HOLE[1], V.Z0), Vector(0, 0, 1)))
    r["head_seat_area_mm2"] = round(seat.Volume() / V.FOOT_T, 1)
    # print check lying on the outboard face
    flat = V.to_print(solid)
    vv, tt = flat.tessellate(0.02, 0.1)
    P = np.array([[q.x, q.y, q.z] for q in vv])
    T = np.array(tt)
    A, B, C = P[T[:, 0]], P[T[:, 1]], P[T[:, 2]]
    n = np.cross(B - A, C - A)
    ar = np.linalg.norm(n, axis=1) / 2
    ok = ar > 1e-9
    nz = n[ok, 2] / (2 * ar[ok])
    zc = (A[ok, 2] + B[ok, 2] + C[ok, 2]) / 3
    bed = (zc < 0.02) & (nz < -0.99)
    steep = (nz < -math.cos(math.radians(46))) & ~bed
    r["print_bed_contact_mm2"] = round(float(ar[ok][bed].sum()), 0)
    r["print_overhang_past_45deg_mm2"] = round(float(ar[ok][steep].sum()), 1)
    r["print_height_mm"] = round(flat.BoundingBox().zlen, 1)
    # stiffness: post sections from the top of the foot to the platform underside
    secs = sections(solid, V.Z0 + V.FOOT_T, plat_z)
    r["_compliance"] = compliance(secs, plat_z)
    r["gps_centre"] = [round(c, 1) for c in gps_xyz]
    return r


results = {}
ref = GB.build().val()
results["printed"] = check("Printed (for reference)", ref, GB.ZP, (GB.GPS_X if hasattr(GB, "GPS_X") else (GB.PX0 + GB.PX1) / 2,
                                                                   (GB.PY0 + GB.Y_OUT) / 2, GB.ZP + GB.PLAT_T), GB.RISE)
solids = {}
for k, p in V.VARIANTS.items():
    if len(sys.argv) > 1 and k not in sys.argv[1:]:
        continue
    s = V.build(p).val()
    solids[k] = s
    g = V.Geo(p)
    results[k] = check(p["name"], s, g.ZP, g.GPS, p["rise"], p.get("g_per_cm3", G_PER_CM3))
cs0, cf0 = results["printed"]["_compliance"]
for k, r in results.items():
    cs, cf = r.pop("_compliance")
    r["stiffness_side_pct"] = round(100 * cs0 / cs)
    r["stiffness_fore_aft_pct"] = round(100 * cf0 / cf)
    print(f"\n{r['name']}")
    for kk, vv in r.items():
        if kk != "name":
            print(f"   {kk:34s} {vv}")
json.dump(results, open("results/v2_checks" + ("_" + "_".join(sys.argv[1:]) if len(sys.argv) > 1 else "") + ".json", "w"), indent=1)
# the bracket on the drone goes in stl/, everything it replaced in stl/superseded/
STL = {"D3": "stl/GPS bracket D3 keyed.stl", "C2": "stl/superseded/GPS bracket C flush (printed).stl"}
for k, s in solids.items():
    out = _pathlib.Path(STL.get(k, f"stl/superseded/GPS bracket option {k}.stl"))
    out.parent.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(cq.Workplane().add(V.to_print(s)), str(out), tolerance=0.01, angularTolerance=0.1)
print("\nSTL written")
