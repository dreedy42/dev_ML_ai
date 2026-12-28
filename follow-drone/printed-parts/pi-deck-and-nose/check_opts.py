"""Run the deck-nose checks on every option in nose_opts. Every number is measured from the solids."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import json, math, sys, time
import numpy as np
import cadquery as cq
from cadquery import Location, Vector
import cadkit, model as M, nose_opts as NO, island_check as IC

PARTS, ASSY = M.build()
REPLACED = ("Pi deck", "Nose camera mount", "Camera", "Radar", "Deck spacers", "Deck screw")
FRONT_TOP_SCREWS = ("Frame/Nose post screw L top", "Frame/Nose post screw R top", "Frame/Front post screw L top", "Frame/Front post screw R top")
others = []
for path, tl, pn, loc in cadkit.placed(ASSY, "Follow Drone 7-inch"):
    if tl.startswith(REPLACED) or path in FRONT_TOP_SCREWS:
        continue
    s = PARTS[pn][0].moved(loc)
    others.append((path, s, s.BoundingBox()))
view_pts = []
for path, o, ob in others:
    v, _ = o.tessellate(0.5, 0.5)
    view_pts.append((path, np.array([[p.x, p.y, p.z] for p in v])))
for k in M.MOTORS:
    a = np.linspace(0, 2 * math.pi, 360)
    for r in np.linspace(10, M.PROP_R, 12):
        view_pts.append((f"propeller disc {k}", np.stack([M.MOTORS[k][0] + r * np.cos(a), M.MOTORS[k][1] + r * np.sin(a), np.full_like(a, M.Z_PROP + M.HUB_H / 2)], 1)))


def section_stiffness(part, x):
    """Bending stiffness of the deck's cross-section at x (about a horizontal axis across the drone), mm^4."""
    cut = part.intersect(cq.Solid.makeBox(0.2, 200, 4.0, Vector(x - 0.1, -100, M.Z_DECKTOP - 3.5)))
    v, t = cut.tessellate(0.05, 0.1)
    if not t:
        return 0.0
    # integrate over the slice volume: I = sum dV (z - zc)^2 / width
    sol = cut.Solids()
    I = 0.0
    for s in sol:
        bb = s.BoundingBox()
        w = s.Volume() / 0.2 / max(bb.zlen, 1e-6)          # width of a rectangular strip
        I += w * bb.zlen ** 3 / 12 + w * bb.zlen * 0.0
    return I


def hits_with_drone(named):
    """Every overlap between the (name, solid) pairs and the rest of the drone."""
    hits = []
    for name, s in named:
        b = s.BoundingBox()
        for path, o, ob in others:
            if ob.xmin > b.xmax + 1 or b.xmin > ob.xmax + 1 or ob.ymin > b.ymax + 1 or b.ymin > ob.ymax + 1 or ob.zmin > b.zmax + 1 or b.zmin > ob.zmax + 1:
                continue
            v = s.intersect(o).Volume()
            if v > 0.01:
                hits.append((name, path, round(v, 2)))
    return hits


def in_view(D, part, mounted, DX):
    """What the camera sees of the drone, the propeller discs, the printed part and the radar, out to 1 m."""
    t = math.radians(D.TILT)
    lens = np.array(D.to_drone(6.2, D.Y_CAM, D.LENS[2])) + np.array([DX, 0.0, 0.0])
    fwd = np.array([math.cos(t), 0, -math.sin(t)]); up = np.array([math.sin(t), 0, math.cos(t)]); right = np.cross(fwd, up)
    H, V = math.radians(103.0 / 2), math.radians(75.0 / 2)
    vp, _ = part.tessellate(0.3, 0.3)
    seen = {}
    for path, P in view_pts + [("printed part", np.array([[p.x, p.y, p.z] for p in vp]))] + \
            [(n, np.array([[p.x, p.y, p.z] for p in s.tessellate(0.3, 0.3)[0]])) for n, s in mounted if n.startswith("Radar")]:
        d = P - lens
        depth = d @ fwd
        ok = (depth > 1.0) & (depth < 1000)
        if not ok.any():
            continue
        inside = (np.abs(np.arctan2(d[ok] @ right, depth[ok])) < H) & (np.abs(np.arctan2(d[ok] @ up, depth[ok])) < V)
        if inside.any():
            seen[path] = int(inside.sum())
    return seen


def check(D):
    out = {"option": D.key, "title": D.title}
    t0 = time.time()
    design = D.build().val()
    # on the real frame the part sits where its holes land on the screws: model revision 6 has the standoffs where
    # David's photos put them, PART_DX behind the drawing (0 on earlier model revisions)
    DX = getattr(M, "PART_DX", 0.0)
    SHIFT = Location(Vector(DX, 0, 0))
    part = design.moved(SHIFT)
    out["valid"] = part.isValid()
    out["solids"] = len(part.Solids())
    out["volume_cm3"] = round(design.Volume() / 1000, 2)
    out["mass_g"] = round(design.Volume() / 1000 * 9.09 / 10.51, 1)
    out["part_dx_on_frame"] = round(DX, 1)
    shanks = []
    screws = getattr(M, "DECK_SCREWS", None) or ([(fx, fy + dy) for fx, fy in D.FRONT for dy in (-0.55, 0.0, 0.55)] +
                                                 [((D.NOSE_SLOT[0] + D.NOSE_SLOT[1]) / 2 + dx, s * D.NOSE_Y + dy) for s in (1, -1) for dx in (-3.5, 0.0, 3.5) for dy in (-0.6, 0.6)])
    for x, y in screws:
        shanks.append(part.intersect(cq.Solid.makeCylinder(1.45, 12.0, Vector(x, y, D.Z_DECKTOP - 12.0), Vector(0, 0, 1))).Volume())
    out["screw_shank_in_part_mm3"] = round(max(shanks), 3)
    mounted = [(n, s.moved(SHIFT)) for n, s in D.camera_and_radar()]
    out["overlaps_with_drone"] = hits_with_drone([("printed part", part)] + mounted)
    out["camera_radar_inside_part"] = [(n, round(part.intersect(s).Volume(), 3)) for n, s in mounted if part.intersect(s).Volume() > 0.01]
    out["gap_to_camera_plates_mm"] = round(min(part.distance(o) for p, o, ob in others if "Camera plate" in p), 2)
    bb = part.BoundingBox()
    out["lowest_point_z"] = round(min(bb.zmin, min(s.BoundingBox().zmin for _, s in mounted)), 1)
    zb, zt = M.Z_PROP - 8.0, M.Z_PROP + M.HUB_H + 10.0
    allp = part
    for _, s in mounted:
        allp = allp.fuse(s)
    piece = allp.intersect(cq.Solid.makeBox(1000, 1000, zt - zb, Vector(-500, -500, zb)))
    out["prop_clearance_mm"] = min(round(piece.distance(cq.Edge.makeLine(Vector(*M.MOTORS[k], zb), Vector(*M.MOTORS[k], zt))) - M.PROP_R, 1) for k in ("FL", "FR"))
    out["things_in_camera_view"] = in_view(D, part, mounted, DX)
    if D.CAM_TURN:                                  # the camera fits either way up: check the other way too
        turn = D.CAM_TURN
        D.turn_camera(0)
        flipped = [(n, s.moved(SHIFT)) for n, s in D.camera_and_radar() if n.startswith("Camera")]
        out["camera_connector_on_top"] = {
            "overlaps_with_drone": hits_with_drone(flipped),
            "camera_inside_part": [(n, round(part.intersect(s).Volume(), 3)) for n, s in flipped if part.intersect(s).Volume() > 0.01],
            "things_in_camera_view": in_view(D, part, mounted, DX)}
        D.turn_camera(turn)
    flat = D.to_print(design)
    isl, leaks, occ = IC.islands(flat)
    out["mid_air_regions"] = len(isl)
    out["mesh_leaks"] = leaks
    oh = IC.overhangs(occ)
    out["overhang_mm2"] = round(sum(o[0] for o in oh), 1)
    out["bed_contact_mm2"] = round(float(occ[0].sum()) * IC.D * IC.D)
    fb = flat.BoundingBox()
    out["print_size_mm"] = [round(fb.xlen, 1), round(fb.ylen, 1), round(fb.zlen, 1)]
    out["face_width_mm"] = round(D.Y_FACE[1] - D.Y_FACE[0], 1)
    out["deck_section_mm4_at_x20"] = round(section_stiffness(part, 20.0), 1)
    out["seconds"] = round(time.time() - t0)
    folder = "stl" if D.key == M.NOSE_OPTION else "stl/superseded"        # the nose on the model, and the ones it replaced
    cq.exporters.export(cq.Workplane().add(flat), f"{folder}/Option {D.key}.stl", tolerance=0.01, angularTolerance=0.1)
    return out


if __name__ == "__main__":
    import os
    os.makedirs("stl/superseded", exist_ok=True)
    keys = sys.argv[1:] or [d.key for d in NO.OPTIONS]
    res = {}
    try:
        res = json.load(open("results/options_checks.json"))
    except Exception:
        pass
    for D in NO.OPTIONS:
        if D.key not in keys:
            continue
        try:
            r = check(D)
        except Exception as e:
            r = {"option": D.key, "title": D.title, "error": repr(e)}
        res[D.key] = r
        print(json.dumps(r, default=str))
        json.dump(res, open("results/options_checks.json", "w"), indent=1, default=str)
    BAD = ("error", "overlaps_with_drone", "camera_radar_inside_part", "things_in_camera_view", "mid_air_regions")
    failed = [k for k in keys if k not in res or not res[k].get("valid", True) or any(res[k].get(b) for b in BAD)]
    if failed:
        print("FAILED:", ", ".join(failed))
        sys.exit(1)
