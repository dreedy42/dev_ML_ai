"""Check the two-screw GPS holders against the drone model, and compare their strength with D3 by finite elements.

Usage: python check_twin.py E1, E2 or D3 (add nofit for strength only). Everything is measured from the built solids.
Strength: 0.8 mm cube elements, solid ASA (E 2000 MPa, Poisson 0.35, a textbook value), held where the screw heads clamp the
feet. It compares shapes under the same push; it is not a breaking-load certificate.
"""
import json, math, pathlib, sys
HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1] / "cad"), str(HERE)]
import numpy as np
import cadquery as cq
from cadquery import Vector
from scipy.sparse import coo_matrix, diags, triu
from shapely import contains_xy
import trimesh
import cadkit, model
import gps_mast_v2 as V
import gps_twin as T

import os
H = float(os.environ.get('FEA_H', 0.8))
E_MOD, NU = 2000.0, 0.35


def tri(solid, tol=0.03):
    v, t = solid.tessellate(tol, 0.15)
    return trimesh.Trimesh([[p.x, p.y, p.z] for p in v], t)


# ------------------------------------------------------------- finite elements
class Solver:
    """Direct solve: pypardiso if installed, else SciPy (slower)."""
    def __init__(self, K):
        try:
            import pypardiso
            self.ps, self.K = pypardiso.PyPardisoSolver(mtype=2), triu(K, format="csr")
            self.ps.factorize(self.K)
            def f(b):
                x = self.ps.solve(self.K, b); self.ps.free_memory(everything=True); return x
            self.f = f
        except ImportError:
            from scipy.sparse.linalg import splu
            self.f = splu(K.tocsc(), permc_spec="MMD_AT_PLUS_A", options=dict(SymmetricMode=True)).solve

    def __call__(self, b):
        return self.f(b)


def hex_ke():
    c = E_MOD / ((1 + NU) * (1 - 2 * NU))
    D = np.zeros((6, 6)); D[:3, :3] = NU * c; D[range(3), range(3)] = (1 - NU) * c; D[range(3, 6), range(3, 6)] = (1 - 2 * NU) / 2 * c
    cs = np.array([[i, j, k] for k in (0, 1) for j in (0, 1) for i in (0, 1)]) * 2.0 - 1

    def B(q):
        dN = np.array([[c_[0] * (1 + c_[1] * q[1]) * (1 + c_[2] * q[2]), c_[1] * (1 + c_[0] * q[0]) * (1 + c_[2] * q[2]),
                        c_[2] * (1 + c_[0] * q[0]) * (1 + c_[1] * q[1])] for c_ in cs]) / 8 * 2 / H
        b = np.zeros((6, 24))
        for a, (x, y, z) in enumerate(dN):
            b[:, 3 * a:3 * a + 3] = [[x, 0, 0], [0, y, 0], [0, 0, z], [y, x, 0], [0, z, y], [z, 0, x]]
        return b
    g = 1 / math.sqrt(3)
    K = sum(B(q).T @ D @ B(q) for q in cs * g) * (H / 2) ** 3
    return K, D @ B((0, 0, 0))


def fea(solid, screws, plat_c, layer_n):
    """Peak stresses and movement for a 10 N push on the platform in four directions, and a 100 N mm twist."""
    m = tri(solid); lo, hi = m.bounds
    n = np.ceil((hi - lo) / H).astype(int)
    xs, ys, zs = [lo[i] + (np.arange(n[i]) + .5) * H for i in range(3)]
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    vox = np.zeros(n, bool)
    for k, z in enumerate(zs):
        sec = m.section([0, 0, 1], [0, 0, z + 1e-4])
        if sec is None: continue
        p, M = sec.to_2D(to_2D=np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, -z - 1e-4], [0, 0, 0, 1.0]]))
        for poly in p.polygons_full: vox[:, :, k] |= contains_xy(poly, X, Y)
    el = np.argwhere(vox)
    nn = n + 1
    off = np.array([[i, j, k] for k in (0, 1) for j in (0, 1) for i in (0, 1)])
    ids = ((el[:, None] + off) @ np.array([nn[1] * nn[2], nn[2], 1]))
    u, inv = np.unique(ids, return_inverse=True); con = inv.reshape(ids.shape)
    P = np.stack(np.unravel_index(u, nn), 1) * H + lo
    dof = (con[:, :, None] * 3 + np.arange(3)).reshape(len(el), 24)
    K0, S0 = hex_ke()
    K = coo_matrix((np.tile(K0.ravel(), len(el)), (np.repeat(dof, 24, 1).ravel(), np.tile(dof, 24).ravel()))).tocsr()
    fixed = np.zeros(len(u), bool)
    for sx, sy in screws:                     # the clamped ring: foot thickness under the 5.7 mm head
        fixed |= (np.hypot(P[:, 0] - sx, P[:, 1] - sy) < 2.9) & (P[:, 2] < V.Z0 + V.FOOT_T + .4)
    free = np.repeat(~fixed, 3)
    Kf = K[free][:, free]
    # the underside can press on the carbon top plate (within its 19.5 mm half width) but not pull on it
    under = np.repeat((P[:, 2] < lo[2] + .01) & (np.abs(P[:, 1]) < 19.6), 3) & (np.tile([0, 0, 1], len(u)) == 1)
    under = under[free]

    def solve(b):
        act = np.zeros(len(b), bool)
        for _ in range(12):
            x = Solver(Kf + diags(act * 1e6).tocsr())(b)
            new = under & np.where(act, x < 0, x < -1e-7)
            if (new == act).all(): break
            act = new
        return x
    # load spread over the platform
    pl = (np.abs(P[:, 0] - plat_c[0]) < 10) & (np.abs(P[:, 1] - plat_c[1]) < 10) & (np.abs(P[:, 2] - (plat_c[2] - 1.5)) < 1.6)
    cen = P[el].mean(1) if False else el * H + lo + H / 2
    far = np.ones(len(el), bool)
    for sx, sy in screws: far &= np.hypot(cen[:, 0] - sx, cen[:, 1] - sy) > 4.0
    far |= cen[:, 2] > V.Z0 + 12
    far &= ~((np.abs(cen[:, 0] - plat_c[0]) < 11) & (np.abs(cen[:, 1] - plat_c[1]) < 11) & (np.abs(cen[:, 2] - (plat_c[2] - 1.5)) < 1.7))
    out = {}
    r = P[pl] - P[pl].mean(0)
    for name, d in {"side": (0, 1, 0), "back": (-1, 0, 0), "forward": (1, 0, 0), "down": (0, 0, -1), "twist": None}.items():
        F = np.zeros((len(u), 3))
        if d is None:
            t = np.stack([-r[:, 1], r[:, 0], 0 * r[:, 0]], 1); F[pl] = t * 100.0 / (r[:, 0] ** 2 + r[:, 1] ** 2).sum()
        else: F[pl] = np.array(d) * 10.0 / pl.sum()
        x = solve(F.ravel()[free])
        U = np.zeros(3 * len(u)); U[free] = x
        s = U[dof] @ S0.T
        vm = np.sqrt(.5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) + 3 * (s[:, 3:] ** 2).sum(1))
        nx, ny, nz = layer_n
        peel = s[:, 0] * nx * nx + s[:, 1] * ny * ny + s[:, 2] * nz * nz + 2 * (s[:, 3] * nx * ny + s[:, 4] * ny * nz + s[:, 5] * nx * nz)
        top = lambda q: float(np.sort(q[far])[-max(20, far.sum() // 1000):].mean())       # mean of the worst 0.1 %
        w = cen[far][np.argmax(vm[far])]
        out[name] = dict(worst_at=[round(float(c), 1) for c in w], stress_mpa=round(top(vm), 2), layer_peel_mpa=round(top(peel), 2),
                         move_mm=round(float(np.linalg.norm(U.reshape(-1, 3)[pl], axis=1).max()), 3))
    out["_elements"] = len(el)
    return out


# ------------------------------------------------------------- fit
def untrimmed_pad():
    pad = model.prism(model.TRACE["top_plate"], model.Z_ROOF, model.Z_PAD).intersect(model.box(-35.0, 0, model.Z_ROOF + model.Z_PAD / 2, 170.0, 31.0, model.Z_PAD))
    for s in model.TRACE["top_slots"]: pad = pad.cut(model.prism(s, model.Z_ROOF - 1.0, model.Z_PAD + 2.0))
    return pad.val()


def fit(p, solid):
    PARTS, ASSY = model.build(); g = T.Geo(p); r = {}
    b = solid.BoundingBox()
    skip = ("GPS mast bracket", "GPS", "GPS foam pad", "GPS lead", "Receiver antenna")
    hits, near = [], []
    for path, tl, pn, loc in cadkit.placed(ASSY, "Follow Drone 7-inch"):
        if tl in skip or path in skip: continue
        if path.startswith("Frame/Rear post screw") and path.endswith("top"): continue          # lifted by the foot: tested below
        s = PARTS[pn][0].moved(loc); q = s.BoundingBox()
        if q.xmin > b.xmax + 4 or b.xmin > q.xmax + 4 or q.ymin > b.ymax + 4 or b.ymin > q.ymax + 4 or q.zmin > b.zmax + 4 or b.zmin > q.zmax + 4: continue
        v = solid.intersect(s).Volume()
        (hits if v > .01 else near).append((path, round(v, 2) if v > .01 else round(solid.distance(s), 2)))
    r["overlaps_with_drone"] = hits
    r["nearest_parts_mm"] = sorted(near, key=lambda t: t[1])[:6]
    r["battery_pad_gap_mm"] = round(solid.distance(untrimmed_pad()), 2)
    nx, nz = model.XT_N
    plug = cq.Solid.makeBox(8.1, 15.8, 46.0, Vector(-4.05, -7.9, 0)).rotate(Vector(), Vector(0, 1, 0), model.XT_TILT).translate(Vector(model.XT_C[0] + nx, 0, model.XT_C[1] + nz))
    r["plug_pulled_30mm_overlap_mm3"] = round(solid.intersect(plug).Volume(), 2)
    zb, zt = model.Z_PROP - 8.0, model.Z_PROP + model.HUB_H + 10.0
    pc = solid.intersect(cq.Solid.makeBox(1000, 1000, zt - zb, Vector(-500, -500, zb)))
    r["prop_clearance_mm"] = [round(pc.distance(cq.Edge.makeLine(Vector(*model.MOTORS[m], zb), Vector(*model.MOTORS[m], zt))) - model.PROP_R, 1) for m in ("RL", "RR")]
    worst = 0
    for sp in (24.0, 24.6, 26.0, 28.0):
        for s in (1, -1):
            c = Vector(T.SX, s * sp / 2, V.Z0 + 3.02)
            tool = cq.Solid.makeCylinder(3.5, .5, c).fuse(cq.Solid.makeCylinder(2.85, 2.2, c)).fuse(cq.Solid.makeCylinder(2.5, 150, c)).fuse(cq.Solid.makeCylinder(1.5, 6, c - Vector(0, 0, 4)))
            worst = max(worst, solid.intersect(tool).Volume())
    r["screw_washer_and_key_overlap_mm3"] = round(worst, 3)
    foot = solid.intersect(cq.Solid.makeBox(400, 400, 1, Vector(-300, -200, V.Z0 + 1)))
    seat = foot.intersect(cq.Solid.makeCylinder(2.85, 1, Vector(T.SX, 13, V.Z0 + 1)))
    r["seat_under_head_mm2"] = round(seat.Volume(), 1)
    seat = foot.intersect(cq.Solid.makeCylinder(3.5, 1, Vector(T.SX, 13, V.Z0 + 1)))
    r["seat_under_7mm_washer_mm2"] = round(seat.Volume(), 1)
    f = T.to_print(solid, p); m = tri(f)
    n, a, zc = m.face_normals, m.area_faces, m.triangles_center[:, 2]
    bed = (zc < .05) & (n[:, 2] < -.99)
    st = (n[:, 2] < -math.cos(math.radians(46))) & ~bed
    r["bed_contact_mm2"] = round(float(a[bed].sum())); r["overhang_past_45_mm2"] = round(float(a[st].sum()), 1)
    r["volume_cm3"] = round(solid.Volume() / 1000, 2); r["mass_g"] = round(solid.Volume() / 1000 * p["g_per_cm3"], 1)
    r["gps_centre"] = [round(c, 1) for c in g.GPS]
    return r


if __name__ == "__main__":
    k = sys.argv[1]
    if k == "D3":
        p = V.VARIANTS["D3"]; s = V.build(p).val(); g = V.Geo(p)
        res = {"strength": fea(s, [V.HOLE], (g.GPS[0], g.GPS[1], g.ZP + p["plat_t"]), (0, 1, 0)), "mass_g": 8.1}
    else:
        p = T.VARIANTS[k]; s = T.build(p).val(); g = T.Geo(p); a = math.radians(g.lean)
        res = {"name": p["name"], **(fit(p, s) if "nofit" not in sys.argv else {}), "strength": fea(s, [(T.SX, 13.0), (T.SX, -13.0)], (g.PX0 + 12, 0, g.ZT), (math.cos(a), 0, math.sin(a)))}
    json.dump(res, open(HERE / f"results/twin_{k}.json", "w"), indent=1)
    print(k, json.dumps(res, indent=1))
