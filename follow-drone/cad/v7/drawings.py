"""Engineering drawings for Follow Drone rev 7: A3 sheets, third-angle, exact hidden-line views, dimensions measured from the solids.
One multi-page PDF, one DXF per sheet.

    from drawings import *                      # Book, sheets, dimension helpers
    bk = Book()
    items = kept_items(kit.load(skip=()))       # the kept hardware as parts-list items; append your own with item(...)
    items += [item("Nose", nose_shape, "ASA, printed", offset=(60, 0, 40))]          # mass is measured from the solid if not given
    bk.ga_sheet(items)                          # 1  general arrangement
    bk.exploded_sheet(items)                    # 2  exploded isometric, balloons, parts list
    bk.part_sheet("Bay tub", tub, print_shape=tub_as_printed,                        # 3  a part; everything else is optional
        base="nose" or "side" (front view from the nose, or from the right side with the nose to the right; left out: whichever draws larger), views=("front", "top", "right"), sections=[("y", 0.0)], hidden=("front",),
        dims=lambda p: [H("front", p.far((0,-1,0)), p.far((0,1,0)), "bottom"), V("right", p.pt(x,y,z), p.pt(x,y,z), "right"),
                        HOLE("top", [p.hole("A1"), p.hole("A2")]), RAD("front", p.fillet((x,y,z))), ANG("right", p1, p2, "v"), LEAD("top", p1, "text")],
        notes=["..."])
    bk.wiring_sheet(blocks, wires, tables)      # 4  schematic: see dwg_schem.py for the records
    bk.route_sheet(items, lanes)                # 5  wire lanes over the drone in grey
    bk.save("/path/Follow Drone rev 7 drawings.pdf", dxf_dir="/path/dxf");  bk.png("/path/png")     # save() prints the text and line checks

dims=None draws the overall sizes. dims records: H / V (horizontal / vertical; side "bottom" "top" "left" "right"; tiers are sorted by themselves), AL (aligned),
ANG (apex, point, ref "v" "h" or a point), RAD, HOLE, ORD (ordinate row from a datum), LEAD (note). View names: front top right left bottom rear, and section letters.
p = Pick(shape): p.pt(x, y, z) snaps to the nearest vertex (error if none within 1.5 mm), p.far(dir, tie-break), p.hole("A1"), p.fillet(near), p.face(normal).
Holes are found and labelled A1, A2, B1 ... by themselves and go into a hole table; print(holes(shape)) lists them.
"""
import math, os, sys, time, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import cadquery as cq
from cadquery import Vector
from shapely.geometry import LineString, box as sbox
from dwg_core import *
from dwg_core import K
from dwg_hlr import *
from dwg_dims import *
from dwg_dims import T0, TS, TH
import dwg_dims as DD

INFO = dict(project="Follow Drone rev 7", status="NOT YET BUILT: for review", by="Claude for David", date="2027-01-01",
            tolerances=["Printed parts ±0.3 mm", "Holes +0.2 / 0 mm", "Do not scale the drawing"])
SCALES = (5, 2, 1, 1 / 2, 1 / 2.5, 1 / 5, 1 / 10)
ASA = 1.07                                              # g/cm3
HERE = os.path.dirname(os.path.abspath(__file__))


def sname(s):
    return f"{num(s)}:1" if s >= 1 else f"1:{num(1 / s)}"


def item(name, shapes, mat="", mass=None, qty=1, offset=(0, 0, 0), est=False, rho=ASA, trail=None, dup=()):
    """One line of the parts list. mass = grams for all of them together (None: measured from the solids with density rho)."""
    s = [shp(x) for x in (shapes if isinstance(shapes, (list, tuple)) else [shapes])]
    return dict(name=name, shapes=s, mat=mat, mass=mass if mass is not None else sum(x.Volume() for x in s) / 1000 * rho, qty=qty, offset=offset, est=est, trail=trail)


def centroid(items):
    """Centre of gravity from the item masses, each spread evenly over the item's own solids."""
    M, c = 0.0, np.zeros(3)
    for it in items:
        v = np.array([s.Volume() for s in it["shapes"]]); g = np.array([cq.Shape.centerOfMass(s).toTuple() for s in it["shapes"]])
        c += it["mass"] * (v[:, None] * g).sum(0) / v.sum(); M += it["mass"]
    return M, c / M


def kept_items(B):
    """The kept hardware from kit.load(skip=()) as parts-list items. Masses: published or weighed values from facts.json; 'est' = estimate."""
    P = lambda *pre: [o["shape"] for o in B if o["path"].startswith(pre)]
    fr = lambda *n: P(*["Frame/" + k for k in n])
    IF, LST = "iFlight Chimera7 ECO kit", "bought"
    hub = [(59.615, 134.96), (59.615, -134.96), (-139.84, 124.165), (-139.84, -124.165)]
    up = lambda x, y, *z: ((x, y, z[0]), (x, y, z[1]))
    return [
        item("Bottom plate, posts, screws", fr("Bottom", "Rear post", "Neck post", "Front post", "Nose post", "Arm bolt"), IF + ", carbon 3 mm, steel", 96, 1, (0, 0, -120), True),
        item("Arm with bumper", fr("Arm F", "Arm R", "Arm bumper"), IF + ", carbon 6 mm, TPU", 140, 4, (0, 0, -55), True),
        item("Upper plate, camera plates", fr("Upper", "Camera"), IF + ", carbon 3 mm", 38, 1, (0, 0, 0), True, trail=[up(3.75 + a, b, -120, 160) for a, b in ((15.25, -15.25), (-15.25, 15.25))]),
        item("Top plate with battery pad", fr("Top", "Battery pad", "Logo"), IF + ", carbon 2 mm", 34.5, 1, (0, 0, 135), True),
        item("Rear mount, XT60 holder", fr("Rear mount", "XT60"), IF + ", TPU", 22, 1, (-90, 0, 10), True),
        item("Motor ECO II 2807, 1300 KV", P("Motor "), "EMAX, 4 screws M3x8 each", 216, 4, (0, 0, 10)),
        item("Propeller 7x4x3", P("Propeller"), "HQProp, 2 CW + 2 CCW, M5 nut", 34, 4, (0, 0, 60), trail=[up(x, y, -45, 95) for x, y in hub]),
        item("4-in-1 ESC, 55 A AM32", P("Stack/ESC"), "MicoAir", 17, 1, (0, 0, 40), True),
        item("Flight controller MicoAir743 V2", P("Stack/Flight", "Stack/Sp", "Stack/Gr", "Stack/Stack"), "MicoAir, 4 screws M3x30", 13, 1, (0, 0, 75), True),
        item("Battery 6S with XT60", P("Battery/"), "CNHL Black", 339, 1, (0, 0, 185)),
        item("Battery strap with buckle", P("Battery strap", "Strap"), IF, 18, 2, (0, 0, 285), True),
        item("Remote ID module", P("Remote"), LST + ", on hook-and-loop pad", 20, 1, (0, 0, 330)),
        item("Raspberry Pi 5, cooler, AI HAT+ 2", P("Pi 5", "Pi standoffs"), "Raspberry Pi, M2.5 standoffs", 127, 1, (60, 0, 170)),
        item("GPS holder E1", P("GPS holder"), "ASA, printed", None, 1, (-60, 0, 175)),
        item("GPS M10G-5883", P("GPS/"), "MicoAir", 9, 1, (-60, 0, 220)),
    ]


# ------------------------------------------------------------------ small drawing helpers
def vtitle(sh, v, s=None, dy=0.0, scale=None):
    x0, y0, x1, y1 = v.box(); t = s or v.title
    sh.text((x0 + x1) / 2, y0 - 7.4 - dy, t, 2.5, "c", bold=True)
    if scale:
        sh.text((x0 + x1) / 2, y0 - 11.6 - dy, "SCALE " + scale, 2.5, "c")


def cross(sh, x, y, r):
    k = r + max(1.6, r * 0.25); sh.line(x - k, y, x + k, y, "CENTRE"); sh.line(x, y - k, x, y + k, "CENTRE")


def centrelines(sh, v, hs, sym, inside_only=True):
    for h in hs:
        a = np.array(h.axis); c = v.P(h.pos); al = abs(a @ v.d)
        if al > 0.999:
            r = h.d / 2 * v.s
            if h.slot:
                sd = np.array(h.slot_dir); q = v.P(np.array(h.pos) + sd * (h.slot - h.d) / 2) - c; L = np.hypot(*q); u = q / L if L > 1e-6 else np.array((1, 0)); n = np.array((-u[1], u[0])); k = max(1.6, r * 0.25)
                sh.line(*(c - u * (L + r + k)), *(c + u * (L + r + k)), "CENTRE"); sh.line(*(c - n * (r + k)), *(c + n * (r + k)), "CENTRE")
            else:
                cross(sh, *c, r)
        elif al < 0.05 and h.depth * v.s > 2 and (v.hidden or getattr(v, "cut", None) and abs(np.array(h.pos)["xyz".index(v.cut[0])] - v.cut[1]) < h.d / 2):
            e = v.P(np.array(h.pos) - a * h.depth); d = (c - e) / max(np.hypot(*(c - e)), 1e-6); sh.line(*(e - d * 2.5), *(c + d * 2.5), "CENTRE")
    if sym and abs(v.r[1]) > 0.999:
        x = v.P((0, 0, 0))[0]; b = v.box(); sh.line(x, b[1] - 4, x, b[3] + 4, "CENTRE")


def cutmark(sh, v, sec):
    """Cutting-plane line with arrows on a view in which the plane is seen edge-on."""
    ax, at = sec.cut; i = "xyz".index(ax); b = v.box(); d3 = -sec.d; a = np.array((d3 @ v.r, d3 @ v.u))
    o = [0, 0, 0]; o[i] = at; p = v.P(o)
    vert = abs(v.r[i]) > 0.999
    E = [(p[0], b[1] - 6), (p[0], b[3] + 6)] if vert else [(b[0] - 6, p[1]), (b[2] + 6, p[1])]
    sh.line(*E[0], *E[1], "CENTRE")
    ang = math.degrees(math.atan2(a[1], a[0]))
    for e, s in zip(E, (1, -1)):
        q = (e[0], e[1] + s * 5) if vert else (e[0] + s * 5, e[1]); sh.line(*e, *q, "CUT")
        t = (e[0] + a[0] * 7.5, e[1] + a[1] * 7.5); sh.line(*e, *t, "THIN"); sh.arrow(*t, ang, 4.0)
        lx, ly = t[0] + a[0] * 2.4, t[1] + a[1] * 3.2 - 1.75
        sh.text(lx, ly, sec.name, 3.5, "c", bold=True)


def cg_mark(sh, x, y, r=3.0):
    for a in (0, 180):
        t = np.radians(np.linspace(a, a + 90, 12)); sh.poly([(x, y), *zip(x + r * np.cos(t), y + r * np.sin(t))], "TEXT", closed=True, fill=(0, 0, 0), stroke=False)
    for a in (90, 270):
        t = np.radians(np.linspace(a, a + 90, 12)); sh.poly([(x, y), *zip(x + r * np.cos(t), y + r * np.sin(t))], "TEXT", closed=True, fill=(1, 1, 1), stroke=False)
    sh.circle(x, y, r, "MEDIUM"); sh.line(x - r - 2, y, x + r + 2, y, "THIN"); sh.line(x, y - r - 2, x, y + r + 2, "THIN")


def overall(p):
    """Default dimensions: overall sizes."""
    f = lambda *d: p.far(*d)
    return [H("front", f((0, -1, 0), (0, 0, -1)), f((0, 1, 0), (0, 0, -1)), "bottom"), V("front", f((0, 0, -1), (0, -1, 0)), f((0, 0, 1), (0, -1, 0)), "left"),
            V("top", f((-1, 0, 0), (0, -1, 0)), f((1, 0, 0), (0, -1, 0)), "left")]


def overall_side(p):
    f = lambda *d: p.far(*d)
    return [H("front", f((-1, 0, 0), (0, 0, -1)), f((1, 0, 0), (0, 0, -1)), "bottom"), V("front", f((0, 0, -1), (-1, 0, 0)), f((0, 0, 1), (-1, 0, 0)), "left"),
            V("top", f((0, -1, 0), (-1, 0, 0)), f((0, 1, 0), (-1, 0, 0)), "left")]


# ------------------------------------------------------------------ the book of sheets
class Book:
    def __init__(self, info=None, prefix="FD7-"):
        self.info = {**INFO, **(info or {})}; self.sheets = []; self.prefix = prefix; self.times = []; self.quiet = False

    def add(self, sh, t0=None):
        self.sheets.append(sh)
        if not sh.meta["number"]:
            sh.meta["number"] = f"{self.prefix}{len(self.sheets):03d}"
        self.times.append(time.time() - t0 if t0 else 0.0); return sh

    # -------------------------------------------------------------- 1 general arrangement
    def ga_sheet(self, items, title="General arrangement", scale=1 / 2.5, iso_dir=(1, 0.95, 0.75), motors=("FL", "FR", "RL", "RR"), notes=(), cg=None, mass=None, number=None):
        t0 = time.time(); S = [s for it in items for s in it["shapes"]]; M, cgc = centroid(items); M = mass or M; cg = np.array(cg if cg is not None else cgc)
        sh = Sheet(title, number, sname(scale), "see parts list", f"{M:.0f} g", kind="ga"); sh.dxf = True
        fv, tv, rv = [View(k, S, *SETS["nose"][k], title=WORDS["nose"][k]) for k in ("front", "top", "right")]
        # propeller discs: hub axis and tip radius measured on the propellers
        props = [s for it in items if "ropeller" in it["name"] for s in it["shapes"] if s.BoundingBox().xlen > 60]; hubs = []
        allm = [s for it in items if it["name"].startswith("Motor") for s in it["shapes"]]
        for p in props:
            b = p.BoundingBox(); c0 = np.array(((b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2))
            ax = [axis_of(m) for m in allm if m.BoundingBox().zmax > 40]; c = min(ax, key=lambda q: np.hypot(*(q - c0)))
            v = np.array([q.toTuple() for e in p.Edges() for q in e.positions(np.linspace(0, 1, 80))]); hubs.append((c, np.hypot(*(v[:, :2] - c).T).max(), p.distance(cq.Face.makePlane(400, 400, Vector(*c, -50), Vector(0, 0, 1))) - 50, v[:, 2].max()))
        R = max(h[1] for h in hubs); C = [h[0] for h in hubs]; disc = lambda c, dx, dy, z: (c[0] + dx * R, c[1] + dy * R, z)
        for v in (fv, tv, rv):                                       # the discs belong to the views' boxes
            q = np.array([v.Q((c[0] + R * math.cos(a), c[1] + R * math.sin(a), hubs[0][2])) for c in C for a in np.radians(range(0, 360, 5))]); v.bb = (min(v.bb[0], q[:, 0].min()), min(v.bb[1], q[:, 1].min()), max(v.bb[2], q[:, 0].max()), max(v.bb[3], q[:, 1].max()))
        x0 = FX0 + 29; yb = TBY + 13; fv.place(x0, yb, scale); tv.place(x0, yb + fv.h * scale + 20, scale); rv.place(fv.box()[2] + 24, yb, scale)
        for v in (fv, tv, rv):
            sil = v.silhouette(); v.draw(sh, "VISIBLE_ASSY", smooth=False)
            for g in sil:
                sh.poly([(v.ox + x * v.s, v.oy + y * v.s) for x, y in g], "OUTLINE", closed=True)
        for c in C:
            q = tv.P((*c, 0)); sh.circle(*q, R * scale, "PHANTOM"); cross(sh, *q, 5)
            for v in (fv, rv):
                a = v.P((*c, hubs[0][2])); b = v.P((*c, hubs[0][3])); sh.line(a[0], a[1] - 9, b[0], b[1] + 5, "CENTRE")
        x = tv.P((0, 0, 0))[0]; b = tv.box(); sh.line(x, b[1] - 3, x, b[3] + 3, "CENTRE")
        fl, fr = max((c for c in C if c[0] > np.mean([k[0] for k in C])), key=lambda c: c[1]), min((c for c in C if c[0] > np.mean([k[0] for k in C])), key=lambda c: c[1])
        rl, rr = max((c for c in C if c[0] < np.mean([k[0] for k in C])), key=lambda c: c[1]), min((c for c in C if c[0] < np.mean([k[0] for k in C])), key=lambda c: c[1])
        a, b = tv.P((*fl, 0)), tv.P((*rr, 0)); sh.line(*a, *b, "PHANTOM"); a, b = tv.P((*fr, 0)), tv.P((*rl, 0)); sh.line(*a, *b, "PHANTOM")
        V_ = verts(S); lo, hi = V_[V_[:, 2].argmin()], V_[V_[:, 2].argmax()]
        zp = max(hubs[0][3], 0)
        frame = [s for it in items if "plate" in it["name"].lower() or "Arm" in it["name"] or "Rear mount" in it["name"] for s in it["shapes"]]; F = verts(frame)
        bot = min((s for s in frame if s.BoundingBox().xlen > 90 and np.abs(verts([s])[:, 1]).min() < 12 and abs(cq.Shape.centerOfMass(s).y) < 1), key=lambda s: s.BoundingBox().zmin); bp = verts([bot]); bz = bp[:, 2].min(); bp = bp[bp[:, 2] < bz + 0.01]
        dims = [H("front", (*rr, 0), (*rl, 0), "bottom", pre="REAR MOTORS "), H("front", (*fr, 0), (*fl, 0), "bottom", pre="FRONT MOTORS "), H("front", disc(fr, 0, -1, hubs[0][2]), disc(fl, 0, 1, hubs[0][2]), "bottom"),
                V("front", lo, hi, "left"), V("front", lo, (*fr, hubs[0][2]), "left"),
                V("top", (*rl, 0), (*fl, 0), "left"), V("top", disc(rl, -1, 0, 0), disc(fl, 1, 0, 0), "left"),
                V("top", F[F[:, 0].argmin()], F[F[:, 0].argmax()], "left"),
                V("right", lo, bp[bp[:, 0].argmax()], "left")]
        g0 = fv.P((0, 0, lo[2]))[1]
        for v in (fv, rv):
            b = v.box(); sh.line(b[0] - 2, g0, b[2] + 2, g0, "THIN"); 
            for i in range(int((b[2] - b[0]) / 6)):
                sh.line(b[0] + 6 * i + 2, g0, b[0] + 6 * i, g0 - 2, "HATCH")
        for v in (fv, tv, rv):
            layout(sh, v, [d for d in dims if d["view"] == v.name], {"bottom": 3.0})
            q = v.P(cg); cg_mark(sh, *q, 2.4)
        wb = math.hypot(*(np.array(fl) - rr))
        leader(sh, tv.P((fl[0] * .72 + rr[0] * .28, fl[1] * .72 + rr[1] * .28, 0)), f"WHEELBASE {num(wb)}", tv.box())
        leader(sh, tv.P((*rl, 0)), f"4x PROPELLER DISC Ø{num(2 * R)}", tv.box(), r=R * scale, angs=(-10, -20, -30, -40, -50, 10, 20))
        leader(sh, rv.P(cg), "CENTRE OF GRAVITY", rv.box(), r=2.4, angs=range(20, 165, 10))
        for v in (fv, rv):
            vtitle(sh, v, dy=3 + (T0 + TS * 2 if v is fv else 0))
        b = tv.box(); sh.text((b[0] + b[2]) / 2, b[1] - 7, "TOP VIEW (nose down)", 2.5, "c", bold=True)
        # right-hand column: isometric and table
        for q in (fv, tv, rv):
            sh.reserve(*q.box())
        X0 = tv.box()[2] + 7; iso = View("iso", S, iso_dir, np.cross((0, 0, 1), iso_dir)); isc = next(s for s in SCALES if iso.w * s < FX1 - X0 - 4 and iso.h * s < 82)
        iso.place((X0 + FX1 - iso.w * isc) / 2, FY1 - 5 - iso.h * isc, isc); iso.draw(sh, "VISIBLE_ASSY", smooth=False, w=0.13)
        sil = iso.silhouette()
        for g in sil:
            sh.poly([(iso.ox + x * isc, iso.oy + y * isc) for x, y in g], "OUTLINE", closed=True, w=0.3)
        vtitle(sh, iso, "PICTORIAL VIEW", scale=sname(isc), dy=-1)
        cm = (np.array(fl) + fr + rl + rr) / 4
        rows = [["Wheelbase, motor to motor, diagonal", f"{wb:.1f} mm"], ["Propeller diameter, measured at the tip", f"{2 * R:.1f} mm"],
                ["Width over the propeller discs", f"{fl[1] - fr[1] + 2 * R:.1f} mm"], ["Length over the propeller discs", f"{fl[0] - rl[0] + 2 * R:.1f} mm"],
                ["Height above the ground", f"{hi[2] - lo[2]:.1f} mm"], ["Bottom plate above the ground", f"{bz - lo[2]:.1f} mm"],
                ["Centre of gravity ahead of the motor centre", f"{cg[0] - cm[0]:.1f} mm"], ["Centre of gravity left (+) of the centre plane", f"{round(cg[1], 1) + 0.0:.1f} mm"],
                ["Centre of gravity above the ground", f"{cg[2] - lo[2]:.1f} mm"], ["Mass, sum of the parts list", f"{M:.0f} g"]]
        cols = [("Principal data", "l", None), ("Value", "r", 24)]; w, h = sh.table_dims(cols, rows); sh.table(max(X0, (X0 + FX1 - w) / 2), iso.box()[1] - 16, cols, rows)
        if notes:
            y = FY0 + 4 + 4.2 * sum(len(wrap(q, TBX - FX0 - 12, 2.5)) for q in notes)
            for k, n in enumerate(notes):
                y = sh.para(FX0 + 5, y, f"{k + 1}. {n}", TBX - FX0 - 12)
        return self.add(sh, t0)

    # -------------------------------------------------------------- 2 exploded view
    def exploded_sheet(self, items, title="Exploded view and parts list", dir=(1, 0.95, 0.62), number=None, scales=SCALES + (1 / 3, 1 / 4), notes=()):
        t0 = time.time(); M = sum(i["mass"] for i in items)
        mv = [[s.moved(cq.Location(Vector(*it["offset"]))) for s in it["shapes"]] for it in items]
        cols = [("Item", "c", 10), ("Qty", "c", 9), ("Name", "l", 58), ("Material / source", "l", 57), ("Mass g", "r", 16)]
        rows = [[str(n + 1), str(i["qty"]), i["name"], i["mat"], ("~" if i["est"] else "") + (f"{i['mass']:.1f}" if i["mass"] < 100 and i["mass"] % 1 else f"{i['mass']:.0f}")] for n, i in enumerate(items)]
        rows.append(["", "", "Total", "", f"{M:.0f}"])
        v = View("exploded", [s for q in mv for s in q], dir, np.cross((0, 0, 1), dir)); hs = 2.5; w, h = 0, 0
        sh = Sheet(title, number, "", "see parts list", f"{M:.0f} g", kind="exploded"); sh.dxf = True
        w, h = sh.table_dims(cols, rows, hs); xt = FX1 - 3 - w; RW, RH = xt - FX0 - 10, FY1 - FY0 - 18
        sc = max([s for s in scales if v.w * s < RW - 8 and v.h * s < RH], default=scales[-1]); sh.meta["scale"] = sname(sc)
        v.place(FX0 + 4 + (RW - v.w * sc) / 2, FY0 + 6 + (RH - v.h * sc) / 2 + 3, sc); v.draw(sh, "VISIBLE_ASSY", smooth=False); sh.blocks.clear()
        I, px = idbuffer(v, mv, 0.6)
        sh.table(xt, FY1 - 4, cols, rows, hs); sh.reserve(xt, FY1 - 4 - h, FX1, FY1)
        sh.para(xt, FY1 - 10 - h, "~ = estimate. Other masses are makers' figures from the project's mass table; printed parts are measured from the solid (ASA, 1.07 g/cm³, filled solid).", w)
        for k, n in enumerate(notes):
            sh.para(xt, FY1 - 20 - h - 9 * k, n, w)
        for it in items:                                              # assembly paths, only over empty paper
            for p, q in (it["trail"] or []):
                a, b = v.P(p), v.P(q); L = np.hypot(*(b - a)); T = np.linspace(0, 1, max(2, int(L / 0.4))); run_ = []
                for t in list(T) + [None]:
                    ok = False
                    if t is not None:
                        c = a + (b - a) * t; ix = int(((c[0] - v.ox) / v.s - v.bb[0]) / 0.6 + 4); iy = int(((c[1] - v.oy) / v.s - v.bb[1]) / 0.6 + 4); ok = not (0 <= iy < I.shape[0] and 0 <= ix < I.shape[1]) or I[iy, ix] < 0
                    if ok:
                        run_.append(c)
                    elif len(run_) > 5:
                        sh.line(*run_[0], *run_[-1], "CENTRE"); run_ = []
                    else:
                        run_ = []
        from scipy.ndimage import distance_transform_edt, label
        tips = []; cen = np.array(v.box()).reshape(2, 2).mean(0)
        for n in range(len(items)):
            m = np.pad(I == n, 1)
            if not m.any():
                sh.log.append(f"item {n + 1} is hidden"); continue
            D = distance_transform_edt(m); lab, k = label(m); best = None
            for j in range(1, k + 1):                                 # the outermost piece that is big enough to point at
                dj = np.where(lab == j, D, 0); iy, ix = np.unravel_index(dj.argmax(), D.shape)
                if dj.max() >= min(D.max(), 3.5) * 0.8:
                    p = np.array(px(ix - 1, iy - 1)); s = abs(p[0] - cen[0]) + 0.3 * abs(p[1] - cen[1]) + min(dj.max(), 12)
                    if best is None or s > best[0]:
                        best = (s, p)
            tips.append((n, best[1]))
        reg = (FX0 + 2, FY0 + 2, xt - 2, FY1 - 2)
        for n, p in sorted(tips, key=lambda t: -np.hypot(*(t[1] - cen))):
            pr = math.degrees(math.atan2(p[1] - cen[1], p[0] - cen[0])); leader(sh, p, str(n + 1), None, h=3.0, dot=True, circle=True, region=reg, prefer=pr, lens=(9, 12, 15, 18, 22, 26, 31, 37, 44, 52))
        return self.add(sh, t0)

    # -------------------------------------------------------------- 3 part sheet
    def part_sheet(self, name, shape, base=None, views=("front", "top", "right"), hidden=(), sections=(), cut_in=None, dims=None, notes=(), print_shape=None, print_note="",
                   material="ASA, printed", rho=ASA, mass=None, qty=1, hole_table=True, iso=(1, 0.9, 0.7), scale=None, number=None, title=None, scales=SCALES, sec_dir=None, titles={}):
        """shape in drone axes. sections = [(axis, position), ...] cut and seen from +axis. cut_in = view that carries the cutting line."""
        if base is None:                                              # no choice made: the set of views that allows the larger scale (dims given: "nose", as they name the views)
            base = "nose"
            if dims is None:
                kw = {k: v for k, v in locals().items() if k not in ("self", "base", "name", "shape")}; got = []
                for b in ("nose", "side"):
                    bk = Book(self.info); bk.quiet = True; bk.part_sheet(name, shape, base=b, **kw); got.append(bk.sheets[0].sc)
                base = "side" if got[1] > got[0] else "nose"
        t0 = time.time(); s = shp(shape); p = Pick(s); sym = symmetric_y(s); g = mass if mass is not None else s.Volume() / 1000 * rho
        VS = {k: View(k, s, *SETS[base][k], title=titles.get(k, WORDS[base][k]), hidden=k in hidden) for k in views}
        SEC = []
        for i, (ax, at, *rest) in enumerate(sections):
            d = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[ax]; r = next(q[1] for q in SETS[base].values() if q[0] == d) if any(q[0] == d for q in SETS[base].values()) else (-1, 0, 0)
            SEC.append(section(s, ax, at, (d, r), "ABCDEFG"[i]))
            c = (cut_in[i] if isinstance(cut_in, (list, tuple)) else cut_in) or next(k for k in views if abs(VS[k].d["xyz".index(ax)]) < 0.01); SEC[-1].host = c
        ds = (dims(p) if callable(dims) else dims) if dims is not None else (overall if base == "nose" else overall_side)(p)
        bad = [d["view"] for d in ds if d["view"] not in VS and d["view"] not in [q.name for q in SEC]]
        if bad:
            raise ValueError(f"dimension in a view that is not on the sheet: {bad}")
        of = lambda k: [d for d in ds if d["view"] == k]
        pads = {k: {} for k in [*VS, *[q.name for q in SEC]]}
        for q in SEC:
            vert = abs(VS[q.host].r["xyz".index(q.cut[0])]) > 0.999
            for sd in (("top", "bottom") if vert else ("left", "right")):
                pads[q.host][sd] = 4.0
        I = View("iso", s, iso, np.cross((0, 0, 1), iso))
        PR = None
        if print_shape is not None:
            b = shp(print_shape).BoundingBox(); PR = View("print", print_shape, (0.8, -1, 0.7), np.cross((0, 0, 1), (0.8, -1, 0.7)), title="AS PRINTED, ON THE BED")
        hs = p.holes if hole_table else []
        rows = [[h.label, *[num(c, 2) for c in h.pos], h.text(), h.steps() or "-"] for h in hs]; plain = all(r[-1] == "-" for r in rows)
        hcols = [("Hole", "c", None), ("x", "r", None), ("y", "r", None), ("z", "r", None), ("Size", "l", None), ("Recess", "l", 34)]
        if plain:
            rows, hcols = [r[:-1] for r in rows], hcols[:-1]
        nt = list(notes); 
        for sc in ([scale] if scale else scales):
            for loose in ((34, 18), (22, 12), (12, 6), (3, 0), (0, 0)):
                sh = Sheet(title or name, number, sname(sc), material, f"{g:.1f} g solid" + (" each" if qty > 1 else ""), kind="part")
                if self._place(sh, sc, VS, SEC, of, pads, I, PR, rows, hcols, nt, print_note, loose, scales):
                    break
                if loose == (0, 0) and sc <= 2 and not scale and not self.quiet:
                    print(f"{name}: {sname(sc)} refused ({self.why})")
            else:
                continue
            break
        else:
            raise RuntimeError(f"{name}: does not fit on A3 at any scale; drop a view or notes")
        sh.sc = sc
        if qty > 1:
            sh.meta["title"] += f" ({qty} off)"
        for v in [*VS.values(), *SEC]:
            v.draw(sh); centrelines(sh, v, hs, sym)
        for q in SEC:
            cutmark(sh, VS[q.host], q)
        I.draw(sh, w=0.35); 
        for v in [*VS.values(), *SEC]:                                # titles before leaders, so that leaders keep clear
            m = DD.margin(v, of(v.name), v.s, "bottom", pads[v.name]); vtitle(sh, v, dy=max(0, m - 3.5) if m > 5.1 or pads[v.name].get("bottom") else 0, scale=sname(v.s) if v in SEC and v.s != sc else None)
        vtitle(sh, I, "PICTORIAL VIEW", scale=sname(I.s) if I.s != sc else None)
        for v in [*VS.values(), *SEC]:
            layout(sh, v, of(v.name), pads[v.name])
        lab = [k for k in VS if True]
        for h in hs:                                                  # labels at the holes, in the first view that looks along the axis
            for k in VS:
                if abs(np.array(h.axis) @ VS[k].d) > 0.999 and not any(d["k"] == "hole" and h in d["h"] for d in ds):
                    leader(sh, VS[k].P(h.pos), h.label, VS[k].box(), r=max(h.d, h.slot if 0 else h.d) / 2 * VS[k].s, h=2.5, lens=(4, 6, 8, 11, 15, 20)); break
        return self.add(sh, t0)

    def _place(self, sh, sc, VS, SEC, of, pads, I, PR, rows, hcols, notes, print_note, loose, scales):
        mg = {k: {s: DD.margin(v, of(k), sc, s, pads[k]) for s in ("left", "right", "top", "bottom")} for k, v in VS.items()}
        gx, gy = loose
        for k in mg:
            t = max(0.0, (tw(VS[k].title, 2.5, True) - VS[k].w * sc) / 2 + 1.5); mg[k]["bottom"] += 6.5; mg[k]["left"] = max(mg[k]["left"], t); mg[k]["right"] = max(mg[k]["right"], t)
        cols = {"left": 0, "front": 1, "top": 1, "bottom": 1, "right": 2, "rear": 3}; rws = {"bottom": 0, "front": 1, "left": 1, "right": 1, "rear": 1, "top": 2}
        size = lambda k, a: (VS[k].w if a == 0 else VS[k].h) * sc
        CX = {}; x = FX0 + 2.5 + gx / 3
        for c in range(4):
            q = [k for k in VS if cols[k] == c]
            if q:
                L = max(mg[k]["left"] for k in q); CX[c] = x + L; x += L + max(size(k, 0) for k in q) + max(mg[k]["right"] for k in q) + 2.5 + gx
        RY = {}; y = FY0 + 1.5 + gy / 3
        need = any(CX[cols[k]] + size(k, 0) + mg[k]["right"] > TBX - 3 for k in VS)
        for r in range(3):
            q = [k for k in VS if rws[k] == r]
            if q:
                L = max(mg[k]["bottom"] for k in q); base = y + L
                if need and r == min(rws[k] for k in VS):
                    base = max([base] + [TBY + 3 + mg[k]["bottom"] for k in q if CX[cols[k]] + size(k, 0) + mg[k]["right"] > TBX - 3])
                RY[r] = base; y = base + max(size(k, 1) for k in q) + max(mg[k]["top"] for k in q) + 1 + gy
        x -= gx; y -= gy
        if x > FX1 or y > FY1 - 1:
            self.why = f"views need x {x:.1f} of {FX1:.0f}, y {y:.1f} of {FY1 - 1:.0f}"; return False
        for k, v in VS.items():
            v.place(CX[cols[k]], RY[rws[k]], sc); b = v.box(); m = mg[k]; e = min(gx, 3)
            sh.reserve(b[0] - m["left"] - e, b[1] - m["bottom"], b[2] + m["right"] + e, b[3] + m["top"])
        small = [z for z in scales if z <= sc]; base = list(sh.blocks); C3 = [(p, q, t) for t in ("tr", "tl") for p in ("br", "tr", "bl") for q in ("bl", "br", "tl")]
        for a in range(min(2, len(small))):                            # sections as large as the views if that leaves room for the rest
            for b in range(len(small[:3])):
                for cor in C3:
                    sh.blocks = list(base); r = self._pack(sh, sc, SEC, of, pads, I, PR, rows, hcols, notes, small[a], small[b], [z for z in scales if z <= min(1, small[b])][:3], cor)
                    if r:
                        r(); return True
        return False

    def _pack(self, sh, sc, SEC, of, pads, I, PR, rows, hcols, notes, sec_s, isc, prs, cor):
        """Finds places for sections, pictorial view, tables and notes; returns the function that draws the tables, or None."""
        todo = []; R = sh.reserve
        for q in SEC:
            s2 = sec_s; m = {s: DD.margin(q, of(q.name), s2, s, pads[q.name]) for s in ("left", "right", "top", "bottom")}; m["bottom"] += 10 if s2 != sc else 6.5
            w, h = q.w * s2 + m["left"] + m["right"], q.h * s2 + m["top"] + m["bottom"]; pos = sh.free(w, h, "br", 1)
            if not pos:
                self.why = "section"; return None
            q.place(pos[0] + m["left"], pos[1] + m["bottom"], s2); R(pos[0], pos[1], pos[0] + w, pos[1] + h)
        w, h = max(I.w * isc, 34) + 4, I.h * isc + 14; pos = sh.free(w, h, "tr", 1)
        if not pos or I.h * isc > 110:
            self.why = "pictorial view"; return None
        I.place(pos[0] + (w - I.w * isc) / 2, pos[1] + 13, isc); R(pos[0], pos[1], pos[0] + w, pos[1] + h)
        if rows:
            w, h = sh.table_dims(hcols, rows, title="x"); w = max(w, tw(HT, 2.75, True)); pos = sh.free(w, h + 2, cor[2], 3)
            if not pos:
                self.why = "hole table"; return None
            todo.append(lambda pos=pos, h=h: sh.table(pos[0], pos[1] + h + 1, hcols, rows, title=HT)); R(pos[0], pos[1], pos[0] + w, pos[1] + h + 2)
        if PR is not None:
            for s2 in prs:
                q = np.array([PR.Q(p) for p in self._corners(PR, s2)]) * s2; e = [min(q[:, 0].min(), PR.bb[0] * s2), min(q[:, 1].min(), PR.bb[1] * s2), max(q[:, 0].max(), PR.bb[2] * s2), max(q[:, 1].max(), PR.bb[3] * s2)]
                w, h = max(e[2] - e[0] + 3, tw(PR.title, 2.5, True) + 2), e[3] - e[1] + 16; pos = PR.h * s2 < 60 and sh.free(w, h, cor[0], 2)
                if pos:
                    break
            else:
                self.why = "print view"; return None
            PR.place(pos[0] + (w - e[2] + e[0]) / 2 + PR.bb[0] * s2 - e[0], pos[1] + 14 + PR.bb[1] * s2 - e[1], s2); R(pos[0], pos[1], pos[0] + w, pos[1] + h); todo.append(lambda: self._bed(sh, PR))
        if notes:
            for wd in (96, 80, 120, 68, 150, 56):
                L = [wrap(f"{i + 1}. {n}", wd - 4, 2.5) for i, n in enumerate(notes)]; h = sum(len(q) for q in L) * 4.2 + 7
                pos = sh.free(wd, h, cor[1], 2)
                if pos:
                    break
            else:
                self.why = "notes"; return None
            R(pos[0], pos[1], pos[0] + wd, pos[1] + h)

            def draw():
                y = pos[1] + h - 4; sh.text(pos[0], y, "NOTES", 2.75, bold=True); y -= 4.8
                for q in L:
                    for i, ln in enumerate(q):
                        sh.text(pos[0] + (0 if i == 0 else 3.6), y, ln, 2.5); y -= 4.2
            todo.append(draw)
        return lambda: [f() for f in todo]

    @staticmethod
    def _corners(PR, s2):
        b = PR.shapes[0].BoundingBox(); e = 3 / s2; return [(x, y, b.zmin) for x, y in ((b.xmin - e, b.ymin - e), (b.xmax + e, b.ymin - e), (b.xmax + e, b.ymax + e), (b.xmin - e, b.ymax + e))]

    def _bed(self, sh, PR):
        """The part as it lies on the printer's bed, with the bed's outline behind it."""
        s2 = PR.s; q = [PR.P(p) for p in self._corners(PR, s2)]; low = PR.box()[1] - min(p[1] for p in q)
        out = unary_union([Polygon([(PR.ox + x * s2, PR.oy + y * s2) for x, y in g]).buffer(0) for g in PR.silhouette()])
        g = LineString([*q, q[0]]).difference(out.buffer(0.3))
        for ln in (g.geoms if hasattr(g, "geoms") else [g]):
            sh.poly(list(ln.coords), "THIN")
        PR.draw(sh, w=0.3); vtitle(sh, PR, scale=sname(s2), dy=max(0, low) - 1)

    # -------------------------------------------------------------- 4 and 5
    def wiring_sheet(self, *a, **k):
        import dwg_schem; t0 = time.time(); return self.add(dwg_schem.wiring_sheet(*a, **k), t0)

    def pin_sheet(self, *a, **k):
        import dwg_schem; t0 = time.time(); return self.add(dwg_schem.pin_sheet(*a, **k), t0)

    def route_sheet(self, *a, **k):
        import dwg_schem; t0 = time.time(); return self.add(dwg_schem.route_sheet(*a, **k), t0)

    # -------------------------------------------------------------- output
    def save(self, pdf, dxf_dir=None):
        from reportlab.pdfgen import canvas
        c = canvas.Canvas(pdf, pagesize=(W * K, H_ * K)); c.setTitle(self.info["project"] + " drawings"); c.setAuthor(self.info["by"]); self.pdf = pdf
        if dxf_dir:
            os.makedirs(dxf_dir, exist_ok=True)
        ok = True
        for i, sh in enumerate(self.sheets):
            sh.frame(i + 1, len(self.sheets), self.info); sh.to_pdf(c); f = sh.check() + sh.log; ok &= not f
            print(f"sheet {i + 1} {sh.meta['number']} {sh.meta['title']}: scale {sh.meta['scale'] or '-'}, {self.times[i]:.1f} s,", "clean" if not f else f"{len(f)} findings"); [print("    ", q) for q in f[:25]]
            if dxf_dir and sh.dxf:
                sh.to_dxf(os.path.join(dxf_dir, f"{sh.meta['number']} {sh.meta['title']}.dxf".replace("/", "-")))
        c.save(); return ok

    def png(self, folder, dpi=150):
        import pypdfium2 as pdfium
        os.makedirs(folder, exist_ok=True); d = pdfium.PdfDocument(self.pdf)
        for i in range(len(d)):
            d[i].render(scale=dpi / 72).to_pil().save(os.path.join(folder, f"sheet{i + 1}.png"))


HT = "HOLES (positions in drone axes, mm)"
H_ = 297.0


def axis_of(s):
    """x, y of the main vertical cylinder axis of a turned part."""
    best = max((f for f in s.Faces() if f.geomType() == "CYLINDER" and abs(surf(f).Cylinder().Axis().Direction().Z()) > 0.99), key=lambda f: f.Area())
    p = surf(best).Cylinder().Axis().Location(); return np.array((p.X(), p.Y()))


# ------------------------------------------------------------------ proof on what exists
def e1_dims(p):
    A = [h for h in p.holes if h.label.startswith("A")]
    f = p.far; zmin = (0, 0, -1)
    lo = p.pt(-119.9, -23, 34)
    return [
        H("front", A[0].pos, A[1].pos, "bottom"), H("front", f((0, -1, 0), zmin), f((0, 1, 0), zmin), "bottom"),
        H("front", p.pt(-120.3, -12, 100.5), p.pt(-120.3, 12, 100.5), "top"), H("top", p.pt(-142, -10.3, 100.5), p.pt(-142, 10.3, 100.5), "top"),
        V("front", f(zmin, (0, -1, 0)), f((0, 0, 1), (0, -1, 0)), "left"), V("A", f(zmin, (1, 0, 0)), p.pt(-120.3, 10.3, 97.5), "left"), V("right", p.pt(-110.3, 23, 34), p.pt(-128.48, 12, 80.03), "left"), V("right", p.pt(-128.48, 12, 80.03), p.pt(-120.3, 12, 94), "left"),
        H("A", p.pt(-110.3, 12, 34), A[-1].pos, "bottom"),
        V("A", f(zmin, (1, 0, 0)), p.pt(-110.3, 12, 37.0), "left"), V("A", f(zmin, (1, 0, 0)), p.pt(-110.3, 16.3, 41), "left"),
        H("right", p.pt(-110.3, 23, 34), p.pt(-119.9, 23, 34), "bottom"),
        H("right", p.pt(-120.3, 12, 100.5), p.pt(-145.45, 12, 100.5), "top"), H("right", p.pt(-119.9, 23, 34), p.pt(-145.45, 12, 100.5), "bottom"),
        ANG("right", p.pt(-119.9, 23, 34), p.pt(-145.45, 12, 100.5), "v", r=26),
        V("top", p.pt(-120.3, -10.3, 97.5), p.pt(-142.0, -10.3, 97.5), "left"),
        HOLE("top", A), RAD("front", p.fillet((-126.9, 4.9, 75)), 2), RAD("front", p.fillet((-129, -6.6, 80.9)), 4),
    ]


def proof(out="/home/user/w/drawings/out", which=(1, 2, 3, 4, 5)):
    import kit
    t = time.time(); B = kit.load(skip=()); its = kept_items(B); bk = Book(); print(f"load {time.time() - t:.1f} s, {len(B)} solids")
    if 1 in which:
        bk.ga_sheet(its, notes=GA_NOTES)
    if 2 in which:
        bk.exploded_sheet(its)
    if 3 in which:
        e1_sheet(bk, its)
    if 4 in which:
        import dwg_schem as DS; bk.wiring_sheet(**DS.placeholder_wiring())
    if 5 in which:
        import dwg_schem as DS; bk.route_sheet(its, DS.placeholder_lanes())
    os.makedirs(out, exist_ok=True); bk.save(out + "/proof.pdf", out + "/dxf"); bk.png(out, 200); return bk


GA_NOTES = ["Kept hardware and GPS holder E1 only. Nose, rear bay, covers, clips, hat, camera, radar, receiver, converter and wiring are not shown and not in the mass.",
            "Dash-dot-dot circles: the area swept by the propellers. Overall sizes are taken over these circles."]


def e1_sheet(bk, items=None, number=None):
    """Drawing of the GPS holder E1 (also the worked example of a part sheet)."""
    import base, gps_twin as GT
    s = GT.build(GT.VARIANTS["E1"]).val(); pr = GT.to_print(s, GT.VARIANTS["E1"])
    return bk.part_sheet("GPS holder E1", s, sections=[("y", 13.0)], dims=e1_dims, print_shape=pr, number=number, notes=[
        "Print lying on the leaning back face, no supports, 0.4 mm nozzle, 0.2 mm layers.",
        "The two foot slots take rear screws 24 to 28 mm apart. Fix with the two M3 rear top-plate screws, a washer under each head.",
        "The 0.6 mm deep arrow on the left rim points to the nose. The open side of the rim faces the nose.",
        "Remove burrs from the foot slots and the seat of the GPS module."])


if __name__ == "__main__":
    a = [int(x) for x in sys.argv[1:]]
    proof(which=a or (1, 2, 3, 4, 5))
