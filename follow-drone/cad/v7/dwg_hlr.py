"""Solid side of the drawing generator: exact hidden-line projection with OpenCascade, sections with cut faces, hole finder, and picks
(points and faces taken from the solid, so that every dimension is measured). Used through drawings.py."""
import math, os
from dataclasses import dataclass, field
import numpy as np
import cadquery as cq
import shapely
from cadquery import Vector
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir
from OCP.BRepLib import BRepLib
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.GCPnts import GCPnts_TangentialDeflection
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopoDS import TopoDS
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.TopAbs import TopAbs_IN
from shapely.geometry import LineString, MultiLineString, Polygon
from shapely.ops import linemerge, unary_union

ISO_DIR = (1, 1, 1)
# name: (direction towards the viewer, paper right). "nose" set: front view = seen from the nose. "side" set: front view = seen from
# the drone's right side, nose to the right. Both are third-angle sets: top view above, right-hand view to the right.
SETS = {
    "nose": {"front": ((1, 0, 0), (0, 1, 0)), "top": ((0, 0, 1), (0, 1, 0)), "right": ((0, 1, 0), (-1, 0, 0)), "left": ((0, -1, 0), (1, 0, 0)),
             "bottom": ((0, 0, -1), (0, 1, 0)), "rear": ((-1, 0, 0), (0, -1, 0))},
    "side": {"front": ((0, -1, 0), (1, 0, 0)), "top": ((0, 0, 1), (1, 0, 0)), "right": ((1, 0, 0), (0, 1, 0)), "left": ((-1, 0, 0), (0, -1, 0)),
             "bottom": ((0, 0, -1), (1, 0, 0)), "rear": ((0, 1, 0), (-1, 0, 0))},
}
WORDS = {"nose": {"front": "FRONT VIEW (from the nose)", "top": "TOP VIEW", "right": "LEFT SIDE OF DRONE", "left": "RIGHT SIDE OF DRONE", "bottom": "VIEW FROM BELOW", "rear": "REAR VIEW"},
         "side": {"front": "RIGHT SIDE OF DRONE", "top": "TOP VIEW", "right": "FRONT VIEW (from the nose)", "left": "VIEW FROM THE TAIL", "bottom": "VIEW FROM BELOW", "rear": "LEFT SIDE OF DRONE"}}


def surf(f):
    """The face's surface (also when it is stored trimmed): .Cylinder(), .Cone() ..."""
    return BRepAdaptor_Surface(f.wrapped)


def shp(s):
    return s.val() if isinstance(s, cq.Workplane) else s


def verts(shapes):
    return np.array([v.toTuple() for s in shapes for v in s.Vertices()])


_MESH = {}
_RAS = None


def idbuffer(view, items, px=0.25):
    """Which of the items (lists of shapes) is seen at each point of a view: (id image, pixel -> paper). For balloons, and for the outlines of twisted blades."""
    global _RAS
    if _RAS is None:
        from numba import njit

        @njit(cache=False)
        def ras(T, D, ids, Z, I):
            for k in range(len(T)):
                a, b, c = T[k]
                x0 = max(int(min(a[0], b[0], c[0])), 0); x1 = min(int(max(a[0], b[0], c[0])) + 1, Z.shape[1] - 1)
                y0 = max(int(min(a[1], b[1], c[1])), 0); y1 = min(int(max(a[1], b[1], c[1])) + 1, Z.shape[0] - 1)
                q = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
                if abs(q) < 1e-9:
                    continue
                for y in range(y0, y1 + 1):
                    for x in range(x0, x1 + 1):
                        u = ((b[0] - x) * (c[1] - y) - (c[0] - x) * (b[1] - y)) / q; v = ((c[0] - x) * (a[1] - y) - (a[0] - x) * (c[1] - y)) / q; w = 1 - u - v
                        if u >= -1e-6 and v >= -1e-6 and w >= -1e-6:
                            z = u * D[k, 0] + v * D[k, 1] + w * D[k, 2]
                            if z > Z[y, x]:
                                Z[y, x] = z; I[y, x] = ids[k]
        _RAS = ras
    T, D, ids = [], [], []
    for n, ss in enumerate(items):
        for s in ss:
            a, t = mesh(s); q = np.c_[(a @ view.r - view.bb[0]) / px + 4, (a @ view.u - view.bb[1]) / px + 4]; T.append(q[t]); D.append((a @ view.d)[t]); ids.append(np.full(len(t), n))
    sh = (int(view.h / px) + 9, int(view.w / px) + 9); Z = np.full(sh, -1e9); I = np.full(sh, -1)
    _RAS(np.concatenate(T), np.concatenate(D), np.concatenate(ids), Z, I)
    return I, lambda ix, iy: (view.ox + ((ix - 4) * px + view.bb[0]) * view.s, view.oy + ((iy - 4) * px + view.bb[1]) * view.s)


def blade_outlines(view, vis):
    """Outlines of parts with free-form faces (propeller blades), which OpenCascade leaves out in many directions: where the part's own shadow edge is seen and no line is drawn yet."""
    import cv2
    idx = [i for i, s in enumerate(view.shapes) if any(f.geomType() == "BSPLINE" for f in s.Faces())]
    if not idx:
        return []
    px = 0.2; I, _ = idbuffer(view, [[s] for s in view.shapes], px); near = shapely.STRtree([ls(p).buffer(0.45) for p in vis]) if vis else None; out = []
    for i in idx:
        a, t = mesh(view.shapes[i]); q = np.c_[(a @ view.r - view.bb[0]) / px + 4, (a @ view.u - view.bb[1]) / px + 4]; im = np.zeros(I.shape, np.uint8)
        for tri in np.round(q[t] * 16).astype(np.int32):
            cv2.fillConvexPoly(im, tri, 1, cv2.LINE_8, 4)
        for c in cv2.findContours(im, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)[0]:
            c = c[:, 0, :]; c = np.r_[c, c[:1]]; seen = np.zeros(len(c), bool)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    seen |= I[np.clip(c[:, 1] + dy, 0, I.shape[0] - 1), np.clip(c[:, 0] + dx, 0, I.shape[1] - 1)] == i
            P = np.c_[(c[:, 0] - 4) * px + view.bb[0], (c[:, 1] - 4) * px + view.bb[1]]; k = 0
            while k < len(c):
                if not seen[k]:
                    k += 1; continue
                e = k
                while e + 1 < len(c) and seen[e + 1]:
                    e += 1
                if e - k > 8:
                    g = LineString(P[k:e + 1]).simplify(0.16)
                    cov = [near.geometries[j] for j in near.query(g)] if near is not None else []
                    g = g.difference(unary_union(cov)) if cov else g
                    out += [("poly", np.array(z.coords)) for z in (g.geoms if hasattr(g, "geoms") else [g]) if z.geom_type == "LineString" and z.length > 1.5]
                k = e + 1
    return out


def mesh(s, fine=False):
    """(vertices, triangles) of a shape as arrays, kept for the next view."""
    k = (hash(s), fine)
    if k not in _MESH:
        v, t = s.tessellate(0.02, 0.15) if fine else s.tessellate(0.12, 0.35)
        _MESH[k] = (np.array([(p.x, p.y, p.z) for p in v]), np.array(t), s)
    return _MESH[k][:2]


class View:
    """Projection of one or more solids. dir = towards the viewer, x = paper right. After place(), P(p3) gives paper mm."""
    def __init__(self, name, shapes, dir, x, title=None, hidden=False, faces=()):
        self.name, self.title, self.hidden = name, title, hidden
        self.shapes = [shp(s) for s in (shapes if isinstance(shapes, (list, tuple)) else [shapes])]
        d = np.array(dir, float); d /= np.linalg.norm(d); r = np.array(x, float); r -= d * r.dot(d); r /= np.linalg.norm(r)
        self.d, self.r, self.u = d, r, np.cross(d, r)
        self.faces = faces; self._e = None; self.s = 1.0; self.ox = self.oy = 0.0; self.marks = []
        self.bb = self._bbox()

    def _bbox(self):
        b = []
        for s in self.shapes:                                      # the box of the turned shape: exact for curved outlines too
            a, _ = mesh(s, len(self.shapes) == 1); m = np.c_[a @ self.r, a @ self.u]; b.append((*m.min(0), *m.max(0)))
        b = np.array(b); return (*b[:, :2].min(0), *b[:, 2:].max(0))

    @property
    def w(self): return self.bb[2] - self.bb[0]
    @property
    def h(self): return self.bb[3] - self.bb[1]

    def place(self, x0, y0, scale):
        """Lower-left corner of the view's box on the paper."""
        self.s = scale; self.ox = x0 - self.bb[0] * scale; self.oy = y0 - self.bb[1] * scale; return self

    def Q(self, p):
        p = np.asarray(p.toTuple() if isinstance(p, Vector) else p, float); return np.array((p @ self.r, p @ self.u))

    def P(self, p):
        q = self.Q(p); return np.array((self.ox + q[0] * self.s, self.oy + q[1] * self.s))

    def box(self):
        return (self.ox + self.bb[0] * self.s, self.oy + self.bb[1] * self.s, self.ox + self.bb[2] * self.s, self.oy + self.bb[3] * self.s)

    def edges(self):
        """{'V': [...], 'S': [...], 'H': [...]} of ('line', (x0,y0,x1,y1)) / ('arc', (cx,cy,r,a0,a1)) / ('poly', pts) in model mm."""
        if self._e is None:
            fine = 0.01 if len(self.shapes) == 1 else 0.05
            vis, sm, raw = guarded(self.shapes, self.d, self.r, fine, self.hidden)
            vis = dedupe(vis)
            if len(self.shapes) > 1:
                vis = vis + blade_outlines(self, vis)
            hid = []
            if self.hidden:
                cover = unary_union([ls(p) for p in vis + sm]).buffer(0.03, cap_style="flat")
                g = unary_union([ls(p) for p in dedupe(raw)]).difference(cover)
                g = linemerge(g) if g.geom_type == "MultiLineString" else g
                for q in (g.geoms if hasattr(g, "geoms") else [g]):
                    if q.geom_type == "LineString" and q.length > 0.15:
                        hid.append(as_prim(np.array(q.coords)))
            self._e = dict(V=vis, S=sm, H=hid)
        return self._e

    def silhouette(self, px=0.12):
        """Outer outline of everything together, [points] in model mm (holes through the whole drone are left out). From a fine raster of the solids'
        triangles, only used to thicken the outer edge that the exact projection has already drawn."""
        import cv2
        px = max(px, max(self.w, self.h) / 6000); im = np.zeros((int(self.h / px) + 9, int(self.w / px) + 9), np.uint8)
        for s in self.shapes:
            a, t = mesh(s, len(self.shapes) == 1); q = np.c_[(a @ self.r - self.bb[0]) / px + 4, (a @ self.u - self.bb[1]) / px + 4]
            for tri in np.round(q[t] * 16).astype(np.int32):
                cv2.fillConvexPoly(im, tri, 1, cv2.LINE_8, 4)
        cs, _ = cv2.findContours(im, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE); out = []
        for c in cs:
            if len(c) > 30:
                p = cv2.approxPolyDP(c, 0.9, True)[:, 0, :].astype(float); out.append(np.c_[(p[:, 0] - 4) * px + self.bb[0], (p[:, 1] - 4) * px + self.bb[1]])
        return out

    def draw(self, sh, layer="VISIBLE", hidden_layer="HIDDEN", smooth=True, rgb=None, w=None):
        T = lambda x, y: (self.ox + x * self.s, self.oy + y * self.s)
        e = self.edges()
        for key, ly in (("H", hidden_layer), ("S", "SMOOTH"), ("V", layer)):
            if key == "S" and not smooth:
                continue
            for k, a in e[key]:
                kw = dict(rgb=rgb, w=w)
                if k == "line":
                    sh.line(*T(*a[:2]), *T(*a[2:]), ly, **kw)
                elif k == "arc":
                    sh.arc(*T(*a[:2]), a[2] * self.s, a[3], a[4], ly, **kw)
                else:
                    sh.poly([T(*p) for p in a], ly, **kw)
        for poly in self.faces:                                     # cut faces: outline and 45 degree hatching
            for ring in [poly.exterior, *poly.interiors]:
                sh.poly([T(*p) for p in list(ring.coords)[:-1]], layer, closed=True)
            hatch(sh, Polygon([T(*p) for p in poly.exterior.coords], [[T(*p) for p in r.coords] for r in poly.interiors]))
        sh.reserve(*self.box())


def hatch(sh, poly, step=2.0):
    if not poly.is_valid:
        poly = poly.buffer(0)
    x0, y0, x1, y1 = poly.bounds; n = y1 - y0
    c = math.floor((y0 - x1) / (step * math.sqrt(2))) * step * math.sqrt(2)
    while c < y1 - x0:
        g = LineString([(x0 - 1, x0 - 1 + c), (x1 + 1, x1 + 1 + c)]).intersection(poly)
        for q in (g.geoms if hasattr(g, "geoms") else [g]):
            if q.geom_type == "LineString" and q.length > 0.2:
                (a, b), (d, e) = q.coords[0], q.coords[-1]; sh.line(a, b, d, e, "HATCH")
        c += step * math.sqrt(2)


def hlr(shapes, d, r, fine, hidden):
    a = HLRBRep_Algo()
    for s in shapes:
        a.Add(s.wrapped, 0)
    a.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*map(float, d)), gp_Dir(*map(float, r))))); a.Update(); a.Hide()
    h = HLRBRep_HLRToShape(a)
    return (prims(h.VCompound(), fine) + prims(h.OutLineVCompound(), fine), prims(h.Rg1LineVCompound(), fine),
            prims(h.HCompound(), fine) + prims(h.OutLineHCompound(), fine) if hidden else [])


CACHE = os.environ.get("DWG_CACHE", "/tmp/dwg_cache")


def guarded(shapes, d, r, fine, hidden):
    """As _guarded, but an assembly view whose solids have not changed is read back from CACHE."""
    if len(shapes) == 1:
        return _guarded(shapes, d, r, fine, hidden)
    import hashlib, pickle
    key = [[round(s.Volume(), 3), round(s.Area(), 3), *np.round(cq.Shape.centerOfMass(s).toTuple(), 3), len(s.Faces())] for s in shapes]
    f = os.path.join(CACHE, hashlib.sha1(repr((key, np.round(d, 6).tolist(), np.round(r, 6).tolist(), fine, hidden)).encode()).hexdigest() + ".pkl")
    if os.path.exists(f):
        return pickle.load(open(f, "rb"))
    res = _guarded(shapes, d, r, fine, hidden); os.makedirs(CACHE, exist_ok=True); pickle.dump(res, open(f, "wb")); return res


def _guarded(shapes, d, r, fine, hidden, limit=40):
    """Exact hidden-line removal. For an assembly it runs in a child process with a time limit: looking exactly along the axis of a curved
    surface (a propeller from above) can hang OpenCascade, so the view is tilted by 0.0004 rad (0.04 mm over the drone's height), and more if needed."""
    if len(shapes) == 1:
        return hlr(shapes, d, r, fine, hidden)
    import multiprocessing as mp
    d, r = np.array(d, float), np.array(r, float); ctx = mp.get_context("fork")
    for k in (0.0004, 0.0017, 0.004):
        e = d + r * k + np.cross(d, r) * k * 0.75; e /= np.linalg.norm(e); x = r - e * r.dot(e); a, b = ctx.Pipe(False)
        p = ctx.Process(target=lambda: b.send(hlr(shapes, e, x, fine, hidden))); p.start(); b.close(); res = None
        try:
            if a.poll(limit):
                res = a.recv()
        except EOFError:
            pass
        p.kill(); p.join()
        if res is not None:
            return res
    raise RuntimeError("hidden-line removal did not finish for this view: turn it a little")


def ls(p):
    k, a = p
    if k == "line":
        return LineString([a[:2], a[2:]])
    if k == "arc":
        t = np.radians(np.linspace(a[3], a[4], max(8, int((a[4] - a[3]) / 4)))); return LineString(np.c_[a[0] + a[2] * np.cos(t), a[1] + a[2] * np.sin(t)])
    return LineString(a)


def as_prim(P):
    """Points -> line, arc or polyline, whichever they are."""
    P = np.asarray(P, float)[:, :2]
    a, b = P[0], P[-1]; L = np.linalg.norm(b - a); n = len(P)
    if n == 2:
        return ("line", (*a, *b))
    if L > 1e-6:
        dev = np.abs((P[:, 0] - a[0]) * (b[1] - a[1]) - (P[:, 1] - a[1]) * (b[0] - a[0])) / L
        if dev.max() < 2e-3:
            return ("line", (*a, *b))
    if n >= 4:
        A = np.c_[2 * P, np.ones(n)]; s, *_ = np.linalg.lstsq(A, (P ** 2).sum(1), rcond=None); c = s[:2]; r = math.sqrt(max(s[2] + c @ c, 1e-12))
        if np.abs(np.hypot(*(P - c).T) - r).max() < 4e-3 and r < 2000:
            t = np.unwrap(np.arctan2(*(P - c).T[::-1])); a0, a1 = np.degrees((t[0], t[-1]))
            if a1 < a0:
                a0, a1 = a1, a0
            if a1 - a0 > 0.5 and np.abs(np.diff(t)).max() < math.radians(20):      # the corners of a rectangle lie on a circle too
                return ("arc", (*c, r, a0, min(a1, a0 + 360)))
    return ("poly", P)


def prims(comp, fine):
    out = []
    if comp is None or comp.IsNull():
        return out
    BRepLib.BuildCurves3d_s(comp)
    e = TopExp_Explorer(comp, TopAbs_EDGE)
    while e.More():
        c = BRepAdaptor_Curve(TopoDS.Edge_s(e.Current())); e.Next()
        g = GCPnts_TangentialDeflection(c, 0.12, fine, 2)
        P = np.array([(g.Value(i + 1).X(), g.Value(i + 1).Y()) for i in range(g.NbPoints())])
        if len(P) > 1 and np.abs(np.diff(P, axis=0)).sum() > 1e-3:
            out.append(as_prim(P))
    return out


def dedupe(ps):
    seen, out = set(), []
    for p in ps:
        g = ls(p); a, b = g.coords[0], g.coords[-1]; m = g.interpolate(0.5, normalized=True)
        k = tuple(sorted([(round(a[0], 2), round(a[1], 2)), (round(b[0], 2), round(b[1], 2))])) + (round(m.x, 2), round(m.y, 2))
        if k not in seen:
            seen.add(k); out.append(p)
    return out


def section(shape, axis, at, view, name="A"):
    """Cut by the plane axis = at ('x', 'y' or 'z'), seen as in view = (dir, x): what lies towards the viewer is taken away."""
    s = shp(shape); (d, r) = view; i = "xyz".index(axis); b = s.BoundingBox(); big = 4 * max(b.xlen, b.ylen, b.zlen) + 50
    if abs(d[i]) < 0.99:
        raise ValueError("a section is viewed square to its cutting plane")
    c = [(b.xmin + b.xmax) / 2, (b.ymin + b.ymax) / 2, (b.zmin + b.zmax) / 2]; c[i] = at - math.copysign(big / 2, d[i])
    half = s.intersect(cq.Solid.makeBox(big, big, big, Vector(*(v - big / 2 for v in c))))
    n = Vector(*d); o = [0, 0, 0]; o[i] = at
    v = View(name, half, d, r, title=f"SECTION {name}-{name}")
    polys = []
    for f in half.Faces():
        if f.geomType() == "PLANE" and abs(f.normalAt().dot(n)) > 0.9999 and abs(f.Center().toTuple()[i] - at) < 1e-4:
            ring = lambda w: [tuple(v.Q(p)) for p in wire_pts(w)]
            polys.append(Polygon(ring(f.outerWire()), [ring(w) for w in f.innerWires()]))
    u = unary_union([p.buffer(0) for p in polys]); v.faces = list(u.geoms) if hasattr(u, "geoms") else [u]
    v.cut = (axis, at); return v


def wire_pts(w):
    out = []
    from OCP.BRepTools import BRepTools_WireExplorer
    from OCP.TopAbs import TopAbs_REVERSED
    x = BRepTools_WireExplorer(w.wrapped)
    while x.More():
        ed = x.Current(); c = BRepAdaptor_Curve(ed); g = GCPnts_TangentialDeflection(c, 0.12, 0.01, 2)
        P = [(g.Value(k + 1).X(), g.Value(k + 1).Y(), g.Value(k + 1).Z()) for k in range(g.NbPoints())]
        out += (P[::-1] if ed.Orientation() == TopAbs_REVERSED else P)[:-1]; x.Next()
    return out


# ------------------------------------------------------------------ holes
@dataclass
class Hole:
    d: float                       # diameter, or width of a slot
    pos: tuple                     # centre of the mouth (the end towards +axis)
    axis: tuple
    depth: float
    thru: bool
    slot: float = 0.0              # overall length of a slot (0 = round)
    slot_dir: tuple = None
    cbore: list = field(default_factory=list)          # [(diameter, depth or None)] wider steps on the same axis
    csink: float = 0.0
    label: str = ""

    def text(self):
        f = lambda v: num(v)
        s = f"{f(self.d)} x {f(self.slot)} slot" if self.slot else f"Ø{f(self.d)}"
        s += " THRU" if self.thru else f" x {f(self.depth)} deep"
        return s

    def steps(self):
        s = "; ".join(f"Ø{num(d)} x {num(z)} deep" if z else f"Ø{num(d)}" for d, z in self.cbore)
        return s + (("; " if s else "") + f"countersink Ø{num(self.csink)}" if self.csink else "")


def num(v, dec=1):
    s = f"{v:.{dec}f}"; s = s.rstrip("0").rstrip(".") if "." in s else s
    return "0" if s == "-0" else s


def holes(shape, dmin=1.0, dmax=60.0):
    """Round holes and slots: inward-facing cylinder faces, joined by axis. Fillets are left out (they sweep under 170 degrees)."""
    s = shp(shape); cyl = []; cone = []
    for f in s.Faces():
        if f.geomType() not in ("CYLINDER", "CONE"):
            continue
        a = surf(f); g = a.Cylinder() if f.geomType() == "CYLINDER" else a.Cone(); ax = g.Axis()
        o = np.array((ax.Location().X(), ax.Location().Y(), ax.Location().Z())); k = np.array((ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()))
        i = int(np.argmax(np.abs(k)))
        if k[i] < 0:
            k = -k
        u0, u1, v0, v1 = f._uvBounds()
        nrm, pt = f.normalAt((u0 + u1) / 2, (v0 + v1) / 2); p = np.array(pt.toTuple()); rad = p - o - k * ((p - o) @ k)
        if np.array(nrm.toTuple()) @ rad >= 0:
            continue                                                # a boss or a rounded outside corner
        ts = [(np.array(q.toTuple()) - o) @ k for q in f.Vertices()]; t0, t1 = min(ts), max(ts)
        foot = o - k * (o @ k); base = o @ k
        if f.geomType() == "CONE":
            cone.append((foot, k, 2 * max(np.linalg.norm(np.array(q.toTuple()) - o - k * ((np.array(q.toTuple()) - o) @ k)) for q in f.Vertices()), base + t0, base + t1)); continue
        cyl.append([foot, k, g.Radius() * 2, base + t0, base + t1, abs(u1 - u0)])
    grp = []
    for c in cyl:
        if not dmin <= c[2] <= dmax:
            continue
        for q in grp:
            if np.linalg.norm(q[0] - c[0]) < 0.02 and q[1] @ c[1] > 0.99999 and abs(q[2] - c[2]) < 0.02 and c[3] < q[4] + 0.5 and q[3] < c[4] + 0.5:
                q[5] += c[5]; q[3] = min(q[3], c[3]); q[4] = max(q[4], c[4]); break
        else:
            grp.append(list(c))
    full = [g for g in grp if g[5] > math.radians(350)]; part = [g for g in grp if math.radians(170) < g[5] <= math.radians(350)]
    raw = [(g[0], g[1], g[2], g[3], g[4], 0.0, None) for g in full]; used = set()
    for i, a in enumerate(part):
        best = None
        for j, b in enumerate(part):
            if j <= i or i in used or j in used or abs(a[2] - b[2]) > 0.02 or a[1] @ b[1] < 0.99999 or min(a[4], b[4]) - max(a[3], b[3]) < 0.05:
                continue
            dd = np.linalg.norm(a[0] - b[0])
            mid = (a[0] + b[0]) / 2 + a[1] * (max(a[3], b[3]) + min(a[4], b[4])) / 2; w = np.cross(a[1], (b[0] - a[0]) / max(dd, 1e-9)) * a[2] / 2
            wall = inside(s, mid + w * 1.03) or inside(s, mid - w * 1.03)
            if wall and not inside(s, mid) and (best is None or dd < best[0]):
                best = (dd, j)
        if best and best[0] < 60:
            b = part[best[1]]; used |= {i, best[1]}
            raw.append(((a[0] + b[0]) / 2, a[1], a[2], min(a[3], b[3]), max(a[4], b[4]), a[2] + best[0], tuple((b[0] - a[0]) / best[0])))
    # the narrowest cylinder on an axis is the hole, wider ones are steps
    out = []
    for r in sorted(raw, key=lambda r: r[2]):
        for h, q in out:
            if np.linalg.norm(q[0] - r[0]) < 0.05 and q[1] @ r[1] > 0.99999:
                q[7].append((r[2], r[4] - r[3], r[3], r[4])); break
        else:
            out.append((None, list(r) + [[]]))
    res = []
    for _, r in out:
        foot, k, d, t0, t1, slot, sd, steps = r
        for g in grp:                                              # a recess that is open on one side: part of a cylinder standing on the mouth
            if g[5] < math.radians(350) and g[2] > d + 0.3 and g[1] @ k > 0.99999 and min(abs(g[3] - t1), abs(g[4] - t0)) < 0.05 and \
                    min(np.linalg.norm(g[0] - foot - np.array(sd or (0, 0, 0)) * q) for q in (0, (slot - d) / 2, (d - slot) / 2)) < 0.05 and \
                    all(abs(g[2] - q[0]) > 0.02 for q in steps):
                steps.append((g[2], g[4] - g[3], g[3], g[4]))
        top = foot + k * (t1 + 0.3); bot = foot + k * (t0 - 0.3); thru = not inside(s, top) and not inside(s, bot)
        cs = max([c[2] for c in cone if np.linalg.norm(c[0] - foot) < 0.05 and c[1] @ k > 0.9999], default=0.0)
        up = inside(s, top) and not inside(s, bot)                 # blind and open downwards: report the open end
        res.append(Hole(d, tuple(foot + k * (t0 if up else t1)), tuple(-k if up else k), t1 - t0, thru, slot, sd, [(a, b) for a, b, _, _ in steps], cs))
    res.sort(key=lambda h: (int(np.argmax(np.abs(h.axis))) != 2, tuple(np.round(h.axis, 2)), round(h.d, 1), round(h.pos[0], 1), round(h.pos[1], 1)))
    seen = {}
    for h in res:
        key = (round(h.d, 2), round(h.slot, 2), h.thru, round(h.depth, 1), tuple(np.round(h.axis, 3)), tuple((round(a, 1), round(b, 1)) for a, b in h.cbore))
        if key not in seen:
            seen[key] = [len(seen), 0]
        seen[key][1] += 1
        i = seen[key][0]; h.label = "ABCDEFGHJKLMNPRSTUVWXYZ"[i % 23] * (1 + i // 23) + str(seen[key][1])
    return res


def inside(s, p):
    for q in s.Solids():
        c = BRepClass3d_SolidClassifier(q.wrapped, gp_Pnt(*[float(v) for v in p]), 1e-4)
        if c.State() == TopAbs_IN:
            return True
    return False


# ------------------------------------------------------------------ picks
class Pick:
    """Points and faces of a solid. Every point handed to a dimension should come from here."""
    def __init__(self, shape):
        self.s = shp(shape); self.v = verts([self.s]); self.holes = holes(self.s)

    def pt(self, x, y, z, tol=1.5):
        """The solid's own vertex nearest to a rough position; refuses if none lies within tol."""
        d = np.linalg.norm(self.v - (x, y, z), axis=1); i = d.argmin()
        if d[i] > tol:
            raise ValueError(f"no vertex within {tol} mm of {x, y, z}: nearest {np.round(self.v[i], 2)} at {d[i]:.2f}")
        return self.v[i]

    def far(self, *dirs):
        """Vertex furthest along a direction, ties broken by the next direction: far((0,0,1), (1,0,0)) = top edge, foremost."""
        m = np.ones(len(self.v), bool)
        for d in dirs:
            t = self.v @ np.array(d, float); m &= t > t[m].max() - 1e-3
        return self.v[np.argmax(m)]

    def hole(self, label):
        return next(h for h in self.holes if h.label == label)

    def face(self, normal, near=None):
        """Plane face with this outward normal (within 1.5 degrees, or exactly as given by the caller's own rough value), nearest to a point."""
        n = Vector(*normal).normalized(); c = [f for f in self.s.Faces() if f.geomType() == "PLANE" and f.normalAt().dot(n) > math.cos(math.radians(1.5))]
        if not c:
            raise ValueError(f"no plane face with normal {normal}")
        return min(c, key=lambda f: (f.distance(cq.Vertex.makeVertex(*near)) if near is not None else 0, -f.Area()))

    def fillet(self, near):
        """(radius, point on the face, centre) of the cylinder face nearest to a point."""
        q = cq.Vertex.makeVertex(*near); f = min((f for f in self.s.Faces() if f.geomType() == "CYLINDER"), key=lambda f: f.distance(q))
        g = surf(f).Cylinder(); a = g.Axis(); u0, u1, v0, v1 = f._uvBounds(); _, p = f.normalAt((u0 + u1) / 2, (v0 + v1) / 2); o = np.array((a.Location().X(), a.Location().Y(), a.Location().Z()))
        k = np.array((a.Direction().X(), a.Direction().Y(), a.Direction().Z())); p = np.array(p.toTuple()); return g.Radius(), p, o + k * ((p - o) @ k)


def symmetric_y(shape, tol=0.002):
    s = shp(shape); b = s.BoundingBox()
    if abs(b.ymin + b.ymax) > 0.02:
        return False
    v = s.Volume(); return abs(s.intersect(s.mirror("XZ")).Volume() - v) < tol * v
