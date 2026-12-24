"""cadkit: export, checks and rendering for a CadQuery model kept as two dictionaries.

PARTS: part name -> (cadquery Shape, (r, g, b))          colours are 0..1
ASSY:  assembly name -> [(instance name, part-or-assembly name, cadquery Location), ...]
"""
import itertools
import math
import os
import numpy as np
from numba import njit
from PIL import Image
from scipy.optimize import minimize
from cadquery import Location, Vector


def font_path(bold=False):
    """A TrueType font for the labels on the pictures: DejaVu Sans (Linux), Segoe UI (Windows) or Arial (Mac)."""
    names = ("DejaVuSans-Bold.ttf", "segoeuib.ttf", "Arial Bold.ttf") if bold else ("DejaVuSans.ttf", "segoeui.ttf", "Arial.ttf")
    folders = ("/usr/share/fonts/truetype/dejavu", os.path.join(os.environ.get("WINDIR", r"C:\Windows"), "Fonts"),
               "/System/Library/Fonts/Supplemental")
    for n in names:
        for f in folders:
            if os.path.exists(os.path.join(f, n)):
                return os.path.join(f, n)
    raise FileNotFoundError("no label font found: add one to cadkit.font_path")


# ------------------------------------------------------------------ assembly tree
def mat(loc):
    t = loc.wrapped.Transformation()
    m = np.eye(4)
    for i in range(3):
        for j in range(4):
            m[i, j] = t.Value(i + 1, j + 1)
    return m


def placed(ASSY, top):
    """Every part instance under `top`: (path, top-level instance name, part name, Location)."""
    out = []

    def walk(an, loc, path, tl):
        for name, ref, l in ASSY[an]:
            ll = loc * l
            if ref in ASSY:
                walk(ref, ll, path + [name], tl or name)
            else:
                out.append(("/".join(path + [name]), tl or name, ref, ll))
    walk(top, Location(), [], None)
    return out


def meshes(PARTS, ASSY, top, tol=0.15, ang=0.4):
    """Triangles of every placed part in world coordinates: [(path, vertices Nx3, triangles Mx3, rgb)]."""
    cache, out = {}, []
    for path, tl, pn, loc in placed(ASSY, top):
        if pn not in cache:
            v, t = PARTS[pn][0].tessellate(tol, ang)
            cache[pn] = (np.array([[p.x, p.y, p.z] for p in v]), np.array(t))
        v, t = cache[pn]
        m = mat(loc)
        out.append((path, v @ m[:3, :3].T + m[:3, 3], t, PARTS[pn][1]))
    return out


# ------------------------------------------------------------------ STEP export and read-back
def write_step(PARTS, ASSY, top, filename, rotate=None):
    """STEP (AP214) with part names, instance names, colours and the assembly tree.
    rotate: optional Location applied once at the top level, to turn the build axes into the CAD program's axes."""
    from OCP.TDocStd import TDocStd_Document
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorSurf, XCAFDoc_ColorGen
    from OCP.TDataStd import TDataStd_Name
    from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.Interface import Interface_Static
    from OCP.IFSelect import IFSelect_RetDone

    tree = dict(ASSY)
    if rotate is not None:
        tree[top] = [(n, ref, rotate * loc) for n, ref, loc in ASSY[top]]
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    app.InitDocument(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    part_lab, assy_lab = {}, {}

    def name(label, text):
        TDataStd_Name.Set_s(label, TCollection_ExtendedString(text))

    def part_label(pn):
        if pn not in part_lab:
            shape, (r, g, b) = PARTS[pn]
            lab = st.AddShape(shape.wrapped, False)
            name(lab, pn)
            col = Quantity_Color(r, g, b, Quantity_TOC_sRGB)
            ct.SetColor(lab, col, XCAFDoc_ColorSurf)
            ct.SetColor(lab, col, XCAFDoc_ColorGen)
            part_lab[pn] = lab
        return part_lab[pn]

    def assy_label(an):
        if an not in assy_lab:
            lab = st.NewShape()
            name(lab, an)
            for inst, ref, loc in tree[an]:
                child = assy_label(ref) if ref in tree else part_label(ref)
                name(st.AddComponent(lab, child, loc.wrapped), inst)
            assy_lab[an] = lab
        return assy_lab[an]

    assy_label(top)
    st.UpdateAssemblies()
    Interface_Static.SetCVal_s("write.step.schema", "AP214IS")
    Interface_Static.SetIVal_s("write.step.assembly", 1)
    Interface_Static.SetCVal_s("write.step.product.name", top)
    w = STEPCAFControl_Writer()
    w.SetColorMode(True)
    w.SetNameMode(True)
    assert w.Transfer(doc, STEPControl_AsIs)
    assert w.Write(filename) == IFSelect_RetDone
    return len(part_lab), len(assy_lab)


def read_step(filename):
    """Read a STEP file back: root name, [(top-level child, placed part count)], overall size (x, y, z)."""
    from OCP.TDocStd import TDocStd_Document
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TDF import TDF_LabelSequence, TDF_Label
    from OCP.TDataStd import TDataStd_Name
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    from OCP.IFSelect import IFSelect_RetDone

    def nm(lab):
        a = TDataStd_Name()
        return a.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"

    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    app.InitDocument(doc)
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    r.SetColorMode(True)
    assert r.ReadFile(filename) == IFSelect_RetDone
    assert r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    root = free.Value(1)

    def count(lab):
        ref = TDF_Label()
        tgt = ref if st.GetReferredShape_s(lab, ref) else lab
        if st.IsAssembly_s(tgt):
            c = TDF_LabelSequence()
            st.GetComponents_s(tgt, c)
            return sum(count(c.Value(i)) for i in range(1, c.Length() + 1))
        return 1

    kids = TDF_LabelSequence()
    st.GetComponents_s(root, kids)
    b = Bnd_Box()
    BRepBndLib.Add_s(st.GetShape_s(root), b)
    x0, y0, z0, x1, y1, z1 = b.Get()
    return nm(root), [(nm(kids.Value(i)), count(kids.Value(i))) for i in range(1, kids.Length() + 1)], (x1 - x0, y1 - y0, z1 - z0)


# ------------------------------------------------------------------ collision check
def clash(PARTS, ASSY, top, min_mm3=1.0, same_unit=()):
    """Pairs of placed parts that share volume, largest first: [(mm3, path a, path b)], and the number of pairs tested.
    same_unit: top-level instance name prefixes whose internal parts are drawn touching on purpose (a motor, a board stack)."""
    items = []
    for path, tl, pn, loc in placed(ASSY, top):
        s = PARTS[pn][0].moved(loc)
        items.append((path, tl, s, s.BoundingBox()))

    def boxes_meet(a, b, slack=0.02):
        return (a.xmin < b.xmax - slack and b.xmin < a.xmax - slack and a.ymin < b.ymax - slack and
                b.ymin < a.ymax - slack and a.zmin < b.zmax - slack and b.zmin < a.zmax - slack)

    hits, tried = [], 0
    for (pa, ta, sa, ba), (pb, tb, sb, bb) in itertools.combinations(items, 2):
        if ta == tb and same_unit and ta.startswith(tuple(same_unit)):
            continue
        if not boxes_meet(ba, bb):
            continue
        tried += 1
        v = sa.intersect(sb).Volume()
        if v > min_mm3:
            hits.append((v, pa, pb))
    return sorted(hits, reverse=True), tried


# ------------------------------------------------------------------ dimension check
class Checks:
    """rows of (ok, label, measured, published, source). Measure from the built solids, not from the constants."""
    def __init__(self):
        self.rows = []

    def add(self, label, got, want, tol=0.3, src=""):
        got = tuple(float(g) for g in got)
        self.rows.append((all(abs(a - b) <= tol for a, b in zip(got, want)), label, got, tuple(want), src))

    def report(self):
        for ok, label, got, want, src in self.rows:
            print(f"{'ok  ' if ok else 'FAIL'} {label:36s} model {str(got):24s} published {str(want):24s} {src}")
        bad = sum(not r[0] for r in self.rows)
        print(f"{len(self.rows) - bad} of {len(self.rows)} within tolerance")
        return bad


def size(shape):
    b = shape.BoundingBox()
    return (round(b.xlen, 2), round(b.ylen, 2), round(b.zlen, 2))


# ------------------------------------------------------------------ rendering (orthographic, for figures)
@njit(cache=True)
def _raster(P, C, W, H, img, zbuf):
    for i in range(P.shape[0]):
        x0, y0, z0 = P[i, 0, 0], P[i, 0, 1], P[i, 0, 2]
        x1, y1, z1 = P[i, 1, 0], P[i, 1, 1], P[i, 1, 2]
        x2, y2, z2 = P[i, 2, 0], P[i, 2, 1], P[i, 2, 2]
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(area) < 1e-9:
            continue
        xa = max(int(np.floor(min(x0, x1, x2))), 0)
        xb = min(int(np.ceil(max(x0, x1, x2))), W - 1)
        ya = max(int(np.floor(min(y0, y1, y2))), 0)
        yb = min(int(np.ceil(max(y0, y1, y2))), H - 1)
        for y in range(ya, yb + 1):
            for x in range(xa, xb + 1):
                px, py = x + 0.5, y + 0.5
                w0 = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) / area
                w1 = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) / area
                w2 = 1.0 - w0 - w1
                if w0 < -1e-6 or w1 < -1e-6 or w2 < -1e-6:
                    continue
                z = w0 * z0 + w1 * z1 + w2 * z2
                if z < zbuf[y, x]:
                    zbuf[y, x] = z
                    img[y, x, 0] = C[i, 0]
                    img[y, x, 1] = C[i, 1]
                    img[y, x, 2] = C[i, 2]


def render(mesh_list, direction, up=(0, 0, 1), W=1600, H=1000, zoom=1.0, focus=None, hide=(), ss=2):
    """Shaded picture seen from `direction` (the vector from the model towards the viewer).
    Returns (PIL image, proj) where proj(point) gives pixel coordinates, for placing labels."""
    d = np.array(direction, float)
    d /= np.linalg.norm(d)
    f = -d
    upv = np.array(up, float)
    if abs(f @ upv) > 0.99:
        upv = np.array([1.0, 0, 0])
    r = np.cross(f, upv)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    light = 0.5 * d + 0.8 * u + 0.35 * r
    light /= np.linalg.norm(light)
    tris, cols = [], []
    for path, v, t, col in mesh_list:
        if any(h in path for h in hide):
            continue
        T = v[t]
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
        ln = np.linalg.norm(n, axis=1)
        ok = ln > 1e-12
        T, n = T[ok], n[ok] / ln[ok, None]
        n = np.where((n @ d)[:, None] < 0, -n, n)
        tris.append(T)
        cols.append(np.array(col)[None, :] * (0.35 + 0.75 * np.clip(n @ light, 0, 1))[:, None])
    T = np.concatenate(tris)
    C = np.clip(np.concatenate(cols), 0, 1)
    X, Y, Z = T @ r, T @ u, T @ f
    Ws, Hs = W * ss, H * ss
    span = max((X.max() - X.min()) / Ws, (Y.max() - Y.min()) / Hs) * 1.10 / zoom
    cx, cy = (X.max() + X.min()) / 2, (Y.max() + Y.min()) / 2
    if focus is not None:
        cx, cy = float(np.array(focus) @ r), float(np.array(focus) @ u)
    P = np.stack([(X - cx) / span + Ws / 2, Hs / 2 - (Y - cy) / span, Z], axis=2)
    img = np.ones((Hs, Ws, 3)) * 0.975
    zbuf = np.full((Hs, Ws), 1e18)
    _raster(np.ascontiguousarray(P), np.ascontiguousarray(C), Ws, Hs, img, zbuf)
    zb = np.where(zbuf > 1e17, zbuf[zbuf < 1e17].max() + 50, zbuf)
    g = np.zeros_like(zb)
    g[1:-1, 1:-1] = np.abs(zb[1:-1, 2:] - zb[1:-1, :-2]) + np.abs(zb[2:, 1:-1] - zb[:-2, 1:-1])
    img = img * (1 - 0.55 * np.clip((g - 1.5) / 4.0, 0, 1)[:, :, None])          # dark outlines at depth steps
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    proj = lambda p: (float(((np.array(p) @ r - cx) / span + Ws / 2) / ss), float((Hs / 2 - (np.array(p) @ u - cy) / span) / ss))
    return im, proj


# ------------------------------------------------------------------ photo matching (perspective camera)
def _basis(az, el, roll):
    az, el, roll = np.radians([az, el, roll])
    d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    f = -d
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return math.cos(roll) * r + math.sin(roll) * u, -math.sin(roll) * r + math.cos(roll) * u, f, d


def project(points, cam, target):
    """cam = [azimuth, elevation, roll (degrees), log distance, zoom, x shift, y shift]. Azimuth 0 looks along -x
    at the model's +x side; elevation is the camera's height angle. Needs elevation below 89.5 degrees."""
    az, el, roll, logd, s, tx, ty = cam
    D = math.exp(logd)
    r, u, f, d = _basis(az, el, roll)
    Q = points - (np.array(target, float) + D * d)
    zc = Q @ f
    return (Q @ r) / zc * D * s + tx, -(Q @ u) / zc * D * s + ty, zc


@njit(cache=True)
def _fill(P, W, H, out):
    for i in range(P.shape[0]):
        x0, y0, x1, y1, x2, y2 = P[i, 0, 0], P[i, 0, 1], P[i, 1, 0], P[i, 1, 1], P[i, 2, 0], P[i, 2, 1]
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(area) < 1e-9:
            continue
        xa = max(int(np.floor(min(x0, x1, x2))), 0)
        xb = min(int(np.ceil(max(x0, x1, x2))), W - 1)
        ya = max(int(np.floor(min(y0, y1, y2))), 0)
        yb = min(int(np.ceil(max(y0, y1, y2))), H - 1)
        for y in range(ya, yb + 1):
            for x in range(xa, xb + 1):
                px, py = x + 0.5, y + 0.5
                w0 = ((x1 - px) * (y2 - py) - (x2 - px) * (y1 - py)) / area
                w1 = ((x2 - px) * (y0 - py) - (x0 - px) * (y2 - py)) / area
                if w0 >= -1e-6 and w1 >= -1e-6 and 1.0 - w0 - w1 >= -1e-6:
                    out[y, x] = 1


def silhouette(tris, cam, target, W, H):
    x, y, z = project(tris.reshape(-1, 3), cam, target)
    out = np.zeros((H, W), np.uint8)
    _fill(np.ascontiguousarray(np.stack([x, y], 1).reshape(-1, 3, 2)), W, H, out)
    return out


def overlap(a, b):
    return np.logical_and(a, b).sum() / max(np.logical_or(a, b).sum(), 1)


def fit_camera(mask, mesh_list, guess, target, skip=(), k=2):
    """Find the camera that makes the model's outline match `mask` (photo outline, 1 = object).
    guess = (azimuth, elevation, roll) in degrees, roughly right. Returns (cam, overlap 0..1)."""
    tris = np.concatenate([v[t] for path, v, t, col in mesh_list if not any(s in path for s in skip)])
    tris = tris[::max(1, len(tris) // 60000)]          # thin out only very dense meshes: a simple part needs every triangle
    m = mask[::k, ::k]
    H, W = m.shape
    ys, xs = np.nonzero(m)
    cost = lambda p: 1.0 - overlap(silhouette(tris, p, target, W, H), m)

    def start(az, el, roll, logd):
        p = [az, el, roll, logd, 1.0, 0.0, 0.0]
        x, y, z = project(tris.reshape(-1, 3), p, target)
        p[4] = math.sqrt(((xs.max() - xs.min()) * (ys.max() - ys.min())) / max((x.max() - x.min()) * (y.max() - y.min()), 1e-6))
        x, y, z = project(tris.reshape(-1, 3), p, target)
        p[5] = (xs.max() + xs.min()) / 2 - (x.max() + x.min()) / 2
        p[6] = (ys.max() + ys.min()) / 2 - (y.max() + y.min()) / 2
        return p

    extent = float(np.ptp(tris.reshape(-1, 3), axis=0).max())
    best = None
    for daz in (-12, 0, 12):
        for de in (-8, 0, 8):
            for dist in (3 * extent, 8 * extent):
                p = start(guess[0] + daz, max(min(guess[1] + de, 89.5), -89.5), guess[2], math.log(dist))
                c = cost(p)
                if best is None or c < best[0]:
                    best = (c, p)
    p = np.array(best[1])
    for _ in range(3):
        simplex = np.vstack([p] + [p + d for d in np.diag([4.0, 4.0, 2.0, 0.25, 0.03 * p[4], 6.0, 6.0])])
        res = minimize(cost, p, method="Nelder-Mead", options={"initial_simplex": simplex, "xatol": 0.02, "fatol": 1e-5, "maxiter": 500})
        p = res.x
    p = p.copy()
    p[4] *= k
    p[5] *= k
    p[6] *= k
    return [float(v) for v in p], float(1 - res.fun)


def compare_sheet(photo_rgb, mask, mesh_list, cam, target, out_png, crop=None):
    """Side by side: the photo, and the photo with the model's outline drawn over it in red. Returns the overlap."""
    H, W = mask.shape
    tris = np.concatenate([v[t] for path, v, t, col in mesh_list])
    sil = silhouette(tris, cam, target, W, H)
    edge = np.zeros_like(sil, bool)
    edge[1:-1, 1:-1] = (sil[1:-1, 1:-1] == 1) & ((sil[:-2, 1:-1] == 0) | (sil[2:, 1:-1] == 0) | (sil[1:-1, :-2] == 0) | (sil[1:-1, 2:] == 0))
    over = (photo_rgb * 0.6 + 255 * 0.4).astype(np.uint8)
    over[edge] = (225, 30, 30)
    a, b = Image.fromarray(photo_rgb), Image.fromarray(over)
    if crop:
        a, b = a.crop(crop), b.crop(crop)
    sheet = Image.new("RGB", (a.width * 2 + 10, a.height), "white")
    sheet.paste(a, (0, 0))
    sheet.paste(b, (a.width + 10, 0))
    sheet.save(out_png)
    return overlap(sil, mask)
