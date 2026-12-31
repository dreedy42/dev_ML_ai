"""Paper side of the drawing generator: a Sheet collects primitives in paper mm (origin bottom left, A3 landscape), knows where every
text and line is (so text can be placed clear of both, and checked afterwards), and is written as PDF (reportlab) and DXF (ezdxf).
Used through drawings.py."""
import math, os, glob
import numpy as np
from shapely.geometry import LineString, Polygon, Point, box as sbox
from shapely.strtree import STRtree
from shapely import affinity
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

W, H = 420.0, 297.0
FX0, FY0, FX1, FY1 = 20.0, 10.0, 410.0, 287.0          # drawing frame (ISO 5457: 20 mm filing margin)
TB_W, TB_H = 180.0, 48.0                               # title block
TBX, TBY = FX1 - TB_W, FY0 + TB_H
_F = "/usr/share/fonts/truetype/liberation/"
if not os.path.exists(_F):
    hit = glob.glob("/usr/share/fonts/**/LiberationSans-Regular.ttf", recursive=True)
    _F = os.path.dirname(hit[0]) + "/" if hit else None
FONT, BOLD = "DwgSans", "DwgSansB"
_alt = "/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf"
pdfmetrics.registerFont(TTFont(FONT, _F + "LiberationSans-Regular.ttf" if _F else _alt % ""))
pdfmetrics.registerFont(TTFont(BOLD, _F + "LiberationSans-Bold.ttf" if _F else _alt % "-Bold"))
CAP = 0.729 if _F is None else 0.688                   # capital height / font size: text heights below are CAPITAL heights, as in ISO 3098
K = 72 / 25.4

# layer: (pen mm, dash pattern mm or None, grey/rgb, DXF colour, counts as an obstacle for text)
LAYERS = {
    "VISIBLE": (0.50, None, (0, 0, 0), 7, 1), "VISIBLE_ASSY": (0.18, None, (0, 0, 0), 7, 1), "OUTLINE": (0.50, None, (0, 0, 0), 7, 1),
    "SMOOTH": (0.13, None, (0.25, 0.25, 0.25), 8, 1), "HIDDEN": (0.25, (2.4, 1.0), (0.15, 0.15, 0.15), 3, 1),
    "CENTRE": (0.18, (7, 1.2, 1.2, 1.2), (0, 0, 0), 1, 1), "PHANTOM": (0.18, (7, 1.2, 1.2, 1.2, 1.2, 1.2), (0.2, 0.2, 0.2), 6, 1),
    "CUT": (0.50, (7, 1.5, 1.5, 1.5), (0, 0, 0), 1, 1), "HATCH": (0.13, None, (0.2, 0.2, 0.2), 8, 1), "DIM": (0.18, None, (0, 0, 0), 5, 1),
    "GREY": (0.18, None, (0.62, 0.62, 0.62), 9, 0), "BORDER": (0.70, None, (0, 0, 0), 7, 1), "THIN": (0.18, None, (0, 0, 0), 7, 1),
    "MEDIUM": (0.35, None, (0, 0, 0), 7, 1), "TEXT": (0.18, None, (0, 0, 0), 7, 0),
}


def tw(s, h, bold=False):
    """Width in mm of text with capital height h."""
    return pdfmetrics.stringWidth(s, BOLD if bold else FONT, h / CAP)


def wrap(s, width, h, bold=False):
    out = []
    for para in str(s).split("\n"):
        cur = ""
        for w in para.split(" "):
            if cur and tw(cur + " " + w, h, bold) > width:
                out.append(cur); cur = w
            else:
                cur = (cur + " " + w) if cur else w
        out.append(cur)
    return out


class Sheet:
    def __init__(self, title, number=None, scale="", material="", mass="", kind="part", projection=True, tol=True):
        self.meta = dict(title=title, number=number, scale=scale, material=material, mass=mass, projection=projection, tol=tol)
        self.kind = kind; self.prims = []; self.texts = []; self.blocks = []       # texts: (polygon, string); blocks: reserved boxes
        self._geo = []; self._tree = None; self.dxf = kind == "part"; self.log = []

    # -------------------------------------------------------------- primitives
    def _reg(self, g, layer, tag=None):
        if LAYERS.get(layer, (0, 0, 0, 0, 1))[4]:
            self._geo.append((g, layer, tag)); self._tree = None

    def line(self, x0, y0, x1, y1, layer="THIN", rgb=None, w=None, tag=None):
        if math.hypot(x1 - x0, y1 - y0) < 1e-4:
            return
        self.prims.append(("line", layer, (x0, y0, x1, y1), rgb, w)); self._reg(LineString([(x0, y0), (x1, y1)]), layer, tag)

    def poly(self, pts, layer="THIN", closed=False, fill=None, rgb=None, w=None, tag=None, stroke=True, reg=True):
        pts = [(float(a), float(b)) for a, b in pts]
        self.prims.append(("poly", layer, pts, rgb, w, closed, fill, stroke))
        if stroke and reg and len(pts) > 1:
            self._reg(LineString(pts + pts[:1] if closed else pts), layer, tag)

    def rect(self, x0, y0, x1, y1, layer="THIN", **k):
        self.poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], layer, closed=True, **k)

    def arc(self, cx, cy, r, a0, a1, layer="THIN", rgb=None, w=None, tag=None):
        """Counter-clockwise from a0 to a1, degrees."""
        while a1 <= a0 + 1e-9:
            a1 += 360
        self.prims.append(("arc", layer, (cx, cy, r, a0, a1), rgb, w))
        n = max(6, int((a1 - a0) / 8)); t = np.radians(np.linspace(a0, a1, n + 1))
        self._reg(LineString(np.c_[cx + r * np.cos(t), cy + r * np.sin(t)]), layer, tag)

    def circle(self, cx, cy, r, layer="THIN", fill=None, **k):
        if fill is not None:
            t = np.linspace(0, 2 * math.pi, 41)[:-1]
            self.poly(list(zip(cx + r * np.cos(t), cy + r * np.sin(t))), layer, closed=True, fill=fill, stroke=False)
        self.arc(cx, cy, r, 0, 360, layer, **k)

    def tbox(self, x, y, s, h, align="l", rot=0, bold=False, pad=0.0):
        """Polygon round a text whose baseline starts (align l), is centred (c) or ends (r) at x, y."""
        w = tw(s, h, bold); x0 = {"l": 0, "c": -w / 2, "r": -w}[align]
        dn = 0.28 * h if any(c in "gjpqy,;()Q" for c in s) else 0.0
        return affinity.translate(affinity.rotate(sbox(x0 - pad, -dn - pad, x0 + w + pad, h + pad), rot, origin=(0, 0)), x, y)

    def text(self, x, y, s, h=2.5, align="l", rot=0, bold=False, rgb=None, layer="TEXT", halo=False, reg=True, tag=None):
        s = str(s)
        if not s:
            return
        b = self.tbox(x, y, s, h, align, rot, bold)
        if halo:
            self.poly(list(self.tbox(x, y, s, h, align, rot, bold, 0.5).exterior.coords)[:-1], "TEXT", closed=True, fill=(1, 1, 1), stroke=False)
        self.prims.append(("text", layer, (x, y, s, h, align, rot, bold), rgb))
        if reg:
            self.texts.append((b, s, tag))

    def arrow(self, x, y, ang, size=3.0, rgb=(0, 0, 0)):
        """Filled arrow head, tip at x, y, pointing along ang (degrees)."""
        a = math.radians(ang); c, s = math.cos(a), math.sin(a); k = size * math.tan(math.radians(9))
        self.poly([(x, y), (x - size * c - k * s, y - size * s + k * c), (x - size * c + k * s, y - size * s - k * c)], "DIM", closed=True, fill=rgb, stroke=False)

    def para(self, x, y, s, width, h=2.5, lead=1.65, bold=False, **k):
        """Wrapped text, y = baseline of the first line. Returns the next baseline."""
        for ln in wrap(s, width, h, bold):
            self.text(x, y, ln, h, bold=bold, **k); y -= h * lead
        return y

    # -------------------------------------------------------------- where is there room
    def tree(self):
        if self._tree is None:
            self._tree = STRtree([g for g, _, _ in self._geo]); self._n = len(self._geo)
        return self._tree

    def hits(self, poly, skip=()):
        """How many registered lines cross a polygon."""
        if not self._geo:
            return 0
        return sum(1 for i in self.tree().query(poly, predicate="intersects") if self._geo[i][1] not in skip)

    def text_hits(self, poly):
        return sum(1 for b, _, _ in self.texts if b.intersects(poly))

    def reserve(self, x0, y0, x1, y1):
        self.blocks.append((x0, y0, x1, y1))

    def free(self, w, h, prefer="tr", gap=4.0, region=None, step=2.0):
        """Bottom-left corner of a free w x h box inside the frame, clear of reserved boxes; prefer = 'tr', 'tl', 'br', 'bl' corner. None if no room."""
        X0, Y0, X1, Y1 = region or (FX0 + 2, FY0 + 2, FX1 - 2, FY1 - 2)
        xs = np.arange(X0, X1 - w + 1e-6, step); ys = np.arange(Y0, Y1 - h + 1e-6, step)
        if not len(xs) or not len(ys):
            return None
        XX, YY = np.meshgrid(xs, ys); ok = np.ones(XX.shape, bool)
        for a, b, c, d in self.blocks + [(TBX, FY0, FX1, TBY)]:
            ok &= ~((XX < c + gap) & (XX + w > a - gap) & (YY < d + gap) & (YY + h > b - gap))
        if not ok.any():
            return None
        cost = (X1 - w - XX if "r" in prefer else XX - X0) + (Y1 - h - YY if "t" in prefer else YY - Y0) * 1.01
        cost = np.where(ok, cost, 1e9); i = np.unravel_index(np.argmin(cost), cost.shape)
        return float(XX[i]), float(YY[i])

    # -------------------------------------------------------------- tables
    def table(self, x, ytop, cols, rows, h=2.5, rowh=None, title=None, head=True, fills=None, fit=True):
        """cols = [(heading, align, width or None)], rows = lists of str; cell text wraps in columns of fixed width. Returns (width, height). x, ytop = top left."""
        w, hh, dims, lines = self.table_size(cols, rows, h, title); y = ytop
        if title:
            self.text(x, y - h * 1.15, title, h * 1.1, bold=True); y -= h * 2.1
        top = y
        for r, (cells, rh) in enumerate(zip(lines, hh)):
            cx = x
            for (hd, al, _), cw, cell in zip(cols, dims, cells):
                b = r == 0
                for k, ln in enumerate(cell):
                    ty = y - rh / 2 + (len(cell) - 1) * h * 0.75 - k * h * 1.5 - h / 2
                    a = "c" if b and al != "l" else al
                    self.text({"l": cx + 1.5, "c": cx + cw / 2, "r": cx + cw - 1.5}[a], ty, ln, h, a, bold=b)
                cx += cw
            y -= rh
            self.line(x, y, x + w, y, "MEDIUM" if r == 0 else "THIN")
        cx = x
        for cw in dims[:-1]:
            cx += cw; self.line(cx, top, cx, y, "THIN")
        self.rect(x, y, x + w, top, "MEDIUM")
        return w, ytop - y

    def table_size(self, cols, rows, h=2.5, title=None):
        dims = []
        for k, (hd, al, cw) in enumerate(cols):
            dims.append(cw or max([tw(hd, h, True)] + [tw(str(r[k]), h) for r in rows]) + 3.2)
        lines = [[wrap(c[0], cw - 2.6, h, True) for c, cw in zip(cols, dims)]] + [[wrap(str(v), cw - 2.6, h) for v, cw in zip(r, dims)] for r in rows]
        hh = [max(len(c) for c in r) * h * 1.5 + h * 0.75 for r in lines]
        return sum(dims), hh, dims, lines

    def table_dims(self, cols, rows, h=2.5, title=None):
        w, hh, _, _ = self.table_size(cols, rows, h, title); return w, sum(hh) + (h * 2.1 if title else 0)

    # -------------------------------------------------------------- frame and title block
    def frame(self, no, total, info):
        L = self.line
        self.rect(FX0, FY0, FX1, FY1, "BORDER"); self.rect(FX0 - 5, FY0 - 5, FX1 + 5, FY1 + 5, "THIN")
        cx, cy = W / 2, H / 2
        nx, ny = 8, 6
        for i in range(nx):
            a, b = FX0 + (FX1 - FX0) * i / nx, FX0 + (FX1 - FX0) * (i + 1) / nx
            for y in (FY0 - 5, FY1):
                if i:
                    L(a, y, a, y + 5, "MEDIUM" if i == nx // 2 else "THIN")
                self.text((a + b) / 2, y + 1.3, str(i + 1), 2.5, "c")
        for i in range(ny):
            a, b = FY1 - (FY1 - FY0) * i / ny, FY1 - (FY1 - FY0) * (i + 1) / ny
            for x in (FX0 - 5, FX1):
                if i:
                    L(x, a, x + 5, a, "MEDIUM" if i == ny // 2 else "THIN")
                self.text(x + 2.5, (a + b) / 2 - 1.25, "ABCDEF"[i], 2.5, "c")
        m = self.meta; x0, y0, x1, y1 = TBX, FY0, FX1, TBY
        self.rect(x0, y0, x1, y1, "BORDER")
        xs = x0 + 60
        L(xs, y0, xs, y1, "MEDIUM")
        # left part: tolerances and projection
        c = lambda x, y, s: self.text(x, y, s, 1.8, rgb=(0.3, 0.3, 0.3))
        if m["tol"]:
            c(x0 + 2, y1 - 3.6, "GENERAL TOLERANCES (unless stated)")
            for k, s in enumerate(info["tolerances"]):
                self.text(x0 + 2, y1 - 8.6 - 4.6 * k, s, 2.5)
        else:
            c(x0 + 2, y1 - 3.6, "NOTES")
            for k, s in enumerate(m.get("tbnotes", ["Diagram, not to scale."])):
                self.text(x0 + 2, y1 - 8.6 - 4.6 * k, s, 2.5)
        ys = y0 + 19
        L(x0, ys, xs, ys, "THIN")
        if m["projection"]:
            c(x0 + 2, ys - 3.6, "THIRD-ANGLE PROJECTION"); c(x0 + 40, ys - 3.6, "UNITS"); L(x0 + 38, y0, x0 + 38, ys, "THIN"); self.text(x0 + 49, y0 + 5.5, "mm", 3.5, "c")
            sx, sy = x0 + 11, y0 + 7.4                  # circles left, cone right with its small end towards them
            for r in (2.3, 4.6):
                self.circle(sx, sy, r, "MEDIUM")
            self.poly([(sx + 9, sy - 2.3), (sx + 19, sy - 4.6), (sx + 19, sy + 4.6), (sx + 9, sy + 2.3)], "MEDIUM", closed=True)
            for s in ((sx - 6, sy, sx + 6, sy), (sx, sy - 6, sx, sy + 6), (sx + 7.2, sy, sx + 20.8, sy)):
                self.line(*s, "CENTRE")
        else:
            c(x0 + 2, ys - 3.6, "UNITS"); self.text(x0 + 2, y0 + 5.5, m.get("units", "mm"), 2.5)
        # right part: rows from the top
        rows = [(9.5, [("PROJECT", info["project"], 72, 3.0, False), ("STATUS", info["status"], 48, 2.5, True)]),
                (11.5, [("TITLE", m["title"], 120, 4.0, True)]),
                (9, [("MATERIAL", m["material"] or "see parts list", 84, 2.5, False), ("MASS", m["mass"] or "-", 36, 2.5, False)]),
                (9, [("DRAWN BY", info["by"], 48, 2.5, False), ("DATE", info["date"], 36, 2.5, False), ("SCALE", m["scale"] or "none", 36, 2.5, True)]),
                (9, [("DRAWING No.", m["number"], 48, 3.0, True), ("SIZE", "A3", 36, 2.5, False), ("SHEET", f"{no} of {total}", 36, 2.5, False)])]
        y = y1
        for k, (rh, cells) in enumerate(rows):
            x = xs
            for j, (cap, val, cw, h, b) in enumerate(cells):
                c(x + 1.5, y - 2.9, cap)
                while tw(val, h, b) > cw - 3 and h > 1.8:
                    h -= 0.1
                self.text(x + 1.5, y - rh + 1.6, val, h, bold=b)
                x += cw
                if j < len(cells) - 1:
                    L(x, y, x, y - rh, "THIN")
            y -= rh
            if k < len(rows) - 1:
                L(xs, y, x1, y, "THIN")

    # -------------------------------------------------------------- checks
    def check(self):
        """Overlapping texts, lines through texts, anything outside the frame. Returns a list of findings (empty = clean)."""
        out = []; polys = [b.buffer(-0.12) for b, _, _ in self.texts]
        t = STRtree(polys)
        for i, p in enumerate(polys):
            for j in t.query(p, predicate="intersects"):
                if j > i:
                    out.append(f"text on text: '{self.texts[i][1]}' / '{self.texts[j][1]}' at {p.centroid.x:.0f},{p.centroid.y:.0f}")
            for g in self.tree().query(p, predicate="intersects"):
                gg, ly, tag = self._geo[g]
                if tag != "halo":
                    out.append(f"{ly} line through '{self.texts[i][1]}' at {p.centroid.x:.0f},{p.centroid.y:.0f}")
            b = p.bounds
            if b[0] < FX0 - 5 or b[1] < FY0 - 5 or b[2] > FX1 + 5 or b[3] > FY1 + 5:
                out.append(f"outside the frame: '{self.texts[i][1]}'")
        return out

    # -------------------------------------------------------------- writers
    def to_pdf(self, c):
        for p in self.prims:
            kind, layer = p[0], p[1]; pen, dash, col, _, _ = LAYERS[layer]
            if kind == "text":
                (x, y, s, h, al, rot, b), rgb = p[2], p[3]
                c.saveState(); c.setFillColorRGB(*(rgb or (0, 0, 0))); c.setFont(BOLD if b else FONT, h / CAP * K)
                c.translate(x * K, y * K); c.rotate(rot)
                {"l": c.drawString, "c": c.drawCentredString, "r": c.drawRightString}[al](0, 0, s); c.restoreState(); continue
            rgb, w = p[3], p[4]
            c.setStrokeColorRGB(*(rgb or col)); c.setLineWidth((w or pen) * K); c.setLineCap(0 if dash else 1); c.setLineJoin(1)
            c.setDash([d * K for d in dash] if dash else [], 0)
            if kind == "line":
                a = p[2]; c.line(*[v * K for v in a])
            elif kind == "arc":
                cx, cy, r, a0, a1 = p[2]
                q = c.beginPath(); q.arc((cx - r) * K, (cy - r) * K, (cx + r) * K, (cy + r) * K, a0, min(a1 - a0, 360)); c.drawPath(q)
            else:
                pts, closed, fill, stroke = p[2], p[5], p[6], p[7]
                q = c.beginPath(); q.moveTo(pts[0][0] * K, pts[0][1] * K)
                for a, b in pts[1:]:
                    q.lineTo(a * K, b * K)
                if closed:
                    q.close()
                if fill is not None:
                    c.setFillColorRGB(*fill)
                c.drawPath(q, stroke=int(stroke), fill=int(fill is not None))
        c.showPage()

    def to_dxf(self, path):
        import ezdxf
        from ezdxf.enums import TextEntityAlignment as TA
        d = ezdxf.new("R2010", setup=False); d.units = ezdxf.units.MM; d.header["$LTSCALE"] = 1.0; d.header["$MEASUREMENT"] = 1
        d.styles.add("DWG", font="LiberationSans-Regular.ttf"); d.styles.add("DWGB", font="LiberationSans-Bold.ttf")
        for n, (pen, dash, col, aci, _) in LAYERS.items():
            lt = "CONTINUOUS"
            if dash:
                lt = "D_" + n; pat = [sum(dash)] + [v if i % 2 == 0 else -v for i, v in enumerate(dash)]; d.linetypes.add(lt, pattern=pat, description=n)
            lay = d.layers.add(n, color=aci, linetype=lt); lay.dxf.lineweight = min([13, 18, 25, 35, 50, 70], key=lambda v: abs(v - pen * 100))
        ms = d.modelspace()
        for p in self.prims:
            kind, layer = p[0], p[1]; at = {"layer": layer}; rgb = p[3]
            if rgb and max(rgb) > 0.35:
                at["true_color"] = ezdxf.colors.rgb2int(tuple(int(255 * v) for v in rgb))
            if kind == "line":
                a = p[2]; ms.add_line(a[:2], a[2:], dxfattribs=at)
            elif kind == "arc":
                cx, cy, r, a0, a1 = p[2]
                ms.add_circle((cx, cy), r, dxfattribs=at) if a1 - a0 > 359.99 else ms.add_arc((cx, cy), r, a0, a1, dxfattribs=at)
            elif kind == "poly":
                pts, closed, fill, stroke = p[2], p[5], p[6], p[7]
                if fill is not None and fill != (1, 1, 1):
                    h = ms.add_hatch(color=7, dxfattribs={"layer": layer}); h.paths.add_polyline_path(pts, is_closed=True)
                    if max(fill) > 0.05:
                        h.rgb = tuple(int(255 * v) for v in fill)
                if stroke:
                    ms.add_lwpolyline(pts, close=closed, dxfattribs=at)
            else:
                x, y, s, h, al, rot, b = p[2]
                t = ms.add_text(s, height=h, rotation=rot, dxfattribs={**at, "style": "DWGB" if b else "DWG"})
                t.set_placement((x, y), align={"l": TA.LEFT, "c": TA.CENTER, "r": TA.RIGHT}[al])
        d.saveas(path)
