"""Wiring sheets: schematic (blocks, pins, wires; routed square, crossings drawn as jumps), pin tables, and wire lanes over the drone in grey.

blocks: [dict(id="FC", title="Flight controller", sub="MicoAir743 V2", at=(x, y, w, h) in paper mm, lower-left corner,
              pins=dict(L=[pin, ...], R=[...], T=[...], B=[...]))]      pin = (key, "text") or (key, "text", position mm from the block's lower-left corner) ;
              a string "GPS" in a list starts a connector: the pins after it get a frame with that caption; None ends it.
wires:  [dict(a="FC.TX1", b="PI.10", col="yellow", awg="28", n=1, label="", mm=None)]     n > 1 draws one line with a stroke and the number of conductors.
from_harness(W) turns harness.wires() into lanes; pin_rows(harness.pins()) into table rows.
"""
import heapq, math
import numpy as np
from shapely.geometry import LineString, box as sbox
from shapely.ops import unary_union
from dwg_core import Sheet, tw, wrap, FX0, FY0, FX1, FY1, TBX, TBY, TB_H
from dwg_hlr import View, SETS, ls, num, shp

COL = {"red": ((0.85, 0.08, 0.08), "RD"), "black": ((0.05, 0.05, 0.05), "BK"), "yellow": ((0.95, 0.75, 0.0), "YE"), "green": ((0.05, 0.6, 0.25), "GN"), "white": ((1, 1, 1), "WH"),
       "blue": ((0.1, 0.35, 0.85), "BU"), "grey": ((0.55, 0.55, 0.55), "GY"), "lilac": ((0.68, 0.5, 0.85), "VT"), "violet": ((0.55, 0.2, 0.75), "VT"), "orange": ((0.95, 0.45, 0.05), "OG"), "brown": ((0.45, 0.25, 0.1), "BN"), "none": ((0.4, 0.4, 0.4), "")}
G = 1.25                                                 # routing grid, mm


def _pins(b):
    """{key: (x, y, side)} and the connector frames of a block."""
    x, y, w, h = b["at"]; out, fr = {}, []
    for side, lst in b["pins"].items():
        L = h if side in "LR" else w; n = sum(1 for p in lst if isinstance(p, tuple)); k = 0; cur = None
        for p in lst:
            if not isinstance(p, tuple):
                cur = [p, side, []] if p else None
                if cur:
                    fr.append(cur)
                continue
            s = p[2] if len(p) > 2 else L * (k + 0.5) / n; s = L - s if side in "LR" and len(p) == 2 else s; k += 1
            q = {"L": (x, y + s), "R": (x + w, y + s), "T": (x + s, y + h), "B": (x + s, y)}[side]
            q = tuple(round(v / G) * G if (side in "LR") == (i == 1) else v for i, v in enumerate(q)); out[p[0]] = (*q, side, p[1])
            if cur:
                cur[2].append(q)
    return out, fr


def wiring_sheet(blocks, wires, title="Wiring diagram", number=None, notes=(), region=None, **k):
    sh = Sheet(title, number, "", "", "", kind="wiring", projection=False, tol=False); sh.dxf = True
    sh.meta.update(material="see wire list", tbnotes=["Diagram, not to scale.", "Lengths: see the wire routes sheet."], units="AWG (wire sizes)")
    P = {}; X0, Y0, X1, Y1 = region or (FX0 + 2, FY0 + 2, FX1 - 2, FY1 - 2); nx, ny = int((X1 - X0) / G) + 1, int((Y1 - Y0) / G) + 1
    gx0, gy0 = math.ceil(X0 / G) * G, math.ceil(Y0 / G) * G; cell = lambda x, y: (int(round((x - gx0) / G)), int(round((y - gy0) / G))); pos = lambda i, j: (gx0 + i * G, gy0 + j * G)
    block = np.zeros((nx, ny), bool); near = np.zeros((nx, ny)); X, Y = np.meshgrid(gx0 + np.arange(nx) * G, gy0 + np.arange(ny) * G, indexing="ij")
    block |= (X > TBX - 3) & (Y < TBY + 3)
    for b in blocks:
        x, y, w, h = b["at"]; block |= (X > x - 2 * G) & (X < x + w + 2 * G) & (Y > y - 2 * G) & (Y < y + h + 2 * G); near += ((X > x - 5) & (X < x + w + 5) & (Y > y - 5) & (Y < y + h + 5)) * 1.0
        pn, fr = _pins(b); b["_p"], b["_f"] = pn, fr
        for key, v in pn.items():
            P[f"{b['id']}.{key}"] = v
    H_, V_ = np.zeros((nx, ny), bool), np.zeros((nx, ny), bool)          # cells already used by horizontal and vertical runs
    D = {"L": (-1, 0), "R": (1, 0), "T": (0, 1), "B": (0, -1)}; routes = []
    for w in wires:
        for e in ("a", "b"):
            if w[e] not in P:
                raise KeyError(f"wire {w['a']} to {w['b']}: no pin {w[e]}")
    pin_cells = {}
    for key, (x, y, s, _) in P.items():                                    # keep the first cells in front of every pin for its own wire
        for q in range(0, 5):
            c = cell(x + D[s][0] * q * G, y + D[s][1] * q * G); pin_cells.setdefault(c, set()).add(key)
    dist = lambda w: abs(P[w["a"]][0] - P[w["b"]][0]) + abs(P[w["a"]][1] - P[w["b"]][1])
    straight = lambda w: (P[w["a"]][1] == P[w["b"]][1] and P[w["a"]][2] in "LR") or (P[w["a"]][0] == P[w["b"]][0] and P[w["a"]][2] in "TB")
    order = sorted(range(len(wires)), key=lambda i: (not straight(wires[i]), dist(wires[i])))
    for i in order:
        w = wires[i]; (xa, ya, sa, _), (xb, yb, sb, _) = P[w["a"]], P[w["b"]]
        st, en = cell(xa + D[sa][0] * 3 * G, ya + D[sa][1] * 3 * G), cell(xb + D[sb][0] * 3 * G, yb + D[sb][1] * 3 * G)
        ds, de = D[sa], (-D[sb][0], -D[sb][1]); path = _astar(st, en, ds, de, block, near, H_, V_, pin_cells, {w["a"], w["b"]})
        if path is None:
            sh.log.append(f"no route for {w['a']} to {w['b']}"); continue
        pts = [(xa, ya)] + [pos(*c) for c in path] + [(xb, yb)]; pts = _corners(_square(pts, sa, sb))
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            (i0, j0), (i1, j1) = cell(x0, y0), cell(x1, y1)
            if abs(y0 - y1) < 1e-6:
                a, b = sorted((max(min(i0, nx - 1), 0), max(min(i1, nx - 1), 0))); H_[a:b + 1, j0] = True
            else:
                a, b = sorted((max(min(j0, ny - 1), 0), max(min(j1, ny - 1), 0))); V_[i0, a:b + 1] = True
        routes.append((i, pts))
    vert = [((x0, *sorted((y0, y1))), i) for i, p in routes for (x0, y0), (x1, y1) in zip(p, p[1:]) if abs(x0 - x1) < 1e-6]
    ncross = 0; labels = []
    for i, pts in routes:                                                    # horizontal runs jump over vertical ones
        w = wires[i]; rgb = COL[w.get("col", "none")][0]; thick = 1.0 if str(w.get("awg", "28")).split()[0] in ("12", "14", "16") else 0.7
        segs = []
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            if abs(y0 - y1) < 1e-6:
                s = 1 if x1 > x0 else -1; xs = sorted([v[0] for v, k_ in vert if k_ != i and v[1] + 0.3 < y0 < v[2] - 0.3 and min(x0, x1) + 0.3 < v[0] < max(x0, x1) - 0.3], reverse=s < 0); ncross += len(xs)
                segs.append((x0, y0))
                for x in xs:
                    t = np.radians(np.linspace(180, 0, 13)); segs += [(x + s * 1.1 * math.cos(a), y0 + 1.1 * math.sin(a)) for a in t]
            else:
                segs.append((x0, y0))
        segs.append(pts[-1])
        if sum(rgb) > 2.6 or (rgb[0] > 0.9 and rgb[1] > 0.7):
            sh.poly(segs, "THIN", w=thick + 0.35, rgb=(0, 0, 0), reg=False)
        sh.poly(segs, "MEDIUM", rgb=rgb, w=thick)
        n = w.get("n", 1); code = COL[w.get("col", "none")][1]
        L = sorted(((abs(x1 - x0) + abs(y1 - y0), (x0, y0), (x1, y1)) for (x0, y0), (x1, y1) in zip(pts, pts[1:])), key=lambda q: -q[0])
        lab = w.get("label") or ""
        if n > 1:
            _, a, b = L[0]; m = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2); sh.line(m[0] - 1.3, m[1] - 1.3, m[0] + 1.3, m[1] + 1.3, "MEDIUM", tag="tick"); hz = abs(a[1] - b[1]) < 1e-6
            sh.text(m[0] + (0 if hz else 1.8), m[1] + (1.8 if hz else -1.0), str(n), 2.0, "c" if hz else "l")
        if code or lab:
            labels.append((L, lab or code, 2.5 if lab else 2.0))
    for q in labels:                                                        # after all wires, so that no wire runs through a label
        _place_label(sh, *q)
    sh.crossings = ncross
    for b in blocks:
        _block(sh, b)
    y = FY0 + 3 + sum(len(wrap(n, TBX - FX0 - 14, 2.5)) for n in notes) * 4.2
    used = [q for q in COL.items() if any(w.get("col") == q[0] for w in wires)]
    x = FX0 + 5; yl = y + 6; sh.text(x, yl, "WIRE COLOURS", 2.5, bold=True); x += 32; seen = set()
    for c, (rgb, code) in used:
        if not code or code in seen:
            continue
        seen.add(code); sh.rect(x, yl - 0.3, x + 5, yl + 2.6, "THIN", fill=rgb); sh.text(x + 6.2, yl, f"{code} {c}", 2.5); x += 9.6 + tw(f"{code} {c}", 2.5)
    for k_, n in enumerate(notes):
        for m, ln in enumerate(wrap(f"{k_ + 1}. {n}", TBX - FX0 - 14, 2.5)):
            sh.text(FX0 + 5 + (3.6 if m else 0), y, ln, 2.5); y -= 4.2
    return sh


def _place_label(sh, L, s, h):
    best = None
    for ln, a, b in L:
        hz = abs(a[1] - b[1]) < 1e-6; w = tw(s, h)
        if ln < w + 2:
            continue
        for f in np.linspace(0.12, 0.88, 15):
            x, y = a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
            p = (x, y + 0.8, 0) if hz else (x - 0.8, y, 90); bx = sh.tbox(p[0], p[1], s, h, "c", p[2], pad=0.05); sc = 100 * sh.text_hits(bx) + 40 * sh.hits(bx) + abs(f - 0.3) * 4 + (0 if hz else 6) - ln * 0.05
            if best is None or sc < best[0]:
                best = (sc, p)
    if best is None:
        sh.log.append(f"no room for label '{s}'"); return
    sh.text(best[1][0], best[1][1], s, h, "c", best[1][2], halo=False)


def _square(pts, sa, sb):
    """The pins may sit off the grid by a fraction: bend the first and last leg onto the pin's own line."""
    p = [list(q) for q in pts]
    for idx, s in ((0, sa), (-1, sb)):
        ax = 1 if s in "LR" else 0; v = p[idx][ax]; k = 1 if idx == 0 else -2; g = p[k][ax]; st = 1 if idx == 0 else -1
        while 0 <= (k if k >= 0 else len(p) + k) < len(p) and abs(p[k][ax] - g) < 1e-6:
            p[k][ax] = v; k += st
            if abs(k) > len(p) or k == len(p):
                break
    return [tuple(q) for q in p]


def _corners(pts):
    out = [pts[0]]
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        if abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])) > 1e-6:
            out.append(b)
    return out + [pts[-1]]


def _astar(st, en, ds, de, block, near, H_, V_, pin_cells, own, limit=400000):
    nx, ny = block.shape; best = {}; q = [(0, 0, st, ds, None)]; back = {}; n = 0
    free = lambda c: 0 <= c[0] < nx and 0 <= c[1] < ny and (not block[c] or c in (st, en)) and not (pin_cells.get(c, own) - own and c not in (st, en))
    while q:
        f, g, c, d, prev = heapq.heappop(q)
        if (c, d) in best:
            continue
        best[(c, d)] = g; back[(c, d)] = prev; n += 1
        if c == en and d == de:
            out = []; k = (c, d)
            while k:
                out.append(k[0]); k = back[k]
            return out[::-1]
        if n > limit:
            return None
        for e in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            if (e[0] == -d[0] and e[1] == -d[1]):
                continue
            z = (c[0] + e[0], c[1] + e[1])
            if not free(z) or (z, e) in best:
                continue
            turn = e != d; same = H_ if e[0] else V_; other = V_ if e[0] else H_
            if same[z] or same[c] and turn or (turn and other[c]):          # no two wires on one line, no corner on a wire
                continue
            cost = 1 + 6 * turn + (14 if other[z] else 0) + 0.4 * near[z]
            for s in (-1, 1):                                                # keep 2.5 mm between parallel wires
                m = (z[0] + (0 if e[0] else s), z[1] + (s if e[0] else 0))
                if 0 <= m[0] < nx and 0 <= m[1] < ny and same[m]:
                    cost += 8
            h = abs(z[0] - en[0]) + abs(z[1] - en[1]); heapq.heappush(q, (g + cost + h, g + cost, z, e, (c, d)))
    return None


def _block(sh, b):
    x, y, w, h = b["at"]; sh.rect(x, y, x + w, y + h, "VISIBLE"); m = {"L": 0.0, "R": 0.0, "T": 0.0, "B": 0.0}
    for key, (px, py, s, t) in b["_p"].items():
        sh.circle(px, py, 0.55, "THIN", fill=(0, 0, 0)); W = tw(t, 2.5) + 2.2; m[s] = max(m[s], W)
        if s in "LR":
            sh.text(px + (2 if s == "L" else -2), py - 1.25, t, 2.5, "l" if s == "L" else "r")
        else:
            sh.text(px + 1.25, py + (-2 if s == "T" else 2), t, 2.5, "r" if s == "T" else "l", 90)
    for cap, s, ps in b["_f"]:
        if s in "LR":
            ys = [p[1] for p in ps]; g = max(2.2, (tw(cap, 2.0) + 1.6 - max(ys) + min(ys)) / 2); y0, y1 = min(ys) - g, max(ys) + g; xa = x if s == "L" else x + w; d = 1 if s == "L" else -1; W = m[s] + 1; xc = xa + d * (W + 4.0)
            sh.rect(min(xa, xc), y0, max(xa, xc), y1, "THIN"); sh.line(xa + d * W, y0, xa + d * W, y1, "THIN"); sh.text(xa + d * (W + 2) + 1.0, (y0 + y1) / 2, cap, 2.0, "c", 90)
        else:
            xs = [p[0] for p in ps]; g = max(2.2, (tw(cap, 2.0) + 1.6 - max(xs) + min(xs)) / 2); x0, x1 = min(xs) - g, max(xs) + g; ya = y + h if s == "T" else y; d = -1 if s == "T" else 1; W = m[s] + 1; yc = ya + d * (W + 4)
            sh.rect(x0, min(ya, yc), x1, max(ya, yc), "THIN"); sh.line(x0, ya + d * W, x1, ya + d * W, "THIN"); sh.text((x0 + x1) / 2, ya + d * (W + 2) - 1.0, cap, 2.0, "c")
    f = lambda s: m[s] + (5.5 if any(q[1] == s for q in b["_f"]) else 0)
    cx = (x + f("L") + x + w - f("R")) / 2; cy = (y + f("B") + y + h - f("T")) / 2; room = w - f("L") - f("R") - 2
    T = wrap(b["title"], room, 3.0, True); S = [q for z in ([b["sub"]] if isinstance(b.get("sub"), str) else b.get("sub") or []) for q in wrap(z, room, 2.5)]
    tot = len(T) * 4.8 + len(S) * 4.0; yy = cy + tot / 2 - 3.6
    for ln in T:
        sh.text(cx, yy, ln, 3.0, "c", bold=True); yy -= 4.8
    for ln in S:
        sh.text(cx, yy + 0.4, ln, 2.5, "c"); yy -= 4.0
    sh.reserve(x, y, x + w, y + h)


# ------------------------------------------------------------------ pin tables
def pin_rows(T):
    """harness.pins() -> {connector: rows}."""
    out = {}
    for r in T:
        out.setdefault(r["wire"], []).append([r["from_"], r["to"], r["signal"], r["colour"], r.get("note", "")])
    return out


def pin_sheet(groups, title="Connector and pin tables", number=None):
    """groups = {name: [[from, to, signal, colour, note], ...]}; as many columns of tables as fit. Returns one sheet."""
    sh = Sheet(title, number, "", "", "", kind="table", projection=False, tol=False); sh.dxf = True; sh.meta.update(material="see wire list", tbnotes=["Colours: check against the plug", "in hand before connecting."], units="-")
    x, y = FX0 + 4, FY1 - 4; cw = 191
    cols = [("From", "l", 45), ("To", "l", 47), ("Signal", "l", 34), ("Colour", "l", 26), ("Note", "l", 37)]
    for name, rows in groups.items():
        w, h = sh.table_dims(cols, rows, title="x"); low = FY0 + 3 if x < 100 else TBY + 4
        if y - h < low:
            x += cw + 2; y = FY1 - 4; low = TBY + 4
        if y - h < low or x > 300:
            sh.log.append(f"pin table '{name}' does not fit: use a second pin sheet")
        sh.table(x, y, cols, rows, title=name.upper()); y -= h + 5
    return sh


# ------------------------------------------------------------------ wire lanes over the drone
def from_harness(W, ribbon=None):
    """harness.wires() -> lanes. Centre lines come from the swept solids; ribbon = points of the camera cable's middle line."""
    out = []
    for w in W:
        ln = [np.array([p.toTuple() for p in s.centre_line.positions(np.linspace(0, 1, 60))]) for s, _ in w["pieces"] if hasattr(s, "centre_line")]; d = [2 * s.radius for s, _ in w["pieces"] if hasattr(s, "centre_line")]
        if not ln and "ribbon" in w["name"].lower() and ribbon is not None:
            ln, d = [np.array(ribbon, float)], [16.0]
        if ln:
            out.append(dict(id=w["lane"], name=w["name"], rgb=tuple(w["rgb"]), lines=ln, ds=d, d=max(d), mm=w["length_mm"], cut=w.get("cut_mm"), spec=f"{w['conductors']} x {w['gauge']}"))
    return out


LANE_RGB = {"P1": (0.85, 0.08, 0.08), "P2": (0.95, 0.5, 0.05), "P3": (0.75, 0.1, 0.55), "S1": (0.1, 0.4, 0.85), "S2": (0.0, 0.6, 0.6), "S3": (0.2, 0.6, 0.15), "S4": (0.5, 0.3, 0.75), "stack": (0.45, 0.45, 0.45)}


def _clip(p, win):
    g = ls(p).intersection(win); return [q for q in (g.geoms if hasattr(g, "geoms") else [g]) if q.geom_type == "LineString" and q.length > 0.05]


def route_sheet(items, lanes, title="Wire lanes", number=None, half=40.0, hide=("Propeller", "Motor ", "Battery strap"), hide_top=("Battery", "Remote", "Top plate"), scale=1.0, notes=()):
    """Side view above, view from above below it, body only (cut at |y| = half). hide_top: items left out of the view from above, so that the lanes underneath show."""
    from dwg_dims import leader
    sh = Sheet(title, number, f"{num(scale)}:1" if scale >= 1 else f"1:{num(1 / scale)}", "see wire list", "", kind="route"); sh.dxf = True
    pick = lambda out: [s for it in items if not it["name"].startswith(tuple(out)) for s in it["shapes"]]
    S = {"top": ((0, 0, 1), (1, 0, 0)), "side": SETS["side"]["front"]}; A = np.concatenate([q for l in lanes for q in l["lines"]])
    vs = {"side": View("side", pick(hide), *S["side"]), "top": View("top", pick([*hide, *hide_top]), *S["top"])}
    x0 = min(vs["side"].bb[0], A[:, 0].min() - 3); x1 = max(vs["side"].bb[2], A[:, 0].max() + 3)
    vs["side"].bb = (x0, vs["side"].bb[1], x1, vs["side"].bb[3]); vs["top"].bb = (x0, -half, x1, half); Hh = (x1 - x0) * scale
    # third angle: the view from above stands over the side view
    ys = TBY + 13; xs = FX0 + 5; room = FY1 - 4 - (ys + vs['side'].h * scale + 13)
    if 2 * half * scale > room:
        half = room / 2 / scale; vs['top'].bb = (x0, -half, x1, half)
    vs["side"].place(xs, ys, scale); vs["top"].place(xs, ys + vs["side"].h * scale + 13, scale)
    for k, v in vs.items():
        win = sbox(v.bb[0] - 0.5, v.bb[1] - (0.5 if k == 'side' else 0), v.bb[2] + 0.5, v.bb[3] + (0.5 if k == 'side' else 0)); e = v.edges()
        for p in e["V"]:
            for q in _clip(p, win):
                sh.poly([(v.ox + a * v.s, v.oy + b * v.s) for a, b in q.coords], "GREY")
        bx = v.box()
        if k == "top":
            for yy in (bx[1], bx[3]):                                       # long break lines where the arms go on
                pts = [(bx[0], yy)]
                for xx in np.arange(bx[0] + 30, bx[2] - 10, 60):
                    pts += [(xx, yy), (xx + 1.2, yy + 2.5), (xx + 3.0, yy - 2.5), (xx + 4.2, yy)]
                sh.poly(pts + [(bx[2], yy)], "THIN")
        for l in sorted(lanes, key=lambda l: np.mean(np.concatenate(l["lines"])[:, 2 if k == "top" else 1]) * (1 if k == "top" else -1)):
            rgb = LANE_RGB.get(l["id"], l["rgb"])
            for q, dq in zip(l["lines"], l.get("ds") or [l["d"]] * len(l["lines"])):
                wd = dq if dq < 8 or k == "top" else 0.6
                pr = np.array([v.Q(p) for p in q]); g = LineString(pr).intersection(win) if len(pr) > 1 else None
                for z in ([] if g is None else g.geoms if hasattr(g, "geoms") else [g]):
                    if z.geom_type == "LineString" and z.length > 0.5:
                        pp = [(v.ox + a_ * v.s, v.oy + b_ * v.s) for a_, b_ in z.simplify(0.03).coords]
                        if wd >= 8:
                            u = unary_union([LineString(t).buffer(wd / 2 * scale, cap_style="flat") for t in zip(pp, pp[1:]) if math.dist(*t) > 0.3])
                            for o in (u.geoms if hasattr(u, "geoms") else [u]):
                                sh.poly(list(o.exterior.coords)[:-1], "MEDIUM", closed=True, rgb=rgb, w=0.4)
                        else:
                            sh.poly(pp, "MEDIUM", rgb=rgb, w=max(0.5, min(wd * scale, 2.2)))
        sh.reserve(*bx)
    for k, v in vs.items():
        b = v.box(); sh.text((b[0] + b[2]) / 2, b[1] - 7.5, {"top": "TOP VIEW (nose to the right; battery and top plate left out)", "side": "RIGHT SIDE OF DRONE"}[k], 2.5, "c", bold=True)
    y = FY0 + 3 + sum(len(wrap(n, TBX - FX0 - 14, 2.5)) for n in notes) * 4.2; top = y
    for i, n in enumerate(notes):
        for j, t in enumerate(wrap(f"{i + 1}. {n}", TBX - FX0 - 14, 2.5)):
            y -= 4.2; sh.text(FX0 + 5 + (3.5 if j else 0), y + 1.2, t, 2.5)
    if notes:
        sh.reserve(FX0, FY0, TBX - 2, top + 1)
    groups = {}
    for l in lanes:
        groups.setdefault(l["id"], []).append(l)
    length = lambda gl: " / ".join(sorted({f"{l['mm']:.0f}" for l in gl}, key=float)) if len({round(l['mm']) for l in gl}) == 2 else f"{max(l['mm'] for l in gl):.0f}"
    for gid, gl in groups.items():                                          # the lane's name, once in each view where the lane is long enough to point at
        for k, v in vs.items():
            q = max((z for l in gl for z in l["lines"]), key=lambda z: np.linalg.norm(np.diff([v.Q(p) for p in z], axis=0), axis=1).sum()); c = [v.P(p) for p in q]; b = v.box(); L = LineString(c)
            L = L.intersection(sbox(*b)); L = max(L.geoms, key=lambda z: z.length) if hasattr(L, "geoms") else L
            if L.is_empty or L.length < 8:
                continue
            T = [np.array(L.interpolate(f, normalized=True).coords[0]) for f in (0.15, 0.3, 0.5, 0.7, 0.85)]
            if k == "top":
                leader(sh, T, f"{gid}  {length(gl)} mm", None, h=3.0, dot=True, lens=(6, 9, 12, 16, 20, 25, 31, 38, 46), region=(FX0 + 1, b[1] - 3, xs + Hh + 20, FY1 - 1))
            else:
                leader(sh, T, gid, None, h=3.0, dot=True, circle=True, lens=(9, 12, 16, 20, 25, 31, 38, 46), region=(FX0 + 1, b[1] - 1, xs + Hh + 14, b[3] + 5))
    cols = [("Lane", "c", 11), ("Wire", "l", 35), ("Size", "l", 24), ("Path mm", "r", 14), ("Cut mm", "r", 13)]
    rows = [[l["id"], l["name"], l["spec"], f"{l['mm']:.0f}", l["cut"] if isinstance(l.get("cut"), str) else f"{l['cut']:.0f}" if l.get("cut") else "-"] for l in lanes]
    for hs in (2.5, 2.3, 2.1):
        w, h = sh.table_dims(cols, rows, hs); pos = sh.free(w, h, "tr", 1.5) or sh.free(w, h, "bl", 2)
        if pos:
            break
    if pos:
        sh.table(pos[0], pos[1] + h, cols, rows, hs)
    else:
        sh.log.append("no room for the lane table: give fewer lanes or put it on the pin sheet"); sh.lane_table = (cols, rows)
    return sh


# ------------------------------------------------------------------ placeholders (from HQ_4_full_system_wiring.png and BRIEF.md) until harness.py is final
def placeholder_wiring():
    esc = ["Curr", "Tlm", "M4", "M3", "M2", "M1", "VBAT", "GND"]; ex = [20 + 7.5 * i for i in range(8)]
    B = [
        dict(id="GPS", title="GPS + compass", sub="MicoAir M10G-5883", at=(26, 226, 52, 40), pins=dict(R=["6-pin"] + [(k, k, 36.25 - 6.25 * i) for i, k in enumerate(("GND", "5V", "RX", "TX", "SCL", "SDA"))])),
        dict(id="RXR", title="Receiver", sub="RadioMaster XR1", at=(26, 186, 52, 27.5), pins=dict(R=["pads"] + [(k, k, 23.75 - 6.25 * i) for i, k in enumerate(("GND", "5V", "RX", "TX"))])),
        dict(id="FC", title="Flight controller", sub="MicoAir743 V2, ArduPilot", at=(118, 178, 80, 92.5), pins=dict(
            L=["GPS"] + [(k, k, 84.25 - 6.25 * i) for i, k in enumerate(("G3", "5V3", "TX3", "RX3", "SCL", "SDA"))] + [None, "SBUS"] + [(k, k, 31.75 - 6.25 * i) for i, k in enumerate(("G6", "5V6", "TX6", "RX6"))],
            R=["UART1"] + [(k, t, 78 - 6.25 * i) for i, (k, t) in enumerate((("G1", "GND"), ("TX1", "TX1"), ("RX1", "RX1"), ("5V1", "5V (empty)")))],
            B=["ESC"] + [(k, k, x) for k, x in zip(esc, ex)])),
        dict(id="ESC", title="4-in-1 ESC", sub="MicoAir 55 A, AM32", at=(118, 98, 80, 52.5), pins=dict(
            T=["8-pin"] + [(k, k, x) for k, x in zip(esc, ex)], L=[("+", "tab +", 40.75), ("-", "tab -", 34.5), ("c+", "tab +", 19.5), ("c-", "tab -", 13.25)], R=[("b+", "tab +", 23.25), ("b-", "tab -", 17)],
            B=[("FL", "FL", 10), ("FR", "FR", 30), ("RL", "RL", 50), ("RR", "RR", 70)])),
        dict(id="BAT", title="Battery", sub="CNHL Black 6S", at=(26, 126, 42, 20), pins=dict(R=["XT60"] + [("+", "+", 12.75), ("-", "-", 6.5)])),
        dict(id="CAP", title="Capacitor", sub="470 uF", at=(26, 102, 42, 18), pins=dict(R=[("+", "+", 15.5), ("-", "- stripe", 9.25)])),
        *[dict(id="M" + k, title=k, sub="motor", at=(118 + 1 + 20 * i, 68, 18, 14), pins=dict(T=[("p", "", 9)])) for i, k in enumerate(("FL", "FR", "RL", "RR"))],
        dict(id="PI", title="Raspberry Pi 5", sub="AI HAT+ 2 on top", at=(252, 178, 86, 92.5), pins=dict(
            L=["header"] + [("6", "6 GND", 78), ("10", "10 RXD0", 71.75), ("8", "8 TXD0", 65.5)], R=["CAM", ("cam", "22-way", 78), None, "header"] + [("4", "4 5V", 40), ("30", "30 GND", 33.75), ("33", "33 RXD4", 27.5), ("32", "32 TXD4", 21.25)],
            B=["USB-C", ("VBUS", "VBUS", 40), ("GND", "GND", 48)])),
        dict(id="CAM", title="Camera", sub="IMX219", at=(362, 244, 42, 24), pins=dict(L=[("c", "15-way", 12)])),
        dict(id="RAD", title="Radar", sub="LD2450", at=(362, 191.5, 42, 34), pins=dict(L=["ZH 1.5"] + [(k, k, 26.5 - 6.25 * i) for i, k in enumerate(("5V", "GND", "TX", "RX"))])),
        dict(id="BEC", title="5 V converter", sub="Matek BEC12S-PRO", at=(252, 98, 86, 40), pins=dict(L=[("IN", "IN", 23.25), ("G", "G", 17)], T=[("OUT", "OUT", 40), ("GO", "G", 48)])),
    ]
    w = lambda a, b, col, awg="28", **k: dict(a=a, b=b, col=col, awg=awg, **k)
    W = [w("BAT.+", "ESC.+", "red", "12", label="12 AWG"), w("BAT.-", "ESC.-", "black", "12", label="12 AWG"), w("CAP.+", "ESC.c+", "none", "20", label="own leg"), w("CAP.-", "ESC.c-", "none", "20", label="own leg"),
         *[w(f"ESC.{k}", f"M{k}.p", "black", "18", n=3) for k in ("FL", "FR", "RL", "RR")],
         *[w(f"FC.{k}", f"ESC.{k}", "red" if k == "VBAT" else "black" if k == "GND" else "lilac") for k in esc],
         *[w(f"GPS.{a}", f"FC.{b}", c) for a, b, c in (("GND", "G3", "black"), ("5V", "5V3", "red"), ("RX", "TX3", "yellow"), ("TX", "RX3", "green"), ("SCL", "SCL", "blue"), ("SDA", "SDA", "white"))],
         *[w(f"RXR.{a}", f"FC.{b}", c) for a, b, c in (("GND", "G6", "black"), ("5V", "5V6", "red"), ("RX", "TX6", "yellow"), ("TX", "RX6", "green"))],
         w("FC.G1", "PI.6", "black"), w("FC.TX1", "PI.10", "yellow"), w("FC.RX1", "PI.8", "green"),
         w("ESC.b+", "BEC.IN", "red", "20", label="20 AWG"), w("ESC.b-", "BEC.G", "black", "20", label="20 AWG"), w("BEC.OUT", "PI.VBUS", "red", "20"), w("BEC.GO", "PI.GND", "black", "20"),
         w("PI.cam", "CAM.c", "white", "flat", n=22), *[w(f"PI.{a}", f"RAD.{b}", c) for a, b, c in (("4", "5V", "red"), ("30", "GND", "black"), ("33", "TX", "yellow"), ("32", "RX", "green"))]]
    return dict(blocks=B, wires=W, notes=["Wires without a size are 28 AWG. Motor leads: 3 x 18 AWG each, any order (swap two to reverse). A stroke with a number = that many conductors in one cable.",
                                          "All points marked tab + are the same solder tab on the ESC, and all tab - likewise. XT60 between battery and ESC.",
                                          "Never connect the flight controller's 5 V to the Pi: that position of the UART1 plug stays empty.",
                                          "Converter to Pi: one USB-C cable. Measure 5.0 to 5.2 V at its plug before connecting the Pi."])


def placeholder_lanes():
    L = lambda i, name, spec, d, *lines: dict(id=i, name=name, spec=spec, d=d, rgb=(0, 0, 0), lines=[np.array(q, float) for q in lines], mm=max(np.linalg.norm(np.diff(np.array(q, float), axis=0), axis=1).sum() for q in lines), cut=None)
    return [L("P1", "Battery pair", "2 x 12 AWG", 3.9, [(-18, 4, 18), (-55, 2, 18), (-66, 2, 12), (-112, 2, 12), (-130, 2, 28)], [(-18, -4, 18), (-55, -2, 18), (-66, -2, 12), (-112, -2, 12), (-130, -2, 28)]),
            L("P2", "Motor wires", "3 x 18 AWG", 2.2, *[[(x0, s * 21, 17), (x0, s * 31, 15), (x1, s * y1, 11), (x2, s * y2, 11)] for s in (1, -1) for x0, x1, y1, x2, y2 in ((17, 36, 42, 52, 118), (-9, -40, 42, -125, 112))]),
            L("P3", "Converter output", "USB-C cable", 4.0, [(-58, -14, 20), (-50, -26, 27), (5, -26, 27), (12, -28, 40), (15.5, -31, 53)]),
            L("S1", "Serial link and radar", "3 x 28 AWG", 2.5, [(-16, -1.7, 27), (-19, 8, 27), (-14, 22, 27), (14, 24, 28), (19, 31, 34), (19, 31, 66), (22, 25, 74)]),
            L("S2", "GPS lead", "6 x 28 AWG", 3.0, [(-16, 7.5, 27), (-30, 12, 28), (-108, 12, 28), (-112, 17, 42), (-125, 11, 78), (-126, 6, 98)]),
            L("S3", "Receiver lead", "4 x 28 AWG", 2.0, [(-16, -9, 28), (-24, -4, 29), (-40, 6, 29), (-78, 12, 20), (-84, 11, 8)]),
            L("S4", "Camera ribbon", "16 mm flat", 16.0, [(103, -15, 14), (98, -15, 12), (100, -15, 34), (96, -16, 62), (56, -16, 66), (55.5, -16, 57)])]
