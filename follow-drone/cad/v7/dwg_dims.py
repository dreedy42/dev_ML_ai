"""Dimensions. Each helper makes a small record; layout() turns the records of one view into dimension lines, in tiers outside the view, short
ones inside. The printed value is always measured between the projected 3D points, never typed. Used through drawings.py."""
import math
import numpy as np
from shapely.geometry import LineString, Point, box as sbox
from dwg_core import tw, FX0, FY0, FX1, FY1, TBX, TBY
from dwg_hlr import num

TH, ARW, T0, TS, GAP, EXT = 3.0, 3.0, 8.0, 7.0, 1.0, 1.8        # text height, arrow, first tier, tier step, gap at the part, overshoot


def H(view, a, b, side="bottom", pre="", suf="", dec=1): return dict(k="lin", view=view, ax=0, a=a, b=b, side=side, pre=pre, suf=suf, dec=dec)
def V(view, a, b, side="left", pre="", suf="", dec=1): return dict(k="lin", view=view, ax=1, a=a, b=b, side=side, pre=pre, suf=suf, dec=dec)
def AL(view, a, b, off=8.0, pre="", suf="", dec=1): return dict(k="al", view=view, a=a, b=b, off=off, pre=pre, suf=suf, dec=dec)
def ANG(view, apex, p, ref="v", r=14.0, suf=""): return dict(k="ang", view=view, c=apex, a=p, ref=ref, r=r, suf=suf)
def LEAD(view, p, text, **k): return dict(k="lead", view=view, a=p, text=text, opt=k)
def RAD(view, fillet, n=0, suf=""): return dict(k="rad", view=view, f=fillet, n=n, suf=suf)
def HOLE(view, holes, text=None): return dict(k="hole", view=view, h=holes if isinstance(holes, (list, tuple)) else [holes], text=text)
def ORD(view, datum, pts, ax="h", side="bottom"): return dict(k="ord", view=view, d=datum, pts=pts, ax=0 if ax == "h" else 1, side=side)


def value(v, q):
    d = abs(v.Q(q["a"])[q["ax"]] - v.Q(q["b"])[q["ax"]]) if q["k"] == "lin" else float(np.hypot(*(v.Q(q["a"]) - v.Q(q["b"]))))
    return q["pre"] + num(d, q["dec"]) + q["suf"]


def tiers(v, ds, scale):
    """{side: [(record, tier, lo, hi, text side)]} for a scale."""
    out = {}
    for side in ("bottom", "top", "left", "right"):
        it = []
        for q in ds:
            if q["k"] == "lin" and q["side"] == side:
                lo, hi = sorted((v.Q(q["a"])[q["ax"]] * scale, v.Q(q["b"])[q["ax"]] * scale)); w = tw(value(v, q), TH)
                where = "in" if hi - lo >= w + 1.6 else ("lo" if q.get("flip") else "hi"); e = w + ARW + 3
                it.append([q, 0, lo, hi, where, lo - (e if where == "lo" else 0), hi + (e if where == "hi" else 0)])
            if q["k"] == "ord" and q["side"] == side:
                it.append([q, 0, -1e6, 1e6, "ord", -1e6, 1e6])
        it.sort(key=lambda t: (t[4] == "ord", t[3] - t[2])); done = []
        for t in it:
            t[1] = max([1 + d[1] for d in done if d[5] < t[6] - 0.05 and t[5] < d[6] - 0.05], default=0); done.append(t)
        if done:
            out[side] = done
    return out


def margin(v, ds, scale, side, pads):
    t = tiers(v, ds, scale).get(side)
    m = pads.get(side, 0.0)
    return m + (T0 + TS * max(q[1] for q in t) + (TH + 1.5 if side in ("top", "left") else 1.5) + (9 if any(q[4] == "ord" for q in t) else 0) if t else 5.0)


def layout(sh, v, ds, pads, text_done=None):
    x0, y0, x1, y1 = v.box(); sg = {"bottom": -1, "left": -1, "top": 1, "right": 1}
    for side, its in tiers(v, ds, v.s).items():
        base = {"bottom": y0, "top": y1, "left": x0, "right": x1}[side]; s = sg[side]
        for q, t, _, _, where, _, _ in its:
            off = base + s * (T0 + TS * t + pads.get(side, 0.0))
            if q["k"] == "ord":
                ordinate(sh, v, q, off, s); continue
            linear(sh, v.P(q["a"]), v.P(q["b"]), q["ax"], off, value(v, q), where)
    for q in ds:
        if q["k"] == "al":
            aligned(sh, v.P(q["a"]), v.P(q["b"]), q["off"], value(v, q))
    late = [q for q in ds if q["k"] in ("ang", "lead", "rad", "hole")]
    for q in sorted(late, key=lambda q: ["ang", "rad", "hole", "lead"].index(q["k"])):
        if q["k"] == "ang":
            angle(sh, v, q)
        elif q["k"] == "lead":
            leader(sh, v.P(q["a"]), q["text"], v.box(), **q["opt"])
        elif q["k"] == "rad":
            r, p, c = q["f"]; leader(sh, v.P(p), (f"{q['n']}x " if q["n"] else "") + f"R{num(r)}" + q["suf"], v.box())
        else:
            h = q["h"][0]; n = len(q["h"]); s = q["text"] or (f"{n}x " if n > 1 else "") + h.text() + ("\n" + h.steps() if h.steps() else "")
            leader(sh, [v.P(z.pos) for z in q["h"]], s, v.box(), r=h.d / 2 * v.s, slot=(v.Q(np.array(h.slot_dir)) * (h.slot - h.d) / 2 * v.s) if h.slot else None)


def linear(sh, a, b, ax, off, txt, where="in"):
    """Dimension line at paper coordinate off; ax 0 = horizontal, 1 = vertical."""
    if a[ax] > b[ax]:
        a, b = b, a
    pt = (lambda u, w: (u, w)) if ax == 0 else (lambda u, w: (w, u)); o = 1 - ax
    for p in (a, b):
        d = math.copysign(1, off - p[o])
        if abs(off - p[o]) > GAP:
            sh.line(*pt(p[ax], p[o] + d * GAP), *pt(p[ax], off + d * EXT), "DIM", tag="ext")
    lo, hi = a[ax], b[ax]; L = hi - lo; w = tw(txt, TH); rot = 0 if ax == 0 else 90; ang = 0 if ax == 0 else 90
    up = 1.0 if ax == 0 else -1.0                                   # text stands above the line, or left of a vertical one
    inside = L >= 2 * ARW + 1.5
    if inside:
        sh.line(*pt(lo, off), *pt(hi, off), "DIM"); sh.arrow(*pt(lo, off), ang + 180, ARW); sh.arrow(*pt(hi, off), ang, ARW)
    else:
        sh.arrow(*pt(lo, off), ang, ARW); sh.arrow(*pt(hi, off), ang + 180, ARW)
        sh.line(*pt(lo - ARW - 2, off), *pt(hi + ARW + 2, off), "DIM")
    if where == "in":
        sh.text(*pt((lo + hi) / 2, off + up * 0.9), txt, TH, "c", rot)
    else:
        e = ARW + 1.5 if not inside else 1.0
        if where == "hi":
            sh.line(*pt(hi, off), *pt(hi + e + w + 0.5, off), "DIM"); sh.text(*pt(hi + e, off + up * 0.9), txt, TH, "l", rot)
        else:
            sh.line(*pt(lo - e - w - 0.5, off), *pt(lo, off), "DIM"); sh.text(*pt(lo - e, off + up * 0.9), txt, TH, "r", rot)


def aligned(sh, a, b, off, txt):
    """off > 0: to the left of a -> b."""
    a, b = np.array(a), np.array(b); d = b - a; L = np.hypot(*d); d /= L; n = np.array((-d[1], d[0])) * math.copysign(1, off); o = abs(off)
    for p in (a, b):
        sh.line(*(p + n * GAP), *(p + n * (o + EXT)), "DIM", tag="ext")
    p, q = a + n * o, b + n * o; ang = math.degrees(math.atan2(d[1], d[0]))
    sh.line(*p, *q, "DIM"); sh.arrow(*p, ang + 180, ARW); sh.arrow(*q, ang, ARW)
    rot = ang
    if rot > 90.01 or rot <= -90.01:
        rot += 180
    m = (p + q) / 2; u = np.array((-math.sin(math.radians(rot)), math.cos(math.radians(rot)))); sh.text(*(m + u * 0.9), txt, TH, "c", rot)


def angle(sh, v, q):
    c, a = v.P(q["c"]), v.P(q["a"]); r = q["r"]
    aa = math.degrees(math.atan2(*(a - c)[::-1]))
    if q["ref"] in ("v", "h"):
        cands = (90, -90) if q["ref"] == "v" else (0, 180); bb = min(cands, key=lambda t: abs((aa - t + 180) % 360 - 180))
    else:
        bb = math.degrees(math.atan2(*(v.P(q["ref"]) - c)[::-1]))
    d = (bb - aa + 180) % 360 - 180; val = num(abs(d)) + "°" + q["suf"]
    lo, hi = (aa, aa + d) if d > 0 else (aa + d, aa)
    u = lambda t, k: c + k * np.array((math.cos(math.radians(t)), math.sin(math.radians(t))))
    sh.line(*u(bb, 1.0), *u(bb, r + 2.5), "DIM", tag="ext")
    if np.hypot(*(a - c)) < r + 1:
        sh.line(*u(aa, np.hypot(*(a - c)) + 1), *u(aa, r + 2.5), "DIM", tag="ext")
    k = math.degrees(ARW / r)
    if hi - lo > 2.4 * k:
        sh.arc(*c, r, lo, hi, "DIM"); sh.arrow(*u(lo, r), lo - 90 + k / 2, ARW); sh.arrow(*u(hi, r), hi + 90 - k / 2, ARW); reach = 0
    else:
        sh.arc(*c, r, lo - 2.2 * k, hi + 2.2 * k, "DIM"); sh.arrow(*u(lo, r), lo + 90 - k / 2, ARW); sh.arrow(*u(hi, r), hi - 90 + k / 2, ARW); reach = 2.2 * k
    w = tw(val, TH); best = None
    for t, rr in [((lo + hi) / 2, r + e) for e in (2.5, 4, 6, 8)] + [(z, r + e) for z in (hi + reach + 6, lo - reach - 6, hi + reach + 14, lo - reach - 14) for e in (0, 3, -3, 6)]:
        p = u(t, rr); al = "l" if math.cos(math.radians(t)) > 0.3 else "r" if math.cos(math.radians(t)) < -0.3 else "c"
        b = sh.tbox(p[0], p[1] - TH / 2, val, TH, al, pad=0.5); s = 100 * sh.text_hits(b) + 10 * sh.hits(b)
        if best is None or s < best[0]:
            best = (s, p, al)
    sh.text(best[1][0], best[1][1] - TH / 2, val, TH, best[2])


def ordinate(sh, v, q, off, s):
    ax = q["ax"]; o = 1 - ax; d0 = v.Q(q["d"])[ax]; it = {}
    for p in [q["d"], *q["pts"]]:
        it.setdefault(round(v.Q(p)[ax] - d0, 2), v.P(p))
    ks = sorted(it); pos = [it[k][ax] for k in ks]; m = TH + 1.4
    want = list(pos)
    for _ in range(200):                                            # push crowded labels apart
        mv = False
        for i in range(len(want) - 1):
            g = m - (want[i + 1] - want[i])
            if g > 1e-3:
                want[i] -= g / 2; want[i + 1] += g / 2; mv = True
        if not mv:
            break
    pt = (lambda u, w: (u, w)) if ax == 0 else (lambda u, w: (w, u))
    for k, u, w in zip(ks, pos, want):
        p = it[k]; e = off
        sh.line(*pt(u, p[o] + s * GAP), *pt(u, e - s * 3), "DIM", tag="ext"); sh.line(*pt(u, e - s * 3), *pt(w, e), "DIM", tag="ext"); sh.line(*pt(w, e), *pt(w, e + s * 1.5), "DIM", tag="ext")
        t = num(abs(k))
        if ax == 0:
            sh.text(w + TH / 2, e + s * 2.2, t, TH, "r" if s < 0 else "l", 90)
        else:
            sh.text(e + s * 2.2, w - TH / 2, t, TH, "r" if s < 0 else "l")


def edge(r, q, c, s):
    """Distance from the middle of a slot (half length q as a vector, end radius r) to its edge along (c, s)."""
    g = LineString([-q, q]).buffer(r, 32) if np.hypot(*q) > 1e-6 else Point(0, 0).buffer(r, 32); return LineString([(0, 0), (99 * c, 99 * s)]).intersection(g).length


def leader(sh, tip, text, vbox=None, r=0.0, h=TH, dot=False, circle=False, lens=(8, 11, 14, 18, 23, 29, 36, 44, 54), angs=None, out=True, region=None, tag=None, prefer=None, slot=None):
    """Leader from tip (or the best of several tips) to text, placed where it crosses least. r: the tip sits on a circle of this radius round the point. circle: text in a balloon."""
    tips = [np.array(t, float) for t in tip] if np.ndim(tip) == 2 else [np.array(tip, float)]; L = str(text).split("\n"); w = max(tw(s, h) for s in L); hh = len(L) * h * 1.6 - h * 0.6; best = None
    R = max(4.2, w / 2 + 1.6)
    own = [k for k in sh.blocks if vbox is not None and k[0] <= vbox[0] + .1 and k[1] <= vbox[1] + .1 and k[2] >= vbox[2] - .1 and k[3] >= vbox[3] - .1]
    for ln, tip in [(z, t) for z in lens for t in tips]:
        for a in (angs or range(15, 360, 15)):
            if a % 90 == 0:
                continue
            c, s = math.cos(math.radians(a)), math.sin(math.radians(a)); p0 = tip + (r if slot is None else edge(r, slot, c, s)) * np.array((c, s)); p1 = p0 + ln * np.array((c, s)); d = 1 if c > 0 else -1
            if circle:
                q = p1 + R * np.array((c, s)); b = sbox(q[0] - R, q[1] - R, q[0] + R, q[1] + R).buffer(0.8); seg = LineString([p0, p1])
            else:
                q = p1 + (d * 2.5, 0); X = sorted((q[0] + d * 0.8, q[0] + d * (w + 0.8))); b = sbox(X[0], p1[1] - hh / 2, X[1], p1[1] + hh / 2).buffer(0.9); seg = LineString([p0, p1, q])
            B = b.bounds
            if B[0] < FX0 + 1 or B[1] < FY0 + 1 or B[2] > FX1 - 1 or B[3] > FY1 - 1 or (B[2] > TBX - 1 and B[1] < TBY + 1):
                continue
            if region and not sbox(*region).contains(b):
                continue
            sc = 400 * sh.text_hits(b) + 30 * sh.text_hits(b.buffer(2.5)) + 60 * sh.hits(b) + ln * 0.5 + 400 * sh.text_hits(seg.buffer(0.4))
            for i in sh.tree().query(seg, predicate="crosses"):
                sc += {"DIM": 14, "VISIBLE": 3, "OUTLINE": 3, "CENTRE": 2}.get(sh._geo[i][1], 1.5)
            if vbox is not None and out and b.intersects(sbox(*vbox)):
                sc += 12
            for k in sh.blocks:
                if k not in own and b.intersects(sbox(*k)):
                    sc += 80
            if prefer is not None:
                sc += 0.35 * abs((a - prefer + 180) % 360 - 180)
            if best is None or sc < best[0]:
                best = (sc, p0, p1, q, d, a)
    if best is None:
        sh.log.append(f"no room for leader '{text}'"); return None
    sc, p0, p1, q, d, a = best
    if sc > 300:
        sh.log.append(f"crowded leader '{text}'")
    sh.line(*p0, *p1, "DIM", tag=tag)
    sh.circle(*p0, 0.6, "DIM", fill=(0, 0, 0)) if dot else sh.arrow(*p0, a + 180, ARW)
    if circle:
        sh.circle(*q, R, "MEDIUM", tag=tag); sh.text(q[0], q[1] - h / 2, text, h, "c", bold=True)
    else:
        sh.line(*p1, *q, "DIM", tag=tag)
        for i, s in enumerate(L):
            sh.text(q[0] + d * 0.8, p1[1] + hh / 2 - h - i * h * 1.6, s, h, "l" if d > 0 else "r")
    return q
