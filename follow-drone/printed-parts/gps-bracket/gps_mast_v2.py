"""GPS mast bracket, second round: three slimmer options, 12.7 mm (0.5 in) shorter than the one printed.

Same mounting as the printed bracket: one M3 foot under the rear-left top-plate screw, the post
standing outboard of the screw, the 20 x 20 GPS on a platform, printed lying on its outboard face.
What changes (David, 17 Dec, after test-fitting the printed one):
  * the foot stops 3.4 mm in front of the screw, so it clears the battery pad; no buttress in front of the screw
  * platform top 63.5 mm above the top plate (was 76.2)
  * thinner post and a smaller base

Third round, D3 (23 Dec): the open-frame bracket David picked in the second round (C flush) cracked from a light tap,
because its arm is two thin rails printed on their side. D3 keeps the foot, the screw and the height, and has a
solid 6.5 mm arm, a 3.5 mm platform, and a rim on three sides so the GPS fits one way round only. This is the
bracket on the drone. The others are kept for reference.
Drone axes: x forward, y left, z up, mm.
"""
import math

import cadquery as cq
from cadquery import Vector

HOLE = (-116.5, 12.3)             # the rear-left standoff screw
Z0 = 34.0                         # top face of the top plate
FOOT_T = 3.0
HOLE_D = 3.4
HEAD_CLEAR = 4.0                  # screw axis to the post's inboard face (5.7 mm button head)
FOOT_FRONT = 3.4                  # foot ends this far in front of the screw axis: clear of the battery pad
FOOT_BACK = 4.3                   # and this far behind it (the XT60 holder starts just behind)
FOOT_SIDE = 5.0                   # and this far inboard of it
HEAD_POCKET_R, HEAD_POCKET_H = 3.3, 3.4   # M3 button head: 5.7 mm across, 1.65 mm tall
KEY_R = 2.6                       # a 5 mm hex-driver shaft reaches the screw straight down
KEY_GAP = 3.2                     # platform front edge stays this far behind the screw axis (hex key room)
TIE_W, TIE_T = 3.4, 1.8           # zip-tie slots, for 2.5 mm ties
XR0 = HOLE[0] - 7.0               # rear of the post base (same as the printed one)

PRINTED = dict(name="Printed (for reference)", rise=76.2, post_t=7.5, base_w=16.0, top_w=9.0, lean=9.0, plat=24.0, plat_t=2.4,
               ties=(14.0, 34.0, 54.0), windows=False, old_foot=True)
VARIANTS = {
    "A": dict(name="A  Lighter copy", rise=63.5, post_t=6.0, base_w=12.0, top_w=7.5, lean=9.0, plat=24.0, plat_t=2.4,
              ties=(12.0, 28.0, 44.0), windows=False),
    "B": dict(name="B  Slim", rise=63.5, post_t=4.5, base_w=10.0, top_w=6.0, lean=9.0, plat=22.0, plat_t=2.0,
              ties=(12.0, 28.0, 44.0), windows=False),
    "C": dict(name="C  Open frame", rise=63.5, post_t=5.0, base_w=14.0, top_w=8.0, lean=9.0, plat=22.0, plat_t=2.0,
              ties=(), windows=True, rail=2.8),
    # David's pick, made flush: post and platform outer faces in line with the top plate's edge (y = 19.5),
    # so the post moves 1.8 mm inboard and gets a pocket where it now passes the screw head
    "C2": dict(name="C  Open frame, flush", rise=63.5, post_t=5.0, base_w=12.5, top_w=8.0, lean=9.0, plat=22.0, plat_t=2.0,
               ties=(), windows=True, rail=2.8, head_clear=19.5 - 5.0 - HOLE[1], head_pocket=True),
    # C flush without the windows. The extra thickness goes on the outboard side, 1.5 mm past the top plate's edge, so the
    # side facing the screw and the battery pad has not moved. Printed solid in ASA: 8.1 g in the slicer.
    "D3": dict(name="D3  Solid arm, keyed rim", rise=63.5, post_t=6.5, base_w=12.5, top_w=8.0, lean=9.0, plat=24.0, plat_t=3.5,
               ties=(), windows=False, head_clear=19.5 - 5.0 - HOLE[1], head_pocket=True, rim=True, g_per_cm3=1.04),
}
CURRENT = "D3"                    # the bracket on the drone: ../../cad/model.py draws this one

RIM_T, RIM_H = 1.7, 3.0           # D3's rim round the GPS: wall thickness and height
RIM_INNER = 20.6                  # between its side walls, for the 20 mm GPS


class Geo:
    """Derived positions for one option."""
    def __init__(self, p):
        self.p = p
        self.Y_IN = HOLE[1] + p.get("head_clear", HEAD_CLEAR)
        self.Y_OUT = self.Y_IN + p["post_t"]
        self.ZP = Z0 + p["rise"] - p["plat_t"]
        self.XF0 = XR0 + p["base_w"]
        self.ZV = Z0 + FOOT_T + 1.0
        xc1 = (self.XF0 + XR0) / 2 - math.tan(math.radians(p["lean"])) * (self.ZP - Z0)
        self.XF1, self.XR1 = xc1 + p["top_w"] / 2, xc1 - p["top_w"] / 2
        self.PX1 = HOLE[0] - KEY_GAP
        self.PX0 = self.PX1 - p["plat"]
        self.PY0 = self.Y_OUT - p["plat"]
        self.TIE_Y = self.PY0 + 5.2
        self.GPS = ((self.PX0 + self.PX1) / 2, (self.PY0 + self.Y_OUT) / 2, self.ZP + p["plat_t"])

    def xf(self, z):
        return self.XF0 if z <= self.ZV else self.XF0 + (self.XF1 - self.XF0) * (z - self.ZV) / (self.ZP - self.ZV)

    def xr(self, z):
        return XR0 + (self.XR1 - XR0) * (z - Z0) / (self.ZP - Z0)


def xz_prism(pts, y0, y1):
    return cq.Workplane("XZ").workplane(offset=-y1).polyline(pts).close().extrude(y1 - y0)


def yz_prism(pts, x0, x1):
    return cq.Workplane("YZ").workplane(offset=x0).polyline(pts).close().extrude(x1 - x0)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").add(cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0)))


def add_rim(body, g):
    """Rim on the rear and both sides of the platform, open at the front for the cable, with an arrow towards the nose."""
    zt, side = g.ZP + g.p["plat_t"], (g.p["plat"] - RIM_INNER) / 2
    body = body.union(box(g.PX0, g.PX0 + RIM_T, g.PY0, g.Y_OUT, zt, zt + RIM_H))
    body = body.union(box(g.PX0, g.PX1, g.PY0, g.PY0 + side, zt, zt + RIM_H))
    body = body.union(box(g.PX0, g.PX1, g.Y_OUT - side, g.Y_OUT, zt, zt + RIM_H))
    body = body.cut(box(g.PX0 - 1, g.PX0 + RIM_T + 0.01, g.TIE_Y - TIE_W / 2, g.TIE_Y + TIE_W / 2, g.ZP - 1, zt + RIM_H + 1))
    xa, ya, z = g.PX1 - 3.0, g.Y_OUT - side / 2, zt + RIM_H - 0.6               # the arrow is 0.6 mm deep in the outboard wall
    shaft = [(xa, ya - 0.6), (xa - 6, ya - 0.6), (xa - 6, ya + 0.6), (xa, ya + 0.6)]
    head = [(xa + 2, ya), (xa, ya - side / 2 + 0.15), (xa, ya + side / 2 - 0.15)]
    for pts in (shaft, head):
        body = body.cut(cq.Workplane("XY").workplane(offset=z).polyline(pts).close().extrude(1))
    return body


def build(p):
    g = Geo(p)
    Y_IN, Y_OUT, ZP = g.Y_IN, g.Y_OUT, g.ZP
    post = xz_prism([(XR0, Z0), (g.XF0, Z0), (g.XF0, g.ZV), (g.XF1, ZP), (g.XR1, ZP)], Y_IN, Y_OUT)
    web_f = xz_prism([(g.xf(ZP - 6.0), ZP - 6.0), (g.XF1, ZP), (g.PX1, ZP)], Y_IN, Y_OUT)
    web_r = xz_prism([(g.xr(ZP - 9.0), ZP - 9.0), (g.XR1, ZP), (g.PX0 + 0.5, ZP)], Y_IN, Y_OUT)
    if p.get("old_foot"):
        foot = box(HOLE[0] - FOOT_BACK, g.XF0, HOLE[1] - 5.5, Y_IN + 0.5, Z0, Z0 + FOOT_T).edges("|Z and <Y").chamfer(3.0)
    else:
        foot = box(HOLE[0] - FOOT_BACK, HOLE[0] + FOOT_FRONT, HOLE[1] - FOOT_SIDE, Y_IN + 0.5, Z0, Z0 + FOOT_T).edges("|Z and <Y").fillet(3.0)
    zt = Z0 + FOOT_T
    root = yz_prism([(Y_IN - 1.0, zt), (Y_IN + 0.5, zt), (Y_IN + 0.5, zt + 1.5)], HOLE[0] - FOOT_BACK,
                    g.XF0 if p.get("old_foot") else HOLE[0] + FOOT_FRONT)      # small fillet where the foot meets the post
    plat = box(g.PX0, g.PX1, g.PY0, Y_OUT, ZP, ZP + p["plat_t"]).edges("|Z and <Y").chamfer(2.0)
    reach = Y_IN - g.PY0
    gus = yz_prism([(Y_IN + 0.5, ZP - reach - 0.5), (Y_IN + 0.5, ZP), (g.PY0, ZP)], g.xr(ZP - reach) + 0.2, g.XF1)
    body = post.union(web_f).union(web_r).union(foot).union(root).union(plat).union(gus)
    if p.get("old_foot"):                                                        # the printed one's buttress in front of the screw head
        body = body.union(yz_prism([(Y_IN - 6.0, zt), (Y_IN + 0.5, zt), (Y_IN + 0.5, zt + 6.5)], HOLE[0] + 3.9, g.XF0))

    body = body.cut(cq.Workplane("XY").workplane(offset=Z0 - 1).center(*HOLE).circle(HOLE_D / 2).extrude(FOOT_T + 2))
    if p.get("head_pocket"):                                                     # room for the 5.7 mm button head, then a hex-key channel
        zt = Z0 + FOOT_T
        body = body.cut(cq.Workplane("XY").workplane(offset=zt).center(*HOLE).circle(HEAD_POCKET_R).extrude(HEAD_POCKET_H))
        body = body.cut(cq.Workplane("XY").workplane(offset=zt).center(*HOLE).circle(KEY_R).extrude(150.0))
    for h in p["ties"]:
        z = Z0 + h
        xc = (g.xf(z) + g.xr(z)) / 2
        body = body.cut(box(xc - TIE_T / 2, xc + TIE_T / 2, Y_IN - 1, Y_OUT + 1, z - TIE_W / 2, z + TIE_W / 2))
    if p.get("windows"):                                                         # open frame: two windows; ties wrap the bars
        r = p["rail"]
        for za, zb in ((Z0 + 7.0, Z0 + 28.0), (Z0 + 32.0, ZP - 12.0)):
            pts = [(g.xr(za) + r, za), (g.xf(za) - r, za), (g.xf(zb) - r, zb), (g.xr(zb) + r, zb)]
            win = xz_prism(pts, Y_IN - 1, Y_OUT + 1).edges("|Y").fillet(1.2)
            body = body.cut(win)
    gx0 = g.xr(ZP - reach) + 0.2
    body = body.cut(box(gx0 - 1, g.XF1 + 1, g.TIE_Y - TIE_W / 2, g.TIE_Y + TIE_W / 2, ZP - TIE_T, ZP))
    body = body.cut(box(g.PX1 - 1.2, g.PX1 + 1, g.TIE_Y - TIE_W / 2, g.TIE_Y + TIE_W / 2, ZP - 1, ZP + p["plat_t"] + 1))
    body = body.cut(box(g.PX0 - 1, g.PX0 + 1.2, g.TIE_Y - TIE_W / 2, g.TIE_Y + TIE_W / 2, ZP - 1, ZP + p["plat_t"] + 1))
    if p.get("rim"):
        body = add_rim(body.clean(), g)
    return body.clean()


def to_print(shape):
    """Lie on the outboard face: drone y becomes print height."""
    s = shape.rotate(Vector(0, 0, 0), Vector(1, 0, 0), -90.0)
    bb = s.BoundingBox()
    return s.translate(Vector(-bb.xmin, -bb.ymin, -bb.zmin))
