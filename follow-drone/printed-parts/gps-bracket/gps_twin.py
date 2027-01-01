"""GPS holder on BOTH rear top-plate screws, centred on the drone: an A-shaped frame that goes up and back.

D3 stands on one screw, so only friction stops it turning, and it is printed on its side, so its foot peels between
layers when the screw is tightened hard. Here two feet, 26 mm apart, lock the angle. The part prints lying on its back
face, so the layers run along both legs and along the feet.
  * the battery lead and its XT60 plug pass between the legs
  * each screw hole is a slot 2 mm longer than wide, so screws 24 to 28 mm apart fit (the real spacing is not measured)
  * same one-way GPS rim as D3: open side and arrow towards the nose
Drone axes: x forward, y left, z up, mm.
"""
import math
import cadquery as cq
from cadquery import Vector
import gps_mast_v2 as V

SX = V.HOLE[0]                    # both rear screws, along the drone
SPACING = (24.0, 28.0)            # screw spacings that fit
Z0, FOOT_T = V.Z0, 3.0
BACK = 3.4                        # the back face starts this far behind the screws: the kit's XT60 holder is right behind
FRONT = 6.2                       # the feet end this far in front, with the inboard corner cut off to clear the battery pad
PLAT, PLAT_T = 24.0, 3.5
HEAD_R, HEAD_H = 3.7, 4.0         # room for a button head on a 7 mm washer
KEY_R = 2.6
WEB_T = 4.0

VARIANTS = {
    "E1": dict(name="E1  A-frame", rise=63.5, depth=8.5, out=23.0, leg=1.0, g_per_cm3=1.04),
    "E2": dict(name="E2  A-frame, taller", rise=76.2, depth=9.5, out=23.5, leg=1.6, g_per_cm3=1.04),
}
SETBACK = 24.4                    # how far back the platform's rear edge is from the feet's


class Geo:
    def __init__(self, p):
        self.p = p
        self.X0 = SX - BACK
        self.ZT = Z0 + p["rise"]
        self.ZP = self.ZT - PLAT_T
        self.lean = math.degrees(math.atan2(SETBACK, p["rise"]))
        self.PX0 = self.X0 - SETBACK
        self.PX1 = self.PX0 + PLAT
        self.GPS = (self.PX0 + 1.7 + 10.3 + 0.6, 0.0, self.ZT)

    def back(self, z):
        return self.X0 - math.tan(math.radians(self.lean)) * (z - Z0)


def yslot(z, h, r, s):
    """Slot along y covering every screw spacing, on side s."""
    a, b = SPACING[0] / 2, SPACING[1] / 2
    return cq.Workplane("XY").workplane(offset=z).center(SX, s * (a + b) / 2).slot2D(b - a + 2 * r, 2 * r, 90).extrude(h)


def build(p):
    g = Geo(p)
    zt, zp, dx = g.ZT, g.ZP, p["depth"] / math.cos(math.radians(g.lean))
    # everything is drawn as y-z outlines, extruded along x, then trimmed by the leaning back and front planes
    slab = lambda x0, x1, z0, z1, d0, d1: V.xz_prism([(g.back(z0) + d0, z0), (g.back(z0) + d1, z0), (g.back(z1) + d1, z1), (g.back(z1) + d0, z1)], -40, 40)
    zk, za = Z0 + 7.0, zp - 15.0
    ro = PLAT / 2
    outer = [(-p["out"], Z0), (p["out"], Z0), (p["out"], zk), (ro, za), (ro, zp + 0.5), (-ro, zp + 0.5), (-ro, za), (-p["out"], zk)]
    frame = V.yz_prism(outer, -190, -80).edges("|X").edges("(not <Z) and (not >Z)").fillet(4.0)
    wi = 15.8
    top = 6.6 - p["leg"]
    za2 = za - 3.0
    hole = V.yz_prism([(-wi, Z0 - 1), (wi, Z0 - 1), (wi, zk), (top, za2), (-top, za2), (-wi, zk)], -190, -80)
    hole = hole.edges("|X").edges(">Z").fillet(top * 0.75).edges("|X").edges("(not <Z) and (not >Z)").fillet(4.0) if False else hole.edges("|X and >Z").fillet(top * 0.7)
    frame = frame.cut(hole)
    legs = frame.intersect(slab(0, 0, Z0, zt, 0, dx))
    # thin the plate between the legs above the opening
    pk = V.yz_prism([(-7.5, za2 + 4.0), (7.5, za2 + 4.0), (7.5, zp), (-7.5, zp)], -190, -80).edges("|X").fillet(2.5)
    pk = pk.intersect(slab(0, 0, Z0, zt, WEB_T / math.cos(math.radians(g.lean)), 60))
    body = legs.cut(pk)
    # platform, and a rib under each side of it that carries on from the leg
    plat = V.box(g.PX0, g.PX1, -ro, ro, zp, zt)
    body = body.union(plat)
    for s in (1, -1):
        y0, y1 = sorted((s * 7.5, s * ro))
        rib = V.xz_prism([(g.back(za) + dx - 1, za), (g.PX1, zp), (g.PX1, zp + 1), (g.back(zp) + 1, zp + 1), (g.back(za) + 1, za)], y0, y1)
        body = body.union(rib)
        # foot
        a, b = SPACING[0] / 2 - 4.5, p["out"] - 2
        x0, x1 = g.X0 - 2, SX + FRONT
        foot = cq.Workplane("XY").workplane(offset=Z0).polyline([(x0, s * a), (SX + 2.2, s * a), (x1, s * (a + 4.5)), (x1, s * b), (x0, s * b)]).close().extrude(FOOT_T)
        rear = cq.Workplane("XY").workplane(offset=Z0 - 1).polyline([(g.X0 - 3, s * (a - 1)), (g.X0 - 3, s * (a + 3)), (g.X0 + 3, s * (a - 1))]).close().extrude(9)
        body = body.union(foot.cut(rear))
        zf = Z0 + FOOT_T
        body = body.union(V.yz_prism([(s * (wi - 2.5), zf), (s * (wi + 0.5), zf), (s * (wi + 0.5), zf + 4.0)], g.X0 - 2, SX + FRONT))
        # the leg's root is deeper towards the nose, and a low wall in front of the screw head ties the foot into it:
        # they carry the push when the GPS is knocked forward or back
        zw = Z0 + 17.0
        body = body.union(V.xz_prism([(g.back(Z0) + 1, Z0), (x1, Z0), (x1, zf + 2.5), (g.back(zw) + dx, zw), (g.back(zw) + 1, zw)], *sorted((s * wi, s * p["out"])))
                          .intersect(V.yz_prism([(s * (wi - 1), Z0), (s * p["out"], Z0), (s * p["out"], zk), (s * (p["out"] - (p["out"] - ro) * (zw - zk) / (za - zk)), zw), (s * (wi - 1), zw)], -190, -80)))
        body = body.union(V.yz_prism([(s * (a + 4.5), Z0), (s * (wi + 1), Z0), (s * (wi + 1), zf + 2.5), (s * (wi - 0.5), zf + 2.5), (s * (a + 4.5), zf + 0.5)], SX + HEAD_R - 0.01, x1))
    # rim, as D3
    side = (PLAT - V.RIM_INNER) / 2
    zr = zt + V.RIM_H
    body = body.union(V.box(g.back(zr), g.PX0 + V.RIM_T + 0.6, -ro, ro, zt, zr))
    for s in (1, -1):
        body = body.union(V.box(g.back(zr), g.PX1, *sorted((s * ro, s * (ro - side))), zt, zr))
    # keep only what is in front of the leaning back plane: that face goes on the print bed
    body = body.intersect(V.xz_prism([(g.back(Z0), Z0), (-60, Z0), (-60, zr + 1), (g.back(zr + 1), zr + 1)], -40, 40))
    for s in (1, -1):
        body = body.cut(yslot(Z0 - 1, FOOT_T + 2, V.HOLE_D / 2, s))
        body = body.cut(yslot(Z0 + FOOT_T, HEAD_H, HEAD_R, s))
        body = body.cut(yslot(Z0 + FOOT_T, 150, KEY_R, s))
    # arrow on the left rim
    xa, ya, z = g.PX1 - 3.0, ro - side / 2, zr - 0.6
    for pts in ([(xa, ya - 0.6), (xa - 6, ya - 0.6), (xa - 6, ya + 0.6), (xa, ya + 0.6)],
                [(xa + 2, ya), (xa, ya - side / 2 + 0.15), (xa, ya + side / 2 - 0.15)]):
        body = body.cut(cq.Workplane("XY").workplane(offset=z).polyline(pts).close().extrude(1))
    # a zip tie over the GPS goes round the platform between these notches
    return body.clean()


def to_print(shape, p):
    """Lie on the leaning back face."""
    g = Geo(p)
    s = shape.rotate(Vector(0, 0, 0), Vector(0, 1, 0), -90 + g.lean)
    if s.BoundingBox().zlen > 60:
        s = shape.rotate(Vector(0, 0, 0), Vector(0, 1, 0), 90 + g.lean)
    b = s.BoundingBox()
    return s.translate(Vector(-b.xmin, -b.ymin, -b.zmin))


def fit_test(p):
    """The feet and the bottom 21 mm of the legs, tied by a bar above the XT60 holder: a quick print to try on the two screws first."""
    g = Geo(p); d = p["depth"] / math.cos(math.radians(g.lean))
    body = build(p).intersect(V.box(-200, 0, -60, 60, Z0, Z0 + 21.0))
    z0, z1 = Z0 + 16.5, Z0 + 21.0
    bar = V.xz_prism([(g.back(z0), z0), (g.back(z0) + d, z0), (g.back(z1) + d, z1), (g.back(z1), z1)], -16, 16)
    return body.union(bar).clean()


if __name__ == "__main__":
    import pathlib
    out = pathlib.Path(__file__).resolve().parent / "stl"
    items = [(f"GPS holder {k} two screws", build(p), p) for k, p in VARIANTS.items()] + [("GPS holder fit test two screws", fit_test(VARIANTS["E1"]), VARIANTS["E1"])]
    for n, s, p in items:
        s = s.val(); f = to_print(s, p); b = f.BoundingBox()
        cq.exporters.export(cq.Workplane().add(f), str(out / (n + ".stl")), tolerance=0.01, angularTolerance=0.1)
        print(n, len(s.Solids()), "solid", s.isValid(), round(s.Volume() / 1000, 2), "cm3", [round(v, 1) for v in (b.xlen, b.ylen, b.zlen)])
