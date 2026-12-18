"""GPS mast bracket, as printed (same geometry as gpsmast/gps_mast.py at the 76.2 mm rise).

One M3 foot under the rear-left top-plate screw, a post leaning back 9 degrees, a 24 x 24 mm
platform for the GPS, and zip-tie slots for the GPS lead and the receiver antenna.
Drone axes: x forward, y left, z up, mm. model.py places it with no further transform.
"""
import math

import cadquery as cq
from cadquery import Vector

# ------------------------------------------------------------------ parameters (mm)
RISE = 76.2                       # platform top above the top plate (3 in)
HOLE = (-116.5, 12.3)             # the rear-left standoff screw (model.POSTS["Rear post"]; model.py asserts they agree)
Z0 = 34.0                         # top face of the top plate (model.Z_ROOF)
FOOT_T = 3.0                      # foot under the screw head
HOLE_D = 3.4                      # M3 clearance, a little open for a printed hole
HEAD_CLEAR = 4.0                  # hole centre to the post's inboard face (5.7 mm button head, 7 mm washer)
POST_T = 7.5                      # post thickness across the drone
BASE_W, TOP_W = 16.0, 9.0         # post width fore-aft at the foot and under the platform
RIB = 6.0                         # buttress beside the screw head, where the foot meets the post
FOOT_BACK = 4.3                   # foot reaches this far behind the screw axis (the XT60 holder starts just behind)
LEAN = 9.0                        # rearward lean, degrees
PLAT, PLAT_T = 24.0, 2.4          # square platform for the 20 x 20 module, and its thickness
KEY_GAP = 3.2                     # platform front edge stays this far behind the screw axis (room for the hex key)
TIE_W, TIE_T = 3.4, 1.8           # zip-tie slots (2.5 mm ties)
TIE_Z = (14.0, 34.0, 54.0)        # slot heights above the top plate

Y_IN = HOLE[1] + HEAD_CLEAR       # post inboard face
Y_OUT = Y_IN + POST_T             # post outboard face: the flat side the part is printed on
ZP = Z0 + RISE - PLAT_T           # underside of the platform
XR0 = HOLE[0] - 7.0               # rear of the post base, inside the corner the kit mast stands in
XF0 = XR0 + BASE_W                # front of the foot and post base
ZV = Z0 + FOOT_T + RIB + 0.5      # the post's front face is upright to here, then leans
XC1 = (XF0 + XR0) / 2 - math.tan(math.radians(LEAN)) * (ZP - Z0)
XF1, XR1 = XC1 + TOP_W / 2, XC1 - TOP_W / 2
PX1 = HOLE[0] - KEY_GAP           # platform front edge
PX0 = PX1 - PLAT
PY0 = Y_OUT - PLAT                # platform inboard edge
TIE_Y = PY0 + 5.7                 # the one tie station across the module


def xf(z):                        # post front face
    return XF0 if z <= ZV else XF0 + (XF1 - XF0) * (z - ZV) / (ZP - ZV)


def xr(z):                        # post rear face
    return XR0 + (XR1 - XR0) * (z - Z0) / (ZP - Z0)


def xz_prism(pts, y0, y1):
    """Polygon in the side view (x, z), from y0 to y1."""
    return cq.Workplane("XZ").workplane(offset=-y1).polyline(pts).close().extrude(y1 - y0)


def yz_prism(pts, x0, x1):
    """Polygon in the rear view (y, z), from x0 to x1."""
    return cq.Workplane("YZ").workplane(offset=x0).polyline(pts).close().extrude(x1 - x0)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").add(cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0)))


def build():
    # post: one side-view outline, vertical for the foot's thickness, then leaning back
    post = xz_prism([(XR0, Z0), (XF0, Z0), (XF0, ZV), (XF1, ZP), (XR1, ZP)], Y_IN, Y_OUT)
    # webs under the platform, in the same side view
    web_f = xz_prism([(xf(ZP - 7.0), ZP - 7.0), (XF1, ZP), (PX1, ZP)], Y_IN, Y_OUT)
    web_r = xz_prism([(xr(ZP - 10.0), ZP - 10.0), (XR1, ZP), (PX0 + 0.5, ZP)], Y_IN, Y_OUT)
    # foot: a tab under the screw, inboard of the post
    foot = box(HOLE[0] - FOOT_BACK, XF0, HOLE[1] - 5.5, Y_IN + 0.5, Z0, Z0 + FOOT_T)
    foot = foot.edges("|Z and <Y").chamfer(3.0)
    zt = Z0 + FOOT_T
    rib = yz_prism([(Y_IN - RIB, zt), (Y_IN + 0.5, zt), (Y_IN + 0.5, zt + RIB + 0.5)], HOLE[0] + 3.9, XF0)        # in front of the screw head
    root = yz_prism([(Y_IN - 0.5, zt), (Y_IN + 0.5, zt), (Y_IN + 0.5, zt + 1.0)], HOLE[0] - FOOT_BACK, XF0)       # eases the inside corner
    rib = rib.union(root)
    # platform, and the gusset under its inboard overhang
    plat = box(PX0, PX1, PY0, Y_OUT, ZP, ZP + PLAT_T).edges("|Z and <Y").chamfer(2.0)
    reach = Y_IN - PY0
    gus = yz_prism([(Y_IN + 0.5, ZP - reach - 0.5), (Y_IN + 0.5, ZP), (PY0, ZP)], xr(ZP - reach) + 0.2, XF1)
    body = post.union(web_f).union(web_r).union(foot).union(rib).union(plat).union(gus)

    # screw hole
    body = body.cut(cq.Workplane("XY").workplane(offset=Z0 - 1).center(*HOLE).circle(HOLE_D / 2).extrude(FOOT_T + 2))
    # tie slots through the post (they run straight up in the print)
    for h in TIE_Z:
        z = Z0 + h
        xc = (xf(z) + xr(z)) / 2
        body = body.cut(box(xc - TIE_T / 2, xc + TIE_T / 2, Y_IN - 1, Y_OUT + 1, z - TIE_W / 2, z + TIE_W / 2))
    # one tie across the module: a tunnel through the gusset and a notch in each platform edge
    gx0 = xr(ZP - reach) + 0.2
    body = body.cut(box(gx0 - 1, XF1 + 1, TIE_Y - TIE_W / 2, TIE_Y + TIE_W / 2, ZP - TIE_T, ZP))
    body = body.cut(box(PX1 - 1.2, PX1 + 1, TIE_Y - TIE_W / 2, TIE_Y + TIE_W / 2, ZP - 1, ZP + PLAT_T + 1))
    body = body.cut(box(PX0 - 1, PX0 + 1.2, TIE_Y - TIE_W / 2, TIE_Y + TIE_W / 2, ZP - 1, ZP + PLAT_T + 1))
    return body.clean()


def to_print(shape):
    """Lay the part on its outboard face: drone y becomes print height, the bed is the plane y = Y_OUT."""
    s = shape.rotate(Vector(0, 0, 0), Vector(1, 0, 0), -90.0)          # (x, y, z) -> (x, z, -y)
    bb = s.BoundingBox()
    return s.translate(Vector(-bb.xmin, -bb.ymin, -bb.zmin))


