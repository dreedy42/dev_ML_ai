"""Follow drone rev 7: Pi deck with camera and radar nose, one print, plus two small side locks.

Replaces option 4K. Same four screws, Pi holes, camera place and 15 degree tilt. Built in real drone positions (4K was drawn 2.7 mm forward).
Held boards:
  camera  drops in from above in two side grooves (4K's widths), stands in V seats; the CAMERA KEY slides in from the right over its top
          edge, its sloped top wedges it down, one M3 pulls it in.
  radar   slides in from the left: top edge in a groove, inner end in a V; the RADAR LOCK's V takes the outer end, one M3 pulls it in.
          The V's take a board of 1.0 to 1.6 mm without play. Nothing is in front of the antennas.
Local face axes (n, y, u): n out of the face (forward, 15 deg down), y left, u up along the face; origin on the deck top at x = XF.
"""
import os, sys, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import base
import cadquery as cq
from cadquery import Location, Vector
from shapely.geometry import Polygon, LineString
from shapely.ops import unary_union
import model as M

RGB = base.PRINT
STEEL = (0.75, 0.76, 0.78)
TILT = 15.0
T15 = math.tan(math.radians(TILT))
XF, ZT, Z0, ZB = 111.8, 39.0, 36.0, 34.0         # face plane at deck-top height; deck top, deck underside, boss underside
# camera (board 25 x 24 x 1, groove sizes from 4K)
YC, UC = -22.45, -17.5
HW, HH = 12.5, 12.0
C_SIDE, C_LIP, C_LEDGE, C_FR = 0.825, 1.35, 1.2, 4.3
C_G0, C_G1 = -0.35, 1.35                         # groove from back to front, 1.7 wide, centred on the board
# radar (board 44 x 15 x 1.2 to 1.6)
R_L, R_H, R_T = 44.0, 15.0, 1.2
R_Y0, R_U, R_N = -7.45, -12.5, 5.0               # inner end, centre height, back of the board
R_NC = R_N + R_T / 2
R_FR = 8.2                                       # front of the radar housing
R_WALL = (-5.4, -3.0)                            # wall behind the radar: 8 mm behind the board for the plug
R_POST = (35.6, 41.0)                            # outer post that takes the lock's screw
YR, YL = -38.7, R_POST[1]                        # outer faces of the part
UBOT = -37.2
SEAT = ZT                                        # screw heads on the deck top
M3, NUT_AF, NUT_T = 3.4, 5.8, 2.7
KEY_SLOPE, KEY_TOP = 0.08, -1.2                  # the camera key's top falls 0.8 mm in 10; its height at the right cheek
KEY_N = (-2.2, 3.2)                              # key bar, back to front
KEY_SCREW = (-7.6, -9.2)                         # n, u
KEY_GAP = 2.0                                    # nominal gap under the key's cap (its wedge takes up 0.16 mm)
LOCK_SCREW = (-1.6, R_U)
LOCK_GAP = 1.2                                   # nominal gap left under each lock, take-up for the screws

FACE = Location(Vector(XF, 0, ZT)) * Location(Vector(0, 0, 0), Vector(0, 1, 0), TILT)


def nu(x, z):
    """drone x, z -> local n, u"""
    t = math.radians(TILT); dx, dz = x - XF, z - ZT
    return dx * math.cos(t) - dz * math.sin(t), dx * math.sin(t) + dz * math.cos(t)


def py(pts, y0, y1):                             # polygon in (n, u), extruded along y
    return cq.Workplane("XZ", origin=(0, y0, 0)).polyline(pts).close().extrude(-(y1 - y0))


def pn(pts, n0, n1):                             # polygon in (y, u), extruded along n
    return cq.Workplane("YZ", origin=(n0, 0, 0)).polyline(pts).close().extrude(n1 - n0)


def pu(pts, u0, u1):                             # polygon in (n, y), extruded along u
    return cq.Workplane("XY", origin=(0, 0, u0)).polyline(pts).close().extrude(u1 - u0)


def bx(n0, n1, y0, y1, u0, u1):
    return cq.Workplane("XY").add(cq.Solid.makeBox(n1 - n0, y1 - y0, u1 - u0, Vector(n0, y0, u0)))


def cy(n, u, r, y0, y1):
    return cq.Workplane("XZ", origin=(0, y0, 0)).center(n, u).circle(r).extrude(-(y1 - y0))


def hexy(n, u, af, y0, y1):
    return cq.Workplane("XZ", origin=(0, y0, 0)).center(n, u).transformed((0, 0, 30)).polygon(6, af / math.cos(math.pi / 6)).extrude(-(y1 - y0))


def tri(pts, r=1.5):
    """polygon with its corners cut back by a two-facet round of radius r"""
    p = Polygon(pts).buffer(-r, join_style=2).buffer(r, quad_segs=2)
    return list(p.exterior.coords)[:-1]


# ------------------------------------------------------------------ deck
PI = [M.pw_real(x, y) for x, y in M.PI_HOLES]
SCREWS = M.DECK_SCREWS
FRONT = [p for p in SCREWS if p[0] < 60]
NOSE = [p for p in SCREWS if p[0] > 60]
NOSE_SLOT = (77.3, 84.3)                         # 4K's slot on the drone
ROOT_R, ROOT_W, ROOT_L = (95.0, -36.4), (93.6, -8.2), (99.0, 38.6)      # where the three cheeks meet the deck


def octagon(x, y, w, l=None, c=None):
    l = l or w; c = c or w * 0.2929
    a, b = l / 2, w / 2
    return Polygon([(x - a + c, y - b), (x + a - c, y - b), (x + a, y - b + c), (x + a, y + b - c), (x + a - c, y + b), (x - a + c, y + b), (x - a, y + b - c), (x - a, y - b + c)])


CHUTE_X = 97.0                                   # rear edge of the ribbon opening
OUTLINE = [(2.8, -26.5), (5.8, -29.5), (13.0, -30.0), (68.5, -30.0), (74.2, -24.8),
           (83.0, -24.8), (92.0, YR), (107.5, YR), (107.5, -33.75), (CHUTE_X, -33.75), (CHUTE_X, -11.15), (107.5, -11.15), (107.5, YL), (92.5, YL), (83.0, 24.8),
           (74.2, 24.8), (68.5, 30.0), (13.0, 30.0), (5.8, 29.5), (2.8, 26.5)]
_SIDE = [(14.5, -26.6), (14.5, -24.2), (38.6, -15.0), (42.6, -16.7), (49.0, -16.7), (59.0, -26.6)]      # between truss and side rail; the rails back up the hat's side legs
OPENINGS = [_SIDE, [(x, -y) for x, y in _SIDE], [(10.6, -21.2), (34.8, -12.0), (39.3, -6.0), (39.3, 6.0), (34.8, 12.0), (10.6, 21.2)],
            [(52.5, -4.0), (56.5, -8.0), (74.0, -11.2), (84.5, -11.2), (87.4, -8.5), (87.4, 2.4), (81.5, 11.2), (74.0, 11.2), (56.5, 8.0), (52.5, 4.0)],
            [(90.5, 10.0), (100.0, -4.0), (105.9, -4.0), (105.9, 36.4), (102.5, 36.4), (90.5, 22.0)]]
TIE = (90.9, 29.7, 54.0)                         # radar lead's zip tie: middle of its two slots, and the strut's direction


def deck2d():
    d = Polygon(OUTLINE)
    for o in OPENINGS:
        d = d.difference(Polygon(o))
    return d.buffer(2.5, join_style=2).buffer(-2.5, quad_segs=2)


def deck():
    d2 = deck2d()
    d = cq.Workplane("XY", origin=(0, 0, Z0)).polyline(list(d2.exterior.coords)[:-1]).close().extrude(ZT - Z0)
    for h in d2.interiors:
        if Polygon(h).area > 6:
            d = d.cut(cq.Workplane("XY", origin=(0, 0, Z0 - 1)).polyline(list(h.coords)[:-1]).close().extrude(5))
    for x, y in FRONT:
        d = d.union(cq.Workplane("XY", origin=(0, 0, ZB)).polyline(list(octagon(x, y, 8.5).exterior.coords)[:-1]).close().extrude(2.1))
    for x, y in NOSE:
        d = d.union(cq.Workplane("XY", origin=(0, 0, ZB)).polyline(list(octagon(sum(NOSE_SLOT) / 2, y, 8.0, 15.0).exterior.coords)[:-1]).close().extrude(2.1))
    return d


def deck_holes(b):
    for x, y in FRONT:
        b = b.cut(cq.Workplane("XY", origin=(x, y, ZB - 1)).slot2D(4.6, 3.5, 90).extrude(8))
    for x, y in NOSE:
        b = b.cut(cq.Workplane("XY", origin=(sum(NOSE_SLOT) / 2, y, ZB - 1)).slot2D(NOSE_SLOT[1] - NOSE_SLOT[0] + 4.2, 4.2).extrude(8))
    for x, y in PI:
        b = b.cut(cq.Workplane("XY", origin=(x, y, Z0 - 1)).circle(1.35).extrude(8))
    x, y, a = TIE
    for d in (-2.5, 2.5):
        b = b.cut(cq.Workplane("XY", origin=(x - d * math.sin(math.radians(a)), y + d * math.cos(math.radians(a)), Z0 - 1)).transformed((0, 0, a)).rect(3.4, 1.7).extrude(8))
    # 45 deg ramp where the ribbon leaves over the rear edge of its opening
    return b.cut(cq.Workplane("XZ", origin=(0, -33.0, 0)).polyline([(CHUTE_X + 0.1, ZT - 2.2), (CHUTE_X + 0.1, ZT + 0.1), (CHUTE_X - 2.2, ZT + 0.1)]).close().extrude(-21.1))


# ------------------------------------------------------------------ nose, in face axes
def cheek(y0, y1, x_root, wall, window, low):
    """Column with the camera groove, y0..y1, and behind it a triangular gusset `wall` = (ya, yb) back to x_root on the deck."""
    col = py([(C_FR, 6), (C_FR, -33.4), (0.8, UBOT), (-0.6, UBOT), (-3.6, (UBOT + 2 * low) / 3), (-3.6, 6)], y0, y1)
    top, root = nu(x_root - 6, 46), nu(x_root - 6, Z0)
    g = py([(-3.5, 6), (-3.5, low), (-5.0, low), root, top], *wall)
    return col.union(g.cut(py(tri(window, 1.0), wall[0] - 1, wall[1] + 1)))


def camera_part():
    yi = HW - C_LIP + 0.0                        # lips' inner edges
    R0, R1 = YR, YC - yi                         # right cheek
    W0, W1 = YC + yi, -5.6                       # web between camera and radar
    f = cheek(R0, R1, ROOT_R[0], (YR, YR + 3.4), [(-6.0, -14.2), (-12.0, -14.2), (-6.0, -28.0)], -33.4)
    f = f.union(cheek(W0, W1, ROOT_W[0], (-9.9, -4.6), [(-6.0, -7.8), (-14.6, -9.6), (-6.0, -28.0)], UBOT))
    n_, u_ = KEY_SCREW
    f = f.union(py([(n_ - 4.4, 4), (n_ - 4.4, u_ - 1.8), (n_ - 1.8, u_ - 4.4), (n_ + 4.2, u_ - 4.4), (n_ + 4.2, 4)], YR, YR + 5.6))
    # bar under the camera: its upper edge drops at 45 deg from each side, so it prints without a wide bridge
    h = 6.4
    bar = pn([(R1 - 0.5, -27.0), (R1, -27.0), (R1 + h, -27.0 - h), (W0 - h, -27.0 - h), (W0, -27.0), (W0 + 0.5, -27.0), (W0 + 0.5, UBOT), (R1 - 0.5, UBOT)], -0.6, C_FR)
    bar = bar.intersect(py([(C_FR, 0), (C_FR, -33.4), (0.8, UBOT), (-0.6, UBOT), (-0.6, 0)], -60, 20))
    f = f.union(bar)
    return f


def radar_part():
    ut, ub = R_U + R_H / 2, R_U - R_H / 2
    g0, g1 = R_NC - 1.0, R_NC + 1.0
    y0, y1 = -9.4, YL
    # top rail with the groove
    f = py([(R_WALL[0], 6), (R_FR, 6), (R_FR, ut - 1.2), (g1, ut - 1.2), (g1, ut + 0.3), (g0, ut + 0.3), (g0, ut - 1.2), (g0 - 1.6, ut - 1.2),
            (R_WALL[1], ut + 1.6), (R_WALL[1], ut), (R_WALL[0], ut)], y0, y1)
    # wall behind, and the chin: a sloped slab that carries the board's lower edge
    f = f.union(bx(*R_WALL, y0, y1, ub - 1.6, 1))
    s = 0.55
    u4, uw = ub + 1.2, ub + 1.2 + s * (g0 - R_WALL[1])
    f = f.union(py([(R_WALL[0], uw), (R_WALL[1], uw), (g0, u4), (g0, ub - 0.3), (R_FR, ub - 0.3 - s * (R_FR - g0)), (R_FR, ub - 3.6), (g0 + 1, ub - 4.4), (R_WALL[1], ub - 0.4), (R_WALL[0], ub - 0.4)], y0, y1))
    # inner end: V for the board's end
    f = f.union(bx(-0.5, R_FR, YC + HW - C_LIP, -5.6, ub - 3.0, 6))
    # width 1.2 mm exactly at the board's end
    pv = [(R_NC - 0.2, R_Y0 - 0.8), (R_NC + 0.2, R_Y0 - 0.8), (R_NC + 1.0, R_Y0 + 0.8), (R_NC + 1.0, -5.0), (R_NC - 1.0, -5.0), (R_NC - 1.0, R_Y0 + 0.8)]
    f = f.cut(pu(pv, ub - 0.3, ut + 0.3))
    # outer post
    f = f.union(bx(R_WALL[0] - 0.8, 1.9, R_POST[0], R_POST[1], ub - 0.4, 1))
    # windows in the wall: triangles, points down (they close themselves in print)
    a, b = -4.6, R_POST[0] - 0.4
    n = 3; w = (b - a) / n; hi, lo = ut + 0.2, ub - 0.2
    for k in range(n):
        c = a + w * (k + 0.5); t = w / 2 - 1.1
        f = f.cut(pn(tri([(c - t, hi), (c + t, hi), (c + 1.6, lo), (c - 1.6, lo)], 1.0), R_WALL[0] - 1, R_WALL[1] + 0.02))
    # triangles through the top: lighter, and the radar's plug can be reached from above
    m = 5; w = (R_POST[0] + 4.6) / m
    for k in range(m):
        c = -4.8 + w * (k + 0.5); q = w - 1.6; e = 1 if k % 2 else -1
        n_a, n_b = (R_WALL[1] + 0.3, g0 - 1.9) if e > 0 else (g0 - 1.9, R_WALL[1] + 0.3)
        f = f.cut(pu(tri([(n_a, c - q), (n_a, c + q), (n_b, c)], 0.8), ut + 0.2, 7)) if 0 < k < m - 1 else f
    return f


def lower_web():
    """Triangular frame from the camera's bottom corner up to the radar's outer end."""
    ub = R_U - R_H / 2
    p = [(-9.4, UBOT), (-5.6, UBOT), (30.0, ub - 0.4), (-9.4, ub - 0.4)]
    f = pn(p, R_WALL[0], R_WALL[1])
    w = tri([(-4.2, UBOT + 5.2), (17.5, ub - 2.9), (-4.2, ub - 2.9)], 1.2)
    return f.cut(pn(w, -9, 0))


def left_gusset():
    y0, y1 = YL - 3.4, YL
    root, top = nu(ROOT_L[0] - 6, Z0), nu(ROOT_L[0] - 6, 46)
    f = py([(R_WALL[1], 6), (R_WALL[1], -20.4), (R_WALL[0], -20.4), root, top], y0, y1)
    w = tri([(-6.6, -6.4), (-14.2, -8.4), (-6.6, -16.4)], 0.8)
    return f.cut(py(w, y0 - 1, y1 + 1))


def facets(b):
    """Cut the outside to flat facets: outer front edges, lower corners, front top edge."""
    b = b.cut(pn([(YR - 1, -27.5), (YR, -27.5), (YR + 5.6, UBOT), (YR + 5.6, UBOT - 1), (YR - 1, UBOT - 1)], -30, 20))
    b = b.cut(pu([(C_FR - 2.6, YR - 0.1), (C_FR + 0.1, YR + 2.7), (C_FR + 0.1, YR - 0.1)], -50, 10))
    b = b.cut(pu([(R_FR + 0.1, -7.7), (R_FR + 0.1, -11.4), (5.0, -11.4)], -50, 10))
    b = b.cut(pu([(R_FR + 0.1, YL - 3.6), (R_FR + 0.1, YL + 0.1), (R_FR - 3.6, YL + 0.1)], -50, 10))
    return b


def key_slots(f):
    """Windows for the camera key: through the right cheek, blind in the web. Their upper faces fall toward the web."""
    n0, n1 = KEY_N[0] - 0.25, KEY_N[1] + 0.25
    top = lambda y: KEY_TOP - KEY_SLOPE * (y - YR)
    a, b = YR - 1, -6.8
    return f.cut(py([(n0, 0), (n1, 0), (n1, -9), (n0, -9)], a, b).intersect(pn([(a, top(a)), (b, top(b)), (b, -6.6), (a, -6.6)], -9, 9)))


def final_cuts(f):
    """Everything that must stay open, cut last."""
    n_, u_ = KEY_SCREW
    f = f.cut(cy(n_, u_, M3 / 2, YR - 1, YR + 7)).cut(hexy(n_, u_, NUT_AF, YR + 5.6 - NUT_T, YR + 7))
    # lock screw and nut
    n_, u_ = LOCK_SCREW
    f = f.cut(cy(n_, u_, M3 / 2, R_POST[0] - 1, R_POST[1] + 1)).cut(hexy(n_, u_, NUT_AF, R_POST[0] - 3, R_POST[0] + NUT_T))
    # ledges behind the board
    w = HW - C_LEDGE
    f = f.cut(bx(-7, C_G0 + 0.0, YC - w, YC + w, -45, 6).cut(bx(-0.7, 1, -60, 0, -45, -27.0)))
    f = f.cut(bx(-7, 0.0, YC - w, YC + w, -30.4, 6))
    # grooves with V seats: the board stands at u = UC - HH where the V is 1 mm wide
    ub = UC - HH
    for s in (-1, 1):
        a, b = sorted((YC + s * (HW + C_SIDE), YC))
        m = (C_G0 + C_G1) / 2; q = (C_G1 - C_G0) / 2
        f = f.cut(py([(C_G0, 6), (C_G1, 6), (C_G1, ub + 0.35), (m, ub + 0.35 - q), (C_G0, ub + 0.35)], a, b))
    return f


def nose():
    f = camera_part().union(radar_part()).union(lower_web()).union(left_gusset())
    f = key_slots(final_cuts(facets(f)))
    b = cq.Workplane("XY").add(f.val().moved(FACE))
    return b.cut(cq.Workplane("XY").add(cq.Solid.makeBox(200, 200, 40, Vector(0, -100, ZT))))


def build():
    b = deck_holes(deck().union(nose()))
    return b.clean().val()


def camera_key():
    """Slides in from the right over the camera's top edge; as placed when tight."""
    n0, n1 = KEY_N
    y0, y1 = YR - KEY_GAP, -7.6 - KEY_GAP - 0.2
    top = lambda y: KEY_TOP - 0.02 - KEY_SLOPE * (y - YR)
    ut = UC + HH                                 # board's top edge
    k = py([(n0, 5), (n1, 5), (n1, -20), (n0, -20)], y0 - 1.0, y1).intersect(pn([(y0 - 1, top(y0 - 1)), (y1, top(y1)), (y1, ut - 0.7), (y0 - 1, ut - 0.7)], -9, 9))
    k = k.cut(pu([(n1 + 1, y1 - 3), (n1 + 1, y1 + 1), (n1 - 1.4, y1 + 1)], -20, 5)).cut(pu([(n0 - 1, y1 - 3), (n0 - 1, y1 + 1), (n0 + 1.4, y1 + 1)], -20, 5))
    cap = py([(n1 + 0.6, -0.6), (n1 + 0.6, -7.4), (-3.6, -13.4), (-9.6, -13.4), (-11.8, -11.2), (-11.8, -7.0), (-7.0, -2.4), (-3.0, -0.6)], y0 - 3.4, y0)
    cap = cap.faces("<Y").edges().chamfer(1.0)
    k = k.union(cap).cut(cy(KEY_SCREW[0], KEY_SCREW[1], M3 / 2, y0 - 5, y0 + 1))
    m = 0.5
    k = k.cut(py([(m - 1.3, ut - 0.8), (m + 1.3, ut - 0.8), (m + 0.1, ut + 0.4), (m - 0.1, ut + 0.4)], y0 + 0.01, y1 + 1))
    k = cq.Workplane("XY").add(k.val().moved(FACE))
    return k.cut(cq.Workplane("XY").add(cq.Solid.makeBox(200, 200, 40, Vector(0, -100, ZT)))).val()


def radar_lock():
    """Its V takes the radar's outer end; as placed when tight."""
    ut, ub = R_U + R_H / 2, R_U - R_H / 2
    ye = R_Y0 + R_L                              # the board's outer end
    y0 = YL + LOCK_GAP; y1 = y0 + 3.6
    c = py([(R_WALL[0], -4.0), (R_WALL[0] + 2.4, -1.6), (R_FR - 1.2, -1.6), (R_FR, -2.8), (R_FR, ub - 1.6), (R_FR - 2.0, ub - 3.4), (R_WALL[1], ub - 0.4), (R_WALL[0], ub + 2.0)], y0, y1)
    c = c.faces(">Y").edges().chamfer(1.0)
    c = c.union(bx(R_WALL[0], R_WALL[0] + 1.6, YL + 0.02, y0 + 0.1, ub + 2.0, -4.0))                      # heel on the post
    c = c.union(bx(2.4, R_FR - 0.3, ye - 1.2, y0 + 0.1, ub + 2.8, ut - 1.5))
    c = c.cut(pu([(R_NC - 0.2, ye + 0.8), (R_NC + 0.2, ye + 0.8), (R_NC + 1.2, ye - 1.2), (R_NC + 1.2, ye - 2), (R_NC - 1.2, ye - 2), (R_NC - 1.2, ye - 1.2)], ub - 1, ut + 1))
    c = c.cut(cy(LOCK_SCREW[0], LOCK_SCREW[1], M3 / 2, YL - 1, y1 + 1))
    return c.val().moved(FACE)


def camera_loc():
    return FACE * Location(Vector(0, YC, UC))          # upside down since front body rev H: connector at the top


def radar_loc():
    return FACE * Location(Vector(R_N, R_Y0 + R_L / 2, R_U))


def _arc(c, r, a0, a1, k=8):
    return [(c[0] + r * math.cos(math.radians(a0 + (a1 - a0) * i / k)), c[1] + r * math.sin(math.radians(a0 + (a1 - a0) * i / k))) for i in range(k + 1)]


RIBBON_R = 3.2                                   # tightest bend, under the camera


def ribbon_points():
    """(centre line points, unit width direction): 16 mm flat ribbon from the camera's connector to the Pi's camera socket nearest the USB end."""
    t = math.radians(TILT)                       # rev H: it leaves upwards, through the gap in the sensor clamp, then leans back to the run over the Ethernet jack
    a = [(XF + n * math.cos(t) + u * math.sin(t), ZT - n * math.sin(t) + u * math.cos(t)) for n, u in ((-1.4, UC + HH - 0.2), (-1.4, 0.0))]
    c = (a[1][0] - 8 * math.cos(t), a[1][1] + 8 * math.sin(t)); a += _arc(c, 8.0, -15, 30)[1:]
    a += _arc((a[-1][0] - (62.0 - a[-1][1]) * math.tan(math.radians(30)) - 8 * math.cos(math.radians(30)), 58.0), 8.0, 30, 90) + [(82.0, 66.0), (74.0, 66.0), (70.0, 66.0)]
    xs = M.pw_real(51.2, 12.0)[0]
    a += _arc((xs + 4.5, 61.5), 4.5, 90, 180) + [(xs, 56.6)]
    y0, y1 = YC, -15.5                           # it slants 6.5 mm sideways on the flat run over the Ethernet jack
    f = lambda x, z: 0.0 if z < 60 and x > 80 else min(1.0, max(0.0, (94.0 - x) / 24.0))
    return [Vector(x, y0 + (y1 - y0) * f(x, z), z) for x, z in a], Vector(0, 1, 0)


def ribbon_solid(width=16.0, th=0.3, end=11.6):
    """16 mm wide at the camera, 11.6 mm at the Pi 5 (22-way end); it narrows on the flat run."""
    p, _ = ribbon_points(); out = []
    wd = lambda v: width if v.x > 94 else max(end, end + (width - end) * (v.x - 74.0) / 20.0)
    for a, b in zip(p, p[1:]):
        d = Vector(b.x - a.x, 0, b.z - a.z); q = Vector(-d.z, 0, d.x).normalized() * (th / 2); w, w2 = Vector(0, wd(a) / 2, 0), Vector(0, wd(b) / 2, 0)
        A = cq.Wire.makePolygon([a - q - w, a + q - w, a + q + w, a - q + w], close=True)
        B_ = cq.Wire.makePolygon([b - q - w2, b + q - w2, b + q + w2, b - q + w2], close=True)
        out.append(cq.Solid.makeLoft([A, B_], True))
    return cq.Compound.makeCompound(out)


def radar_plug():
    """(point, direction) where the 4 wires leave the plug. ESTIMATE: socket on the board's back at its left end, opening to the left,
    so the wires turn round inside the bulge of the A3 Shard base."""
    p = (FACE * Location(Vector(R_N - 3.0, R_Y0 + R_L + 0.4, R_U))).toTuple()[0]
    return Vector(*p), Vector(0, 1, 0)


def tie_point():
    """Middle of the radar lead's zip-tie slots on the deck top, and the direction the lead runs there (back, then left lane S1)."""
    a = math.radians(TIE[2])
    return Vector(TIE[0], TIE[1], ZT), Vector(-math.cos(a), -math.sin(a), 0)


def assembly(name, loc):
    if name not in base.ASSY:
        base.build()
    return [(name.split()[0] + "/" + i, base.PARTS[r][0].moved(loc * l), base.PARTS[r][1]) for i, r, l in base.ASSY[name]]


def _screw(n, u, yhead, d, length):
    """M3 button screw along y with its head at yhead, pointing toward d*y, and its nut position."""
    dirv = Vector(0, d, 0)
    h = cq.Solid.makeCylinder(2.85, 1.7, Vector(n, yhead - d * 1.7, u), dirv).fuse(cq.Solid.makeCylinder(1.5, length, Vector(n, yhead, u), dirv))
    return h.cut(cq.Solid.makeCylinder(1.0, 1.0, Vector(n, yhead - d * 1.8, u), dirv)).moved(FACE)


def _nut(n, u, y0):
    return hexy(n, u, 5.5, y0, y0 + 2.4).cut(cy(n, u, 1.52, y0 - 1, y0 + 4)).val().moved(FACE)


def hardware():
    ky = YR - KEY_GAP - 3.4
    return [("Camera key screw M3x12", _screw(*KEY_SCREW, ky, 1, 12.0), STEEL), ("Camera key nut M3", _nut(*KEY_SCREW, YR + 5.6 - NUT_T + 0.05), STEEL),
            ("Radar lock screw M3x10", _screw(*LOCK_SCREW, YL + LOCK_GAP + 3.6, -1, 10.0), STEEL), ("Radar lock nut M3", _nut(*LOCK_SCREW, R_POST[0] + NUT_T - 2.45), STEEL)]


_cache = {}


def parts():
    if not _cache:
        s, k, r = build(), camera_key(), radar_lock()
        X = lambda a: (lambda q: q.rotate(Vector(0, 0, 0), Vector(1, 0, 0), a))
        _cache["p"] = [dict(name="Pi deck with camera and radar nose", shape=s, print=X(180)(s), rgb=RGB, qty=1),
                       dict(name="Camera key", shape=k, print=X(90)(k.moved(FACE.inverse)), rgb=RGB, qty=1),
                       dict(name="Radar lock", shape=r, print=X(-90)(r.moved(FACE.inverse)), rgb=RGB, qty=1)]
    return _cache["p"]


def boards():
    return assembly("Arducam IMX219 camera", camera_loc()) + assembly("HLK-LD2450 radar (optional)", radar_loc())


if __name__ == "__main__":
    from kit import *
    B = load()
    P = parts(); H = hardware(); bd = boards()
    for q in P:
        report(q["name"], q["shape"], B, printed=q["print"])
    rb = ribbon_solid()
    al = [(q["name"], q["shape"], q["rgb"]) for q in P] + H + [('ribbon', rb, (0.93, 0.9, 0.8))] + bd
    for i in range(len(al)):
        for j in range(i + 1, len(al)):
            if i >= 7 and j >= 8: continue
            v = al[i][1].intersect(al[j][1]).Volume()
            if v > 0.01: print("overlap", al[i][0], "/", al[j][0], round(v, 2))
    for o in near(rb, B, 0):
        v = rb.intersect(o["shape"]).Volume()
        if v > 0.05: print("ribbon hits", o["path"], round(v, 2))
    # the camera lowered in from above, the radar slid in from the left, both in 2 mm steps
    s = P[0]["shape"]
    mv = lambda q, y, u: q.moved(FACE * Location(Vector(0, y, u)) * FACE.inverse)
    print("camera drop-in, overlap mm3 every 2 mm:", [round(sum(s.intersect(mv(q, 0, d)).Volume() for n, q, c in bd if n.startswith("Ard")), 2) for d in range(0, 34, 2)])
    print("radar slide-in, overlap mm3 every 4 mm:", [round(sum(s.intersect(mv(q, d, 0)).Volume() for n, q, c in bd if n.startswith("HLK")), 2) for d in range(0, 52, 4)])
    print("key slide-in:", [round(s.intersect(mv(P[1]["shape"], -d, -KEY_SLOPE * 0 - 0.0)).Volume(), 2) for d in range(0, 36, 4)], "lock:", [round(s.intersect(mv(P[2]["shape"], d, 0)).Volume(), 2) for d in range(0, 12, 2)])
    # lens view 103 x 75 deg from the glass, and from 6.2 mm in front of the board (short lens)
    for nn in (base.LENS_LEN - 2, 6.2):
        L = 60.0; ul = UC + 2.54; ay, au = L * math.tan(math.radians(51.5)), L * math.tan(math.radians(37.5))
        cone = cq.Workplane("YZ", origin=(nn, YC, ul)).rect(0.02, 0.02).workplane(offset=L).rect(2 * ay, 2 * au).loft().val().moved(FACE)
        print(f"lens view from n {nn}:", [(n, round(cone.intersect(q).Volume(), 2)) for n, q, c in al[:7]])
    W = os.environ.get("NOSE_OUT", "/home/user/w/nose/")
    from PIL import Image
    o = Image.new("RGB", (2100, 1400)); 
    for i, d in enumerate([(1, -0.75, 0.45), (1, 0.7, -0.45), (-0.8, -0.6, 0.9), (0, 0, 1), (0.25, -1, 0.1), (-0.7, 0.8, -0.5)]):
        view([], al if i not in (2,) else al[:3], d, W + "v.png", W=1050, H=700); o.paste(Image.open(W + "v.png").resize((1050, 700)), ((i % 2) * 1050, (i // 2) * 700)) if i < 4 else Image.open(W + "v.png").save(W + f"v{i}.png")
    o.save(W + "s.png")
