"""Follow drone: 7-inch build on the iFlight Chimera7 ECO, revision 6.

Frame: the arms, the battery pad and its slots are traced from iFlight's top-view
product photo, scaled to the published 327 mm wheelbase (see trace3.py). The plate
stack (bottom plate, arms, upper plate, 20 mm standoffs, top plate), the camera
bay and the rear mount are rebuilt from all eight product photos; match.py lays the
model over each photo to check it, and match_v5.py over David's photos of his frame.
Heights are the published plate thicknesses and 34 mm body height.
Bought parts use their published sizes (see verify.py).

Revision 5, from David's five photos of his frame: the kit's TPU side panels and its
antenna mast are not fitted, so they are left out (side_panel() is kept for reference);
the printed GPS mast bracket (gps_bracket.py) carries the GPS and the receiver antenna;
the camera is the Arducam 8MP IMX219 autofocus module; the battery lies flat in the middle.

Revision 6 (18 Dec): the parts printed on 17 Dec go on, and the front of the frame moves to where
David's photos put it.
  * Front and nose standoffs measured in his top and front photos with the fitted cameras: the front
    pair 2.7 mm further back and 0.8 mm narrower than the drawing, the nose pair 5.1 mm further back
    and 0.8 mm narrower. The nose (lugs, tip, camera plates and their slots) moves back with it.
  * GPS bracket: option C flush (../printed-parts/gps-bracket), not the first 76 mm print, so the
    battery pad is no longer trimmed.
  * Pi deck, camera and radar: one printed part, option 4 (X deck) from ../printed-parts/pi-deck-and-nose,
    held by the four front top-plate screws (now M3x12). It is built as designed and placed where its
    holes land on the real screws: PART_DX behind its design position. The camera looks 15 deg down.
  * The camera's lens sits 9.46 mm from the board edge opposite the connector (was drawn 5 mm too high).

Updated 23 Dec with the parts on the drone now:
  * GPS bracket: D3 keyed (solid arm, rim round the GPS). C flush cracked. The GPS sits straight on the platform, in the rim.
  * Pi deck, camera and radar: option 4G. The camera and the radar both slide in; the radar stands 5 mm in front of the
    face behind an M3x30 bolt; the camera is the right way up and its cable leaves through the slot under it.
  * The Pi gets its 5 V through its USB-C socket, not the header pins.
Build frame: x = forward, y = left, z = up, origin at the stack bay centre on the
underside of the bottom plate. Everything is in millimetres.
PARTS maps a part name to (shape, rgb). ASSY maps an assembly name to a list
of (instance name, part-or-assembly name, Location).
"""
import json
import math
import os
import cadquery as cq
from cadquery import Vector, Location

HERE = os.path.dirname(os.path.abspath(__file__))
TRACE = json.load(open(os.path.join(HERE, "ref", "trace.json")))

PARTS = {}
ASSY = {}

# ---------------------------------------------------------------- colours
CARBON = (0.30, 0.30, 0.32)
CARBON_TOP = (0.05, 0.05, 0.06)
PAD = (0.085, 0.085, 0.095)
PANEL = (0.15, 0.15, 0.17)
PROP = (0.52, 0.55, 0.60)
STEEL = (0.74, 0.75, 0.78)
DARK_STEEL = (0.22, 0.22, 0.24)
BELL = (0.80, 0.81, 0.84)
MOTOR_BASE = (0.12, 0.12, 0.13)
COPPER = (0.78, 0.42, 0.18)
PCB_GREEN = (0.04, 0.36, 0.17)
PCB_BLACK = (0.05, 0.05, 0.06)
CHIP = (0.17, 0.17, 0.19)
CREAM = (0.93, 0.90, 0.80)
GOLD = (0.86, 0.68, 0.24)
BATT = (0.07, 0.07, 0.08)
YELLOW = (0.96, 0.78, 0.08)
RED = (0.80, 0.08, 0.08)
BLACK = (0.04, 0.04, 0.04)
STRAP = (0.24, 0.24, 0.27)
NYLON = (0.90, 0.90, 0.88)
ORANGE = (0.95, 0.48, 0.10)
CERAMIC = (0.84, 0.79, 0.66)
GLASS = (0.10, 0.12, 0.28)
FOAM = (0.16, 0.16, 0.17)
CAP = (0.08, 0.10, 0.30)
WHITE = (0.95, 0.95, 0.95)
ANODISED = (0.17, 0.17, 0.19)
PRINT = (0.93, 0.42, 0.10)          # parts you print stand out
TPU = (0.19, 0.19, 0.205)
LABEL = (0.82, 0.83, 0.85)
VELCRO = (0.12, 0.12, 0.12)
ALU = (0.80, 0.81, 0.83)
RIBBON = (0.78, 0.62, 0.30)
BLUE = (0.10, 0.25, 0.70)
GREEN_WIRE = (0.10, 0.55, 0.25)
RASPBERRY = (0.75, 0.10, 0.28)
WEAVE = (0.17, 0.17, 0.19)
TITANIUM = (0.62, 0.62, 0.65)


# ---------------------------------------------------------------- helpers
def solids_of(obj):
    if isinstance(obj, cq.Workplane):
        out = []
        for v in obj.vals():
            if isinstance(v, cq.Shape):
                out.extend(v.Solids())
        return out
    return list(obj.Solids())


def shape_of(*objs):
    s = []
    for o in objs:
        s.extend(solids_of(o))
    return s[0] if len(s) == 1 else cq.Compound.makeCompound(s)


def part(name, color, *objs):
    shape = shape_of(*objs)
    assert shape.wrapped.Location().IsIdentity(), name
    PARTS[name] = (shape, color)
    return name


def box(cx, cy, cz, sx, sy, sz):
    solid = cq.Solid.makeBox(sx, sy, sz, Vector(cx - sx / 2, cy - sy / 2, cz - sz / 2))
    return cq.Workplane("XY").add(solid)


def cyl(cx, cy, z0, r, h):
    return cq.Workplane("XY").workplane(offset=z0).center(cx, cy).circle(r).extrude(h)


def drill(w, pts, d):
    c = cq.Workplane("XY").workplane(offset=-80).pushPoints(pts).circle(d / 2).extrude(260)
    return w.cut(c)


def slot(w, pts, length, width, angle=0):
    c = (cq.Workplane("XY").workplane(offset=-80).pushPoints(pts)
         .slot2D(length, width, angle).extrude(260))
    return w.cut(c)


def L(x=0, y=0, z=0, axis=None, angle=0):
    if axis is None:
        return Location(Vector(x, y, z))
    return Location(Vector(x, y, z), Vector(*axis), angle)


def tube(cx, cy, z0, r, h, bore):
    return cyl(cx, cy, z0, r, h).cut(cyl(cx, cy, z0 - 1, bore, h + 2))


def run(points, r):
    """A wire or cable: round segments through the points, with ball joints."""
    w = None
    for a, b in zip(points[:-1], points[1:]):
        va, vb = Vector(*a), Vector(*b)
        d = vb - va
        seg = cq.Workplane("XY").add(cq.Solid.makeCylinder(r, d.Length, va, d))
        w = seg if w is None else w.union(seg)
    for p in points[1:-1]:
        w = w.union(cq.Workplane("XY").add(
            cq.Solid.makeSphere(r, Vector(*p), Vector(0, 0, 1), -90, 90, 360)))
    return [w]


def poly(half, z0, t):
    """Plate from a half outline (y >= 0, listed rear to front), mirrored about the x axis."""
    pts = list(half) + [(x, -y) for x, y in reversed(half)]
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(t)


def sym(pts):
    return [(x, y) for x, y in pts] + [(x, -y) for x, y in pts]


def prism(pts, z0, t):
    """Flat part from a traced outline."""
    return cq.Workplane("XY").workplane(offset=z0).polyline([(p[0], p[1]) for p in pts]).close().extrude(t)


def mirrored(pts):
    return [(x, -y) for x, y in reversed(pts)]


# ---------------------------------------------------------------- layout
T_BOT, T_ARM, T_MID, T_TOP = 3.0, 6.0, 3.0, 2.0
Z_ARM = T_BOT                            # 3   arms sit on the bottom plate
Z_MID = Z_ARM + T_ARM                    # 9   underside of the upper plate
Z_DECK = Z_MID + T_MID                   # 12  stack bay floor and camera bay floor
Z_ROOF = 34.0                            # published body height
Z_TOP = Z_ROOF - T_TOP                   # 32  underside of the top plate
Z_PAD = 2.0                              # the kit's anti-slip pad, stuck on the top plate
Z_SKID = -2.0                            # underside of the arm-end bumpers: what the drone stands on

_m = TRACE["motors"]
FRONT_M = ((_m["FL"][0] + _m["FR"][0]) / 2, (_m["FL"][1] - _m["FR"][1]) / 2)
REAR_M = ((_m["RL"][0] + _m["RR"][0]) / 2, (_m["RL"][1] - _m["RR"][1]) / 2)
MOTORS = {"FL": (FRONT_M[0], FRONT_M[1]), "FR": (FRONT_M[0], -FRONT_M[1]),
          "RL": (REAR_M[0], REAR_M[1]), "RR": (REAR_M[0], -REAR_M[1])}
MOTOR_CX = (FRONT_M[0] + REAR_M[0]) / 2  # thrust centre along the frame
WHEELBASE = math.hypot(FRONT_M[0] - REAR_M[0], FRONT_M[1] + REAR_M[1])

STACK_X = 3.75                           # stack bay centre between the arm roots
STACK_PTS = [(STACK_X + sx * 15.25, sy * 15.25) for sx in (1, -1) for sy in (1, -1)]
# standoffs, read off the photos: (x, y, foot height, length)
# v6: the front and nose standoffs where David's top and front photos put them (screw heads found in each
# photo and traced back along the fitted camera rays; ../printed-parts/pi-deck-and-nose/photo_measure.py).
# The drawing had (48.8, +/-10.2) and (85.7, +/-18.3).
FRONT_XY = (46.1, 9.9)
NOSE_XY = (80.6, 18.0)
NOSE_DX = NOSE_XY[0] - 85.7               # the whole nose moves back with the nose pair: -5.1 mm
POSTS = {"Rear post": (-116.5, 12.3, Z_ARM, Z_TOP - Z_ARM), "Neck post": (-36.5, 10.2, Z_DECK, Z_TOP - Z_DECK),
         "Front post": (FRONT_XY[0], FRONT_XY[1], Z_DECK, Z_TOP - Z_DECK), "Nose post": (NOSE_XY[0], NOSE_XY[1], Z_DECK, Z_TOP - Z_DECK)}
EAR_BOLTS = {"R": (-45.0, 33.1), "F": (41.3, 39.0)}
ARM_TAIL = {"R": (-36.5, 10.2), "F": FRONT_XY}           # the inner screw each arm reaches
BC19 = [(9.5 * math.cos(math.radians(a)), 9.5 * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]
BC16 = [(8.0 * math.cos(math.radians(a)), 8.0 * math.sin(math.radians(a))) for a in (0, 90, 180, 270)]

PROP_R = 88.9                            # 7 inch
MOTOR_SEAT = 20.5                        # prop seat above the arm
Z_PROP = Z_MID + MOTOR_SEAT
BAY_HALF = 23.5                          # outer face of the side panels beside the flight stack
FIN_BREAK = Z_DECK + 9.0          # the side fins stand upright to here (clear of the ESC), then lean in
SHELL_T = 1.4                            # their wall thickness there
SLOT_Y = 5.5                             # centre of each row of top plate slots
_slots = sorted({(round(min(p[0] for p in s), 1), round(max(p[0] for p in s), 1)) for s in TRACE["top_slots"]})

NOSE_HW = 18.6                           # half-width of the nose of the top and upper plates
LUG = (85.2 + NOSE_DX, NOSE_XY[1], 4.7)  # lug centre and radius, round each nose standoff
NOTCH = (88.0 + NOSE_DX, 9.5)            # the camera notch: centre x and radius
NOSE_TIP = 89.6 + NOSE_DX
CAM_PLATE_Y = 13.0                       # the two camera plates stand at y = +/-13
CAM_PIVOT = (80.0 + NOSE_DX, 22.0)       # screw hole in each camera plate (x, z)
CAM_RING = (91.0 + NOSE_DX, 21.5, 11.5)  # the ring at the front of each camera plate: centre x, z and outer radius
CAM_PLATE_X0 = 60.0 + NOSE_DX            # rear end of the camera plates


def arm_angle(tag):
    mx, my = MOTORS[tag]
    ex, ey = EAR_BOLTS[tag[0]]
    return math.degrees(math.atan2((ey if my > 0 else -ey) - my, ex - mx))


# ---------------------------------------------------------------- layout: rear mount, mast and deck
REAR_BODY = [(-119.5, 3.0), (-139.0, 3.0), (-139.0, 12.5), (-145.0, 13.0), (-140.0, 30.0), (-131.0, 33.5), (-119.5, 33.5)]      # two legs and the antenna face
REAR_OPEN = [(-118.0, 2.9), (-146.0, 2.9), (-146.0, 13.0), (-142.4, 13.0), (-137.6, 29.0), (-118.0, 29.0)]       # the bay stays open between the legs
REAR_HOLDER = [(-140.0, 30.0), (-143.0, 32.0), (-132.0, 45.0), (-121.0, 36.0), (-121.0, 30.0)]                   # XT60 holder
XT_C = (-137.5, 38.5)                          # centre of the XT60 flange face (x, z)
XT_ANG = math.degrees(math.atan2(13.0, 11.0))  # the face leans back this far from horizontal (about 50 degrees)
XT_TILT = -XT_ANG                              # rotation about y that turns "up" into the flange's outward direction
XT_N = (-math.sin(math.radians(XT_ANG)), math.cos(math.radians(XT_ANG)))      # outward (x, z)
MAST_X0, MAST_Y, MAST_LEAN = -120.5, 18.25, 8.8      # the kit's antenna mast, rear left: base centre and rearward lean
MAST_Z0 = Z_ROOF + 2.5
TAB_Z = (50.0, 79.0)                           # centre heights of its two tabs
MAST_TOP = TAB_Z[1] + 2.5


def mast_x(z):
    return MAST_X0 - math.tan(math.radians(MAST_LEAN)) * (z - MAST_Z0)


MAST = (mast_x(TAB_Z[1]), MAST_Y)             # v4 only: the kit mast is not fitted on David's frame

# the printed GPS mast bracket: foot under the rear-left top screw, platform 63.5 mm above the top plate
import sys                                     # noqa: E402
sys.path.insert(0, os.path.join(HERE, "..", "printed-parts", "gps-bracket"))
import gps_mast_v2 as _G2                      # noqa: E402


class _GpsBracket(_G2.Geo):
    """The printed GPS bracket on the drone, D3 keyed (printed 23 Dec), under the names this model uses."""
    HOLE, Z0, FOOT_T, XR0 = _G2.HOLE, _G2.Z0, _G2.FOOT_T, _G2.XR0
    VARIANT = _G2.CURRENT

    def __init__(self):
        super().__init__(_G2.VARIANTS[self.VARIANT])
        self.PLAT_T = self.p["plat_t"]

    def build(self):
        return _G2.build(_G2.VARIANTS[self.VARIANT])


GB = _GpsBracket()
assert GB.HOLE == (POSTS["Rear post"][0], POSTS["Rear post"][1]) and GB.Z0 == Z_ROOF
GPS_X, GPS_Y = (GB.PX0 + GB.PX1) / 2, (GB.PY0 + GB.Y_OUT) / 2       # centre of the platform
GPS_Z = GB.ZP + GB.PLAT_T                      # top of the platform
GPS_PAD = 0.0 if GB.p.get("rim") else 2.0      # the flat platforms carried the GPS on a 2 mm foam pad; D3's rim holds the GPS itself
ANT_LEAN = math.degrees(math.atan2(GB.XR0 - GB.XR1, GB.ZP - GB.Z0))  # the post's rear face leans back this far
ANT_Z = GB.Z0 + 30.0                           # receiver antenna centre: zip-tied along the post
ANT_XY = (GB.xr(ANT_Z) - 3.8, GB.Y_OUT + 1.6)  # against the back of the post, just outside the platform's flare
DECK_ON_POST = {(n, s) for n in ("Front post", "Nose post") for s in ("L", "R")}     # the printed deck's M3x12 screws replace these


# ---------------------------------------------------------------- frame helpers
def sym_poly(half, z0, t):
    """Plate from a half outline (y >= 0, rear to front), mirrored about the x axis."""
    pts = list(half) + [(x, -y) for x, y in reversed(half) if abs(y) > 1e-9]
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(t)


def capsule(p, q, w, z0, t):
    d = math.hypot(q[0] - p[0], q[1] - p[1])
    ang = math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))
    s = (cq.Workplane("XY").workplane(offset=z0).center(d / 2, 0).rect(d, w).extrude(t)
         .union(cyl(0, 0, z0, w / 2, t)).union(cyl(d, 0, z0, w / 2, t)))
    return s.rotate((0, 0, 0), (0, 0, 1), ang).translate((p[0], p[1], 0))


def xz_slab(pts, y_out, t):
    """Flat part standing in an x-z plane: outline in (x, z), one face at y_out, thickness t toward -y."""
    return cq.Workplane("XZ").workplane(offset=-y_out).polyline(pts).close().extrude(t)


def xz_cyl(x, z, r, y0, y1):
    return cq.Workplane("XZ").workplane(offset=-y1).center(x, z).circle(r).extrude(y1 - y0)


def roty(obj, deg, x, z):
    """Rotate about the line through (x, z) parallel to the y axis."""
    return obj.rotate((x, 0, z), (x, 1, z), deg)


def nose_half(x0, hw0):
    """Half outline of a plate's nose from x0 forward: side, lug, front edge and half of the camera notch."""
    lx, ly, lr = LUG
    pts = [(x0, hw0), (x0 + 6.0, NOSE_HW), (79.0 + NOSE_DX, NOSE_HW)]
    for a in (150, 120, 90, 60, 30, 0, -30):
        pts.append((lx + lr * math.cos(math.radians(a)), ly + lr * math.sin(math.radians(a))))
    pts += [(NOSE_TIP, 14.6), (NOSE_TIP, NOTCH[1])]
    for a in (90, 110, 130, 150, 170, 180):
        pts.append((NOTCH[0] + NOTCH[1] * math.cos(math.radians(a)), NOTCH[1] * math.sin(math.radians(a))))
    return pts


def zigzag(cx, cz, y_out):
    """The white lightning mark on the side panels."""
    pts = [(4.8, -2.7), (1.4, 0.7), (-1.4, -0.7), (-4.8, 2.7)]
    out = None
    for (x0, z0), (x1, z1) in zip(pts[:-1], pts[1:]):
        ln, ang = math.hypot(x1 - x0, z1 - z0) + 0.9, math.degrees(math.atan2(z1 - z0, x1 - x0))
        bar = box(0, 0, 0, ln, 0.25, 1.3).rotate((0, 0, 0), (0, 1, 0), -ang).translate((cx + (x0 + x1) / 2, y_out + 0.1, cz + (z0 + z1) / 2))
        out = bar if out is None else out.union(bar)
    return out


def side_panel():
    """The left TPU side panel (y > 0) and its white markings; the right one is its mirror image."""
    yb = 19.5                                                     # rear bay wall
    rear = xz_slab([(-117.0, Z_ARM), (-62.0, Z_ARM), (-58.0, Z_DECK), (-52.0, Z_DECK), (-52.0, Z_TOP), (-117.0, Z_TOP)], yb, 2.2)
    rear = rear.cut(box(-78.0, yb - 1.0, 31.0, 10.0, 4.0, 3.0))                  # gap under the top plate
    rear = rear.cut(box(-78.5, yb, 20.0, 19.0, 1.4, 14.0))                       # label recess
    for z in (6.0, 8.0, 10.0):
        rear = rear.cut(box(-78.5, yb, z, 19.0, 1.4, 1.0))                       # vent
    for x in (-90.0, -67.0):
        rear = rear.cut(box(x, yb, 17.5, 0.9, 1.2, 30.0))                        # panel joints
    rear = rear.cut(xz_slab([(-117.5, 2.0), (-108.0, 2.0), (-117.5, 12.0)], yb + 1, 4.0))     # chamfered lower rear corner
    rear = rear.union(xz_slab([(-114.0, 9.0), (-104.0, 5.0), (-95.0, 5.0), (-92.0, 12.0), (-92.0, 29.5), (-109.0, 29.5), (-114.0, 23.0)], yb + 0.8, 1.0))
    rear = rear.union(xz_slab([(-65.5, 14.0), (-58.5, 14.0), (-54.5, 20.0), (-54.5, 30.0), (-65.5, 30.0)], yb + 0.8, 1.0))
    for x in (-93.4, -63.0):                                                    # clips over the top plate edge
        rear = rear.union(box(x, 17.8, Z_ROOF + 0.6, 12.0, 4.0, 1.2)).union(box(x, yb + 0.75, Z_TOP + 1.2, 12.0, 1.4, 3.6))
    neck = xz_slab([(-52.0, Z_DECK), (-30.0, Z_DECK), (-30.0, Z_TOP), (-52.0, Z_TOP)], 15.5, 2.0)
    web = box(-52.0, 16.4, (Z_DECK + Z_TOP) / 2, 2.0, 6.2, Z_TOP - Z_DECK)
    def fin(low, high):
        """A hollow fin: upright beside the ESC (up to FIN_BREAK), leaning in to the top plate above it."""
        skirt = cq.Workplane("XY").workplane(offset=Z_DECK + 0.6).polyline(low).close().extrude(FIN_BREAK - Z_DECK - 0.6)
        wedge = (cq.Workplane("XY").workplane(offset=FIN_BREAK).polyline(low).close()
                 .workplane(offset=Z_TOP - FIN_BREAK).polyline(high).close().loft(ruled=True))
        solid = skirt.union(wedge)
        return solid.cut(solid.translate((0, -SHELL_T, 0)))        # a skin as thick as the bay wall: the flight stack sits inside
    fin_d = fin([(-24.0, 15.5), (-7.0, 15.5), (-7.0, 23.5), (-16.0, 27.0), (-24.0, 20.0)],
                [(-30.0, 15.5), (-13.0, 15.5), (-13.0, 17.5), (-21.5, 17.5), (-30.0, 17.5)])
    mid = xz_slab([(-9.0, Z_ARM), (17.0, Z_ARM), (17.0, Z_TOP), (-9.0, Z_TOP)], BAY_HALF, SHELL_T)
    mid = mid.cut(box(6.0, BAY_HALF, 26.2, 10.0, 6.0, 4.6))                      # USB window
    boss = [(4.0 + 6.8 * math.cos(math.radians(a)), 8.6 + 5.4 * math.sin(math.radians(a))) for a in range(22, 360, 45)]
    mid = mid.union(xz_slab(boss, BAY_HALF + 1.2, 1.4))
    fin_b = fin([(17.0, 16.0), (36.0, 16.0), (36.0, 19.0), (33.0, 21.0), (25.0, 26.5), (17.0, 23.5)],
                [(25.0, 16.0), (42.0, 16.0), (42.0, 18.0), (38.0, 18.0), (31.0, 18.0), (25.0, 18.0)])
    front = xz_slab([(36.0, Z_DECK), (62.0, Z_DECK), (62.0, 19.0), (65.5, 19.0), (65.5, 26.0), (62.0, 26.0), (62.0, Z_TOP), (36.0, Z_TOP)], 18.0, 2.2)
    front = front.union(xz_slab([(41.0, 14.0), (50.0, 14.0), (54.0, 20.0), (60.0, 20.0), (60.0, 30.0), (41.0, 30.0)], 18.6, 0.8))
    panel = rear.union(neck).union(web).union(fin_d).union(mid).union(fin_b).union(front)

    marks = zigzag(-103.0, 16.5, yb + 0.8).union(zigzag(-60.0, 22.0, yb + 0.8))
    # the "//" bars lie on each fin's leaning face: y_low is the fin's outline at the bar, y0 its top edge
    for x0, dx, y0, y_low in ((24.5, 2.4, 18.0, 26.0), (27.9, 2.4, 18.0, 24.0), (-17.8, -2.4, 17.5, 25.5), (-14.4, -2.4, 17.5, 26.0)):
        ang = math.degrees(math.atan2(y_low - y0, Z_TOP - FIN_BREAK))
        zb, zt = Z_TOP - 10.5, Z_TOP - 3.5
        bar = xz_slab([(x0, zb), (x0 + 1.4, zb), (x0 + 1.4 + dx, zt), (x0 + dx, zt)], y0 + 0.5, 0.5)
        marks = marks.union(bar.rotate((0, y0, Z_TOP), (1, y0, Z_TOP), ang))
    return panel, marks


# ---------------------------------------------------------------- frame
def build_frame():
    sym = lambda x, y: [(x, y), (x, -y)]
    post_pts = {k: sym(v[0], v[1]) for k, v in POSTS.items()}
    ear_pts = [p for v in EAR_BOLTS.values() for p in sym(*v)]
    tab_slots = [(x + NOSE_DX, sy * CAM_PLATE_Y) for x in (64.0, 70.0, 76.0) for sy in (1, -1)]
    panel_screws = [(x, sy * 13.5) for x in (-93.4, -63.0) for sy in (1, -1)]

    def ears(plate, z0, t):
        for k in ("R", "F"):
            for sy in (1, -1):
                plate = plate.union(capsule((EAR_BOLTS[k][0], sy * EAR_BOLTS[k][1]), (ARM_TAIL[k][0], sy * ARM_TAIL[k][1]), 16.0, z0, t))
        return plate

    # bottom plate: rear bay floor, waist under the stack, an ear under each arm
    bottom = sym_poly([(-141.0, 0.0), (-141.0, 15.5), (-139.0, 18.5), (-58.0, 18.5), (-55.0, 19.0), (55.5, 19.0), (58.5, 16.0), (58.5, 0.0)], 0.0, T_BOT)
    bottom = ears(bottom, 0.0, T_BOT)
    bottom = drill(bottom, post_pts["Rear post"] + post_pts["Neck post"] + post_pts["Front post"] + ear_pts + STACK_PTS + panel_screws, 3.2)
    vtx = [(-88.0 + sx * h, sy * h) for h in (15.25,) for sx in (1, -1) for sy in (1, -1)]
    bottom = drill(bottom, vtx, 3.2)
    bottom = drill(bottom, [(-88.0 + sx * 10.0, sy * 10.0) for sx in (1, -1) for sy in (1, -1)], 2.1)
    bottom = drill(bottom, [(-88.0 + sx * 12.75, sy * 12.75) for sx in (1, -1) for sy in (1, -1)], 1.7)
    part("Bottom plate 3mm", CARBON, bottom)

    # upper plate: clamps the arms from above, carries the stack, and runs forward as the camera bay floor
    upper = sym_poly([(-52.0, 0.0), (-52.0, 15.0), (-49.0, 19.0), (40.0, 19.0)] + nose_half(40.0, 19.0)[1:], Z_MID, T_MID)
    upper = ears(upper, Z_MID, T_MID)
    upper = drill(upper, post_pts["Neck post"] + post_pts["Front post"] + post_pts["Nose post"] + ear_pts + STACK_PTS, 3.2)
    upper = slot(upper, [(STACK_X, 0.0)], 20.0, 14.0)
    upper = slot(upper, tab_slots, 4.0, 1.4)
    upper = slot(upper, [(63.0 + NOSE_DX, 0.0)], 7.0, 3.6, 90)
    part("Upper plate 3mm", CARBON, upper)

    # top plate: one plate from the rear mount to the nose, slotted for the battery straps
    top = sym_poly([(-119.5, 0.0), (-119.5, 18.0), (-118.0, 19.5), (-57.0, 19.5), (-52.0, 16.5), (40.0, 16.5)] + nose_half(40.0, 16.5)[1:], Z_TOP, T_TOP)
    for s in TRACE["top_slots"]:
        top = top.cut(prism(s, Z_TOP - 1.0, T_TOP + 2.0))
    top = drill(top, [p for v in post_pts.values() for p in v] + [(x, sy * 15.6) for x in (-93.4, -63.0) for sy in (1, -1)], 3.2)
    top = slot(top, tab_slots, 4.0, 1.4)
    part("Top plate 2mm", CARBON, top)

    pad = prism(TRACE["top_plate"], Z_ROOF, Z_PAD).intersect(box(-35.0, 0, Z_ROOF + Z_PAD / 2, 170.0, 31.0, Z_PAD))
    for s in TRACE["top_slots"]:
        pad = pad.cut(prism(s, Z_ROOF - 1.0, Z_PAD + 2.0))
    part("Anti-slip battery pad (kit)", PAD, pad)        # v6: the bracket's foot stops 2.4 mm short of it

    # arms: traced on the right-hand side and mirrored, each extended to its inner screw; a TPU bumper under each end
    arm_solids = []
    for tag in ("FR", "RR"):
        src = TRACE["arms"][tag]
        for side, pts, gpts in ((tag, src["carbon"], src["guard"]), (tag[0] + "L", mirrored(src["carbon"]), mirrored(src["guard"]))):
            sy = 1 if side[1] == "L" else -1
            mx, my = MOTORS[side]
            ex, ey = EAR_BOLTS[side[0]][0], sy * EAR_BOLTS[side[0]][1]
            tx, ty = ARM_TAIL[side[0]][0], sy * ARM_TAIL[side[0]][1]
            arm = prism(pts, Z_ARM, T_ARM).cut(prism(gpts, Z_ARM - 1.0, T_ARM + 2.0))      # the bumper's rim wraps the carbon
            d = math.hypot(tx - ex, ty - ey)
            ang = math.degrees(math.atan2(ty - ey, tx - ex))
            bar = (cq.Workplane("XY").workplane(offset=Z_ARM).center(d / 2, 0).rect(d, 13.0).extrude(T_ARM)
                   .union(cyl(d, 0, Z_ARM, 6.5, T_ARM)).union(cyl(0, 0, Z_ARM, 8.0, T_ARM)))
            arm = arm.union(bar.rotate((0, 0, 0), (0, 0, 1), ang).translate((ex, ey, 0)))
            a = math.radians(arm_angle(side))
            rot = lambda q: (mx + q[0] * math.cos(a) - q[1] * math.sin(a), my + q[0] * math.sin(a) + q[1] * math.cos(a))
            arm = drill(arm, [rot(q) for q in BC19 + BC16] + [(ex, ey), (tx, ty)], 3.2)
            arm = drill(arm, [(mx, my)], 9.0)
            part(f"Arm {side} 6mm", CARBON, arm)
            arm_solids.append(arm)
            skid = prism(pts, Z_SKID, Z_ARM - Z_SKID).intersect(cyl(mx, my, Z_SKID - 1.0, 23.5, 20.0))
            skid = skid.union(prism(gpts, Z_SKID, Z_MID + 0.8 - Z_SKID))
            skid = skid.cut(cyl(mx, my, Z_SKID - 1.0, 5.5, Z_ARM - Z_SKID + 1.0))
            for q in BC19:
                px, py = rot(q)
                skid = skid.cut(cyl(px, py, Z_SKID - 1.0, 3.2, Z_ARM - Z_SKID + 1.0))
            part(f"Arm bumper {side} (kit TPU)", TPU, skid)

    # v5: the kit's TPU side panels are not fitted on David's frame (photos), so they are not built here

    # rear mount: full-width body with the antenna face, a narrower XT60 holder leaning back on top, two prongs at the bottom
    hw = 18.5
    rear = xz_slab(REAR_BODY, hw, 2 * hw).union(xz_slab(REAR_HOLDER, 17.0, 34.0))
    rear = rear.cut(xz_slab(REAR_OPEN, 12.5, 25.0))
    for sy in (1, -1):                                                         # the holder's face is narrower than its back
        rear = rear.cut(box(0, sy * 6.0, 40.0, 24.0, 12.0, 30.0).rotate((0, 0, 0), (0, 0, 1), sy * 24.0).translate((-143.0, sy * 13.5, 0)))
    nx, nz = XT_N
    rear = rear.cut(roty(box(0, 0, 0, 8.3, 16.0, 20.0), XT_TILT, 0, 0).translate((XT_C[0] - nx * 8.0, 0, XT_C[1] - nz * 8.0)))    # XT60 pocket, open to the tunnel
    fa = math.degrees(math.atan2(5.0, 17.0))                                   # the antenna face leans back this far from vertical
    fc = (-142.5, 21.5)
    for y, r in ((0.0, 3.3), (8.5, 1.0), (-8.5, 1.0)):
        rear = rear.cut(roty(cyl(0, y, -5.0, r, 10.0), -(90.0 - fa), 0, 0).translate((fc[0], 0, fc[1])))
    sa = math.degrees(math.atan2(9.0, 11.0))                                   # ribs up the forward slope of the XT60 holder
    for y in range(-12, 13, 3):
        rear = rear.cut(roty(box(0, y, 0, 12.0, 1.2, 1.4), sa, 0, 0).translate((-126.5, 0, 40.5)))
    rear = rear.cut(box(-121.5, 18.25, 40.0, 11.5, 10.5, 14.0))                # the mast stands in this corner
    for sy in (1, -1):
        prong = xz_slab([(-133.0, 3.2), (-154.5, 3.2), (-158.5, 7.5), (-154.5, 11.8), (-133.0, 11.8)], sy * 14.8 + 2.0, 4.0)
        prong = prong.cut(cq.Workplane("XZ").workplane(offset=-30).center(-150.0, 7.5).slot2D(5.4, 3.4).extrude(60))
        prong = prong.cut(xz_cyl(-155.6, 7.5, 0.9, -30, 30))
        rear = rear.union(prong).union(xz_cyl(-128.0, 22.0, 3.6, sy * hw - 0.2, sy * hw + 0.2))
    part("Rear mount (kit TPU)", TPU, rear)

    # v5: the kit's antenna mast is not fitted; the printed GPS mast bracket takes its screw (see build_small)

    # camera plates: a flat rear part between the plates and a ring out in front of them
    rx, rz, rr = CAM_RING
    for sy, nm in ((1, "L"), (-1, "R")):
        y1 = sy * CAM_PLATE_Y + 1.5
        cam = xz_slab([(CAM_PLATE_X0, Z_DECK), (CAM_PLATE_X0, Z_TOP), (rx, Z_TOP), (rx, Z_DECK)], y1, 3.0).union(xz_cyl(rx, rz, rr, y1 - 3.0, y1))
        cam = cam.cut(box(80.0 + NOSE_DX, sy * CAM_PLATE_Y, Z_DECK - 3.0, 19.6, 6.0, 6.0)).cut(box(80.0 + NOSE_DX, sy * CAM_PLATE_Y, Z_TOP + 3.0, 19.6, 6.0, 6.0))   # clear of the plates
        cam = cam.cut(xz_cyl(rx + 1.0, rz, 6.2, -30, 30))
        cam = cam.cut(xz_cyl(CAM_PIVOT[0], CAM_PIVOT[1], 1.2, -30, 30)).cut(xz_cyl(68.0 + NOSE_DX, 22.0, 1.2, -30, 30))
        part(f"Camera plate {nm} 3mm", CARBON, cam)

    try:
        txt = cq.Workplane("XY").text("iFLIGHT", 3.6, 0.25, kind="bold").val()
        txt = txt.transformGeometry(cq.Matrix([[1.9, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]))
        logo = cq.Workplane("XY").add(txt).rotate((0, 0, 0), (0, 0, 1), 90).translate((74.5 + NOSE_DX, 0, Z_ROOF))
        logo = logo.union(box(68.6 + NOSE_DX, 0.9, Z_ROOF + 0.125, 3.6, 1.1, 0.25)).union(box(69.3 + NOSE_DX, -0.8, Z_ROOF + 0.125, 1.8, 1.1, 0.25))
    except Exception:
        logo = box(74.5 + NOSE_DX, 0, Z_ROOF + 0.1, 3.0, 26.0, 0.2)
    part("iFlight logo", WHITE, logo)

    head = cyl(0, 0, 0, 2.85, 1.65).faces(">Z").edges().fillet(0.6)
    head = head.cut(cq.Workplane("XY").workplane(offset=0.65).polygon(6, 2.3).extrude(2))
    part("M3 button head screw", STEEL, head)
    part("M3x12 screw", STEEL, head.union(cyl(0, 0, -12, 1.45, 12)))
    part("M2 screw head", STEEL, cyl(0, 0, 0, 1.9, 1.2))
    part("M3 countersunk screw head", STEEL, cyl(0, 0, 0, 3.0, 0.4).cut(cq.Workplane("XY").workplane(offset=0.15).polygon(6, 2.3).extrude(1)))
    part("M3x16 arm bolt", STEEL, cyl(0, 0, 0, 3.0, 0.4).union(cyl(0, 0, -11.6, 1.45, 11.6)))

    flip = (1, 0, 0), 180
    kids = [("Bottom plate", "Bottom plate 3mm", L()), ("Upper plate", "Upper plate 3mm", L()),
            ("Top plate", "Top plate 2mm", L()), ("Battery pad", "Anti-slip battery pad (kit)", L()),
            ("Camera plate L", "Camera plate L 3mm", L()), ("Camera plate R", "Camera plate R 3mm", L()),
            ("Logo", "iFlight logo", L()),
            ("Rear mount", "Rear mount (kit TPU)", L())]
    for side in ("FL", "FR", "RL", "RR"):
        kids.append((f"Arm {side}", f"Arm {side} 6mm", L()))
        kids.append((f"Arm bumper {side}", f"Arm bumper {side} (kit TPU)", L()))
    for name, (x, y, z0, h) in POSTS.items():
        pn = f"{name} M3x{h:.0f}"
        part(pn, ANODISED, tube(0, 0, 0, 2.5, h, 1.25))
        for sy, s in ((1, "L"), (-1, "R")):
            kids.append((f"{name} {s}", pn, L(x, sy * y, z0)))
            if name != "Nose post":
                kids.append((f"{name} screw {s} bottom", "M3 countersunk screw head", L(x, sy * y, 0, *flip)))
            else:
                kids.append((f"{name} screw {s} bottom", "M3 countersunk screw head", L(x, sy * y, Z_MID, *flip)))
            if (name, s) in DECK_ON_POST:
                continue
            ztop = Z_ROOF + GB.FOOT_T if (name, s) == ("Rear post", "L") else Z_ROOF      # the GPS bracket's foot sits under this screw
            kids.append((f"{name} screw {s} top", "M3 button head screw", L(x, sy * y, ztop)))
    for k, (x, y) in EAR_BOLTS.items():
        for sy, s in ((1, "L"), (-1, "R")):
            kids.append((f"Arm bolt {k}{s}", "M3x16 arm bolt", L(x, sy * y, 0, *flip)))
    # v5: no screws in the four side-panel holes of the bottom plate (none in the bottom photo; the panels are not fitted)
    for sy, s in ((1, "L"), (-1, "R")):
        kids.append((f"XT60 holder screw {s}", "M2 screw head", L(XT_C[0], sy * 11.2, XT_C[1], (0, 1, 0), XT_TILT)))
    ASSY["iFlight Chimera7 ECO frame"] = kids


# ---------------------------------------------------------------- motor (2807)
MOTOR_D, MOTOR_LEN = 33.9, 34.0


def build_motor():
    base = cyl(0, 0, 0, 11.0, 3.4).faces(">Z").edges().chamfer(0.8)
    base = drill(base, BC19, 3.0)
    for a in (0, 90, 180, 270):                                                # the four mounting ears
        base = base.union(cyl(9.5 * math.cos(math.radians(a + 45)), 9.5 * math.sin(math.radians(a + 45)), 0, 3.4, 2.6))
    base = drill(base, BC19, 3.0)
    part("Motor base", MOTOR_BASE, base)
    part("Motor stator 2807", (0.20, 0.20, 0.22), tube(0, 0, 3.6, 13.2, 9.0, 5.5))
    coils = []
    for k in range(12):
        a = math.radians(30 * k)
        c = (cq.Workplane("XY").workplane(offset=3.2).center(9.6, 0).rect(6.6, 4.6).extrude(9.8)
             .edges("|Z").fillet(1.6).rotate((0, 0, 0), (0, 0, 1), 30 * k))
        coils.append(c)
    part("Motor windings", COPPER, *coils)
    r = MOTOR_D / 2
    prof = [(r, 4.4), (r, 15.6), (r - 1.2, 17.6), (r - 4.4, 18.6), (6.0, 18.6), (6.0, MOTOR_SEAT), (4.2, MOTOR_SEAT),
            (4.2, 17.2), (r - 4.0, 17.2), (r - 1.5, 15.2), (r - 1.5, 4.4)]
    bell = cq.Workplane("XZ").polyline(prof).close().revolve(360, (0, 0, 0), (0, 1, 0))
    for k in range(6):                                                         # six open windows in the bell top
        w = (cq.Workplane("XY").workplane(offset=15.5).center(9.6, 0).rect(5.4, 7.6).extrude(6.0)
             .edges("|Z").fillet(2.2).rotate((0, 0, 0), (0, 0, 1), 60 * k + 30))
        bell = bell.cut(w)
    part("Motor bell", TITANIUM, bell)
    part("Motor magnets", (0.30, 0.30, 0.33), tube(0, 0, 4.6, r - 1.5, 10.4, r - 3.3))
    shaft = cyl(0, 0, 17.0, 4.2, 3.5).union(cyl(0, 0, 19.0, 2.5, MOTOR_LEN - 19.0))
    part("Motor shaft M5", STEEL, shaft)
    ASSY["EMAX ECO II 2807 1300KV motor"] = [(n, n, L()) for n in (
        "Motor base", "Motor stator 2807", "Motor windings", "Motor magnets", "Motor bell", "Motor shaft M5")]
    part("M3x8 motor screw", DARK_STEEL, cyl(0, 0, -1.65, 2.85, 1.65).union(cyl(0, 0, 0, 1.45, 8.0)))


def motor_wires():
    """Three 18 AWG leads per motor along the top of each arm, through the side panel to the ESC edge."""
    for tag, (mx, my) in MOTORS.items():
        sy = 1 if my > 0 else -1
        ex, ey = EAR_BOLTS[tag[0]][0], sy * EAR_BOLTS[tag[0]][1]
        px = STACK_X + (14.0 if tag[0] == "F" else -14.0)
        z = Z_MID + 1.2
        d = math.hypot(mx - ex, my - ey)
        ux, uy = (ex - mx) / d, (ey - my) / d
        solids = []
        for off in (-2.4, 0.0, 2.4):
            nx, ny = -uy * off, ux * off
            pts = [(mx + ux * 15.0 + nx, my + uy * 15.0 + ny, z), (ex + nx, ey + ny, z + 2.0),
                   (px + off, sy * 25.0, Z_DECK + 6.5), (px + off, sy * 21.0, Z_DECK + 5.8)]
            solids += run(pts, 1.0)
        part(f"Motor wires {tag}", BLACK, *solids)


# ---------------------------------------------------------------- propeller (7x4x3)
HUB_R, HUB_H = 6.75, 7.0


def build_props():
    k = PROP_R / 63.5
    st = [(5.5, 9.5, 28, 2.8, 0.0), (11 * k, 14.0, 27, 2.6, 0.6), (20 * k, 19.0, 22, 2.2, 1.0),
          (32 * k, 20.0, 16.5, 1.8, 0.3), (44 * k, 17.5, 12.5, 1.4, -1.6), (54 * k, 13.5, 10, 1.1, -4.0),
          (60.5 * k, 9.0, 9, 0.9, -6.2), (PROP_R - 0.55, 4.2, 8.5, 0.7, -7.6)]
    wires = []
    for r, c, beta, t, sw in st:
        b = math.radians(beta)
        pts = []
        n = 20
        for i in range(n):
            a = 2 * math.pi * i / n
            uu = math.cos(a) * c / 2
            vv = math.sin(a) * t / 2 * (1.0 + 0.35 * math.cos(a))
            y = uu * math.cos(b) - vv * math.sin(b) + sw
            z = uu * math.sin(b) + vv * math.cos(b) + HUB_H / 2
            pts.append(Vector(r, y, z))
        wires.append(cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)]))
    blade = cq.Solid.makeLoft(wires)
    hub = cyl(0, 0, 0, HUB_R, HUB_H).faces(">Z").edges().chamfer(0.6)
    blades = [blade.rotate(Vector(0, 0, 0), Vector(0, 0, 1), 120 * k) for k in range(3)]
    try:
        prop = hub
        for bl in blades:
            prop = prop.union(cq.Workplane("XY").add(bl))
        prop = prop.cut(cyl(0, 0, -1, 2.55, HUB_H + 2))
        body = shape_of(prop)
        assert body.isValid()
    except Exception as e:
        print("prop union failed, using separate bodies:", e)
        hub = hub.cut(cyl(0, 0, -1, 2.55, HUB_H + 2))
        body = shape_of(hub, *[cq.Workplane("XY").add(b) for b in blades])
    PARTS["HQProp 7x4x3 CCW"] = (body, PROP)
    PARTS["HQProp 7x4x3 CW"] = (body.mirror("XZ"), PROP)
    nut = cq.Workplane("XY").polygon(6, 9.2).extrude(5.0).faces(">Z").edges().chamfer(0.5)
    nut = nut.cut(cyl(0, 0, -1, 2.52, 8))
    part("M5 nylock prop nut", STEEL, nut)
    for d in ("CCW", "CW"):
        ASSY[f"Propeller {d}"] = [(f"HQProp 7x4x3 {d}", f"HQProp 7x4x3 {d}", L()),
                                  ("M5 nylock prop nut", "M5 nylock prop nut", L(0, 0, HUB_H))]


# ---------------------------------------------------------------- FC / ESC stack
ESC_X, ESC_Y, ESC_H = 43.5, 44.0, 5.2
FC_XY, FC_H = 36.0, 8.0
Z_ESC = 4.0             # ESC board underside above the deck
Z_FC = 11.0             # FC board underside above the deck
STACK_TOP = Z_FC + 1.6 + 4.8 + 0.0     # top of the FC connectors above the deck


_SP = [(sx * 15.25, sy * 15.25) for sx in (1, -1) for sy in (1, -1)]      # in the stack's own frame


def build_stack():
    stud = (cyl(0, 0, -1.65, 2.85, 1.65).faces("<Z").edges().fillet(0.6).union(cyl(0, 0, 0, 1.45, 30.0)))
    part("Stack screw M3x30", DARK_STEEL, stud)
    sp = []
    for x, y in _SP:
        sp.append(tube(x, y, 0.2, 2.75, Z_ESC - 0.6 - 0.2, 1.55))
        sp.append(tube(x, y, Z_ESC + 2.2, 2.6, Z_FC - 0.6 - (Z_ESC + 2.2), 1.55))
        hexnut = (cq.Workplane("XY").workplane(offset=Z_FC + 2.2).center(x, y).polygon(6, 6.2).extrude(2.4))
        sp.append(hexnut.cut(cyl(x, y, Z_FC, 1.55, 8)))
    part("Stack nylon spacers and nuts", NYLON, *sp)
    gum = []
    for x, y in _SP:
        for z in (Z_ESC, Z_FC):
            gum.append(tube(x, y, z - 0.6, 3.2, 0.6, 1.5))
            gum.append(tube(x, y, z, 1.97, 1.6, 1.5))
            gum.append(tube(x, y, z + 1.6, 3.2, 0.6, 1.5))
    part("Stack rubber grommets", ORANGE, *gum)

    esc = (cq.Workplane("XY").workplane(offset=Z_ESC).rect(ESC_X, ESC_Y).extrude(1.6).edges("|Z").fillet(3.5))
    esc = drill(esc, _SP, 4.0)
    part("ESC board", PCB_BLACK, esc)
    fets = []
    for sx in (1, -1):
        for sy in (1, -1):
            for k in range(3):
                fets.append(box(sx * (3.0 + 3.3 * k), sy * 12.0, Z_ESC + 1.6 + 1.15, 2.8, 5.5, 2.3))
                fets.append(box(sx * (3.0 + 3.3 * k), sy * 12.0, Z_ESC - 0.65, 2.8, 5.5, 1.3))
    fets.append(box(0, 0, Z_ESC + 1.6 + 0.6, 7, 7, 1.2))
    part("ESC components", CHIP, *fets)
    pads = []
    for sy in (1, -1):
        for x in (-10, -6, -2, 2, 6, 10):
            pads.append(box(x, sy * 20.3, Z_ESC + 1.75, 3.0, 2.6, 0.3))
    pads.append(box(-19.6, 5.0, Z_ESC + 1.75, 3.6, 4.2, 0.3))
    pads.append(box(-19.6, -5.0, Z_ESC + 1.75, 3.6, 4.2, 0.3))
    part("ESC solder pads", GOLD, *pads)
    ASSY["MicoAir 55A AM32 4in1 ESC"] = [(n, n, L()) for n in ("ESC board", "ESC components", "ESC solder pads")]

    fc = (cq.Workplane("XY").workplane(offset=Z_FC).rect(FC_XY, FC_XY).extrude(1.6).edges("|Z").fillet(4.0))
    fc = drill(fc, _SP, 4.0)
    part("FC board", PCB_BLACK, fc)
    zt = Z_FC + 1.6
    chips = [box(0, 0, zt + 0.5, 10, 10, 1.0), box(-9, 5, zt + 0.35, 4, 4, 0.7),
             box(9, -6, zt + 0.35, 3, 3, 0.7), box(7, 7, zt + 0.4, 5, 6, 0.8), box(0, 0, Z_FC - 0.8, 22, 22, 1.6)]
    part("FC chips", CHIP, *chips)
    conns = [box(-4.5, 15.6, zt + 2.4, 8, 4.2, 4.8), box(4.5, 15.6, zt + 2.4, 8, 4.2, 4.8),
             box(-4.5, -15.6, zt + 2.4, 8, 4.2, 4.8), box(4.5, -15.6, zt + 2.4, 8, 4.2, 4.8),
             box(-15.6, 5.5, zt + 2.4, 4.2, 8, 4.8)]
    part("FC connectors", CREAM, *conns)
    part("FC USB-C port", STEEL, box(14.3, 0, zt + 1.6, 7.4, 9.0, 3.2))
    ASSY["MicoAir743 V2 flight controller"] = [(n, n, L()) for n in (
        "FC board", "FC chips", "FC connectors", "FC USB-C port")]

    kids = [("ESC", "MicoAir 55A AM32 4in1 ESC", L()),
            ("Flight controller", "MicoAir743 V2 flight controller", L()),
            ("Spacers and nuts", "Stack nylon spacers and nuts", L()),
            ("Grommets", "Stack rubber grommets", L())]
    for i, (x, y) in enumerate(_SP, 1):
        kids.append((f"Stack screw {i}", "Stack screw M3x30", L(x, y, -Z_DECK)))
    ASSY["MicoAir743 V2 stack"] = kids


# ---------------------------------------------------------------- power
BATT_L, BATT_W, BATT_H = 78.0, 71.0, 39.0     # the 71 x 39 x 78 pack lying on its wide face, on top of the frame
STRAP_X = (-9.6, -67.8)                       # centres of the two pairs of top plate slots the straps use
# v6: the printed deck, and the Pi on it, sit 2.7 mm further back than designed (front standoffs from the photos),
# so the pack slides the same distance back in its straps to keep the Pi's SD-card end clear of it
BATT_X = sum(STRAP_X) / 2 + (FRONT_XY[0] - 48.8)
BATT_REAR, BATT_FRONT = BATT_X - BATT_L / 2, BATT_X + BATT_L / 2
Z_BATT = Z_ROOF + Z_PAD                       # underside of the pack
STRAP_T, STRAP_W = 1.3, 20.0


def strap_path():
    """Centre line of a strap in the YZ plane: over the pack, under it to the slots, through the top plate."""
    zt = Z_BATT + BATT_H + STRAP_T / 2 + 0.1
    zp = Z_ROOF + STRAP_T / 2 + 0.05
    zu = Z_TOP - STRAP_T / 2 - 0.05
    yo = BATT_W / 2 + STRAP_T / 2 + 0.15
    return [(-yo, zt), (yo, zt), (yo, zp), (SLOT_Y, zp), (SLOT_Y, zu), (-SLOT_Y, zu), (-SLOT_Y, zp), (-yo, zp)]


def strap_loop_length():
    p = strap_path()
    return sum(math.dist(p[i], p[(i + 1) % len(p)]) for i in range(len(p)))


def build_power():
    PARTS["Battery body"] = (shape_of(cq.Workplane("XY").add(
        cq.Solid.makeBox(BATT_L, BATT_W, BATT_H, Vector(-BATT_L / 2, -BATT_W / 2, 0))
    ).edges().fillet(3.0)), BATT)
    lab = [box(4, BATT_W / 2 + 0.05, BATT_H / 2, 46, 0.1, 22), box(4, -BATT_W / 2 - 0.05, BATT_H / 2, 46, 0.1, 22)]
    part("Battery label", LABEL, *lab)
    rel = lambda pts: [(x - BATT_X, y, z - Z_BATT) for x, y, z in pts]
    zl = Z_BATT + 30.0
    nx, nz = XT_N
    plug = (XT_C[0] + nx * 9.0, XT_C[1] + nz * 9.0)             # centre of the battery's plug, seated in the holder
    tail = (XT_C[0] + nx * 17.0, XT_C[1] + nz * 17.0)
    over = (XT_C[0] + nx * 30.0 + 10.0, XT_C[1] + nz * 30.0 + 4.0)
    red = run(rel([(BATT_REAR, 8.0, zl), (BATT_REAR - 14.0, 8.0, zl), (over[0], 3.6, over[1]), (tail[0], 3.6, tail[1])]), 2.0)
    blk = run(rel([(BATT_REAR, -8.0, zl), (BATT_REAR - 14.0, -8.0, zl), (over[0], -3.6, over[1]), (tail[0], -3.6, tail[1])]), 2.0)
    part("Battery lead +", RED, *red)
    part("Battery lead -", BLACK, *blk)
    part("XT60 battery side", YELLOW,
         roty(box(0, 0, 0, 8.1, 15.8, 16.0).edges("|Z").fillet(1.2), XT_TILT, 0, 0).translate((plug[0] - BATT_X, 0, plug[1] - Z_BATT)))
    bal = [box(-BATT_L / 2 - 7, -14, 12, 14, 9, 1.2), box(-BATT_L / 2 - 17, -14, 12, 6, 19.5, 5.75)]
    part("Balance lead JST-XH", WHITE, *bal)
    ASSY["CNHL Black 6S 2000mAh battery"] = [(n, n, L()) for n in (
        "Battery body", "Battery label", "Battery lead +", "Battery lead -",
        "XT60 battery side", "Balance lead JST-XH")]

    line = strap_path()
    for name, xc in (("Battery strap front", STRAP_X[0]), ("Battery strap rear", STRAP_X[1])):
        w = cq.Workplane("YZ").workplane(offset=xc - STRAP_W / 2).polyline(line).close()
        outer = w.offset2D(STRAP_T / 2).extrude(STRAP_W)
        inner = (cq.Workplane("YZ").workplane(offset=xc - STRAP_W / 2 - 1.0).polyline(line).close()
                 .offset2D(-STRAP_T / 2).extrude(STRAP_W + 2.0))
        part(name, STRAP, outer.cut(inner))
    part("Strap buckle", STEEL, box(0, 0, 1.0, 20, 24, 2.0))

    # XT60 lead: from the ESC battery pads along the rear bay to the rear mount's pocket
    zp = Z_DECK + Z_ESC + 1.6 + 2.0
    xe = STACK_X - 19.6
    nx, nz = XT_N
    sock = (XT_C[0] - nx * 6.0, XT_C[1] - nz * 6.0)             # centre of the frame-side connector in its pocket
    back = (XT_C[0] - nx * 15.0, XT_C[1] - nz * 15.0)
    red = run([(xe, 5.0, zp), (xe - 14.0, 3.6, zp), (-112.0, 3.6, 14.0), (back[0], 3.6, back[1])], 2.0)
    blk = run([(xe, -5.0, zp), (xe - 14.0, -3.6, zp), (-112.0, -3.6, 14.0), (back[0], -3.6, back[1])], 2.0)
    part("XT60 lead wire +", RED, *red)
    part("XT60 lead wire -", BLACK, *blk)
    part("XT60 frame side", YELLOW, roty(box(0, 0, 0, 8.1, 15.8, 14.0).edges("|Z").fillet(1.2), XT_TILT, 0, 0).translate((sock[0], 0, sock[1])))
    ASSY["XT60 lead 14AWG"] = [(n, n, L()) for n in ("XT60 lead wire +", "XT60 lead wire -", "XT60 frame side")]

    cap = (cq.Workplane("XZ").workplane(offset=-10.0).center(STACK_X - 30.0, Z_DECK + 12.5).circle(6.25).extrude(20.0))
    part("Capacitor 1000uF 35V", CAP, cap)

    # Matek BEC12S-PRO: 35 x 24 x 5.5 mm; where its parts sit on the board is an estimate
    part("Matek BEC board", PCB_BLACK, box(0, 0, 0.6, 35, 24, 1.2))
    part("Matek BEC parts", CHIP, box(-5, 0, 3.35, 13, 13, 4.3), box(9, 0, 2.2, 6, 10, 2.0))
    ASSY["Matek BEC 5V"] = [(n, n, L()) for n in ("Matek BEC board", "Matek BEC parts")]


# ---------------------------------------------------------------- Raspberry Pi 5 stack
PI_L, PI_W, PI_T = 85.0, 56.0, 1.4
PI_HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]
PI_X0 = 7.0                                    # world x of the Pi's SD-card end; USB end faces forward. Clear of the battery
PI_Y0 = -PI_W / 2
DECK_T = 3.0
PI_SO = 11.0                                   # nylon standoff under the Pi
HAT_SO = 16.0                                  # spacers supplied with the HAT
Z_DECK0 = Z_ROOF + Z_PAD                       # 36  underside of the deck, level with the top of the pad
Z_DECKTOP = Z_DECK0 + DECK_T                   # 39
Z_PI = Z_DECKTOP + PI_SO                       # 48 underside of the Pi board
Z_HAT = Z_PI + PI_T + HAT_SO                   # underside of the HAT board
HAT_L, HAT_W, HAT_T = 65.0, 56.5, 1.6
SINK_L, SINK_W, SINK_H = 42.5, 40.0, 7.0
Z_PI_TOP = Z_HAT + HAT_T + SINK_H + 1.5        # top of the HAT heatsink
DECK_X0, DECK_X1, DECK_HW = 2.0, 95.0, 30.0    # v5 deck outline (the printed deck's design still uses DECK_HW for wire runs)
# v6: the printed deck (../printed-parts/pi-deck-and-nose) was designed for the drawing's standoffs. Its front holes
# fit the screws closely along x, so on the real frame the whole part, with the Pi, camera and radar, sits this far back:
DESIGN_FRONT_XY = (48.8, 10.2)                 # front standoffs as drawn, which the printed part was designed round
PART_DX = FRONT_XY[0] - DESIGN_FRONT_XY[0]     # -2.7
DECK_SCREWS = [(x, s * y) for x, y in (FRONT_XY, NOSE_XY) for s in (1, -1)]   # four M3x12 through the part into the standoffs


def pw(x, y):
    """Pi board coordinates (origin at the SD-card corner) -> world x, y."""
    return PI_X0 + x, PI_Y0 + y


def pw_real(x, y):
    """Pi board coordinates -> world x, y on the real frame (the printed deck sits PART_DX back from its design)."""
    wx, wy = pw(x, y)
    return wx + PART_DX, wy


def build_pi():
    holes_w = [pw(x, y) for x, y in PI_HOLES]          # design positions; the instance is placed PART_DX back
    so = [tube(x, y, Z_DECKTOP, 2.5, PI_SO, 1.1) for x, y in holes_w]
    part("M2.5 nylon standoffs 11mm", NYLON, *so)

    pcb = (cq.Workplane("XY").center(PI_L / 2, PI_W / 2).rect(PI_L, PI_W).extrude(PI_T).edges("|Z").fillet(3.0))
    pcb = drill(pcb, PI_HOLES, 2.7)
    part("Pi 5 board", PCB_GREEN, pcb)
    zt = PI_T
    part("Pi 5 GPIO header", BLACK, box(32.5, 52.5, zt + 1.25, 51.0, 5.0, 2.5))
    metal = [box(78.0, 10.2, zt + 6.75, 21.0, 16.0, 13.5),                    # Ethernet
             box(79.0, 29.1, zt + 8.0, 17.5, 13.2, 16.0),                     # USB 3
             box(79.0, 47.0, zt + 8.0, 17.5, 13.2, 16.0),                     # USB 2
             box(11.2, 2.6, zt + 1.6, 9.0, 7.4, 3.2),                         # USB-C power
             box(25.8, 2.4, zt + 1.5, 6.6, 7.0, 3.0),                         # micro HDMI
             box(39.2, 2.4, zt + 1.5, 6.6, 7.0, 3.0),
             box(1.0, 28.0, -0.9, 12.0, 11.5, 1.6)]                           # microSD slot (underside)
    part("Pi 5 ports", STEEL, *metal)
    part("Pi 5 camera sockets", CREAM, box(47.0, 12.0, zt + 2.6, 2.6, 20.0, 5.2), box(51.2, 12.0, zt + 2.6, 2.6, 20.0, 5.2))
    part("Pi 5 chips", CHIP, box(29.0, 30.0, zt + 0.6, 15.0, 15.0, 1.2), box(49.0, 36.0, zt + 0.5, 9.0, 9.0, 1.0),
         box(9.0, 44.0, zt + 0.9, 12.0, 10.0, 1.8))
    part("Pi 5 PCIe socket", CREAM, box(4.6, 17.0, zt + 1.2, 3.0, 10.0, 2.4))
    ASSY["Raspberry Pi 5"] = [(n, n, L()) for n in (
        "Pi 5 board", "Pi 5 GPIO header", "Pi 5 ports", "Pi 5 camera sockets", "Pi 5 chips", "Pi 5 PCIe socket")]

    # Active Cooler: finned aluminium block with a blower, on the Pi's own push-pin holes
    fins = box(36.0, 30.0, zt + 1.0 + 1.0, 42.0, 38.0, 2.0)
    for k in range(9):
        fins = fins.union(box(18.0 + k * 3.0, 38.0, zt + 2.0 + 4.5, 1.2, 20.0, 9.0))
    part("Active Cooler heatsink", ALU, fins)
    fan = tube(42.0, 22.0, zt + 3.0, 14.0, 9.5, 5.0).union(cyl(42.0, 22.0, zt + 3.0, 5.0, 9.5))
    part("Active Cooler fan", RASPBERRY, fan)
    ASSY["Raspberry Pi Active Cooler"] = [(n, n, L()) for n in ("Active Cooler heatsink", "Active Cooler fan")]

    zh = PI_T + HAT_SO
    sp = [tube(x, y, PI_T, 2.5, HAT_SO, 1.25) for x, y in PI_HOLES]
    part("HAT spacers 16mm", STEEL, *sp)
    part("GPIO stacking header 16mm", BLACK, box(32.5, 52.5, zt + 2.5 + (HAT_SO - 2.5) / 2, 51.0, 5.0, HAT_SO - 2.5))
    pins = [box(8.37 + 2.54 * i, 52.5 + s * 1.27, zh + HAT_T + 1.75, 0.64, 0.64, 3.5) for i in range(20) for s in (1, -1)]
    part("GPIO pins above the HAT", GOLD, *pins)
    hat = (cq.Workplane("XY").workplane(offset=zh).center(HAT_L / 2, HAT_W / 2 - 0.25).rect(HAT_L, HAT_W)
           .extrude(HAT_T).edges("|Z").fillet(3.0))
    hat = drill(hat, PI_HOLES, 2.7)
    hat = hat.cut(box(32.5, 52.5, zh + 0.8, 52.0, 5.6, 4.0))                 # header pass-through
    hat = hat.cut(box(49.0, 4.0, zh + 0.8, 24.0, 5.0, 4.0))                  # camera cable slot
    part("AI HAT+ 2 board", PCB_GREEN, hat)
    part("AI HAT+ 2 chips", CHIP, box(30.0, 26.0, zh + HAT_T + 0.75, 17.0, 17.0, 1.5),
         box(50.0, 26.0, zh + HAT_T + 0.6, 10.0, 12.0, 1.2))
    sink = box(32.0, 26.0, zh + HAT_T + 1.5 + 1.0, SINK_L, SINK_W, 2.0)
    for k in range(11):
        sink = sink.union(box(12.5 + k * 3.9, 26.0, zh + HAT_T + 3.5 + (SINK_H - 2.0) / 2, 1.4, SINK_W, SINK_H - 2.0))
    part("AI HAT+ 2 heatsink", ALU, sink)
    rib = [box(2.2, 17.0, zt + (HAT_SO) / 2 + 1.0, 0.3, 9.0, HAT_SO - 2.0), box(4.6, 17.0, zh - 0.3, 5.0, 9.0, 0.3)]
    part("PCIe ribbon", RIBBON, *rib)
    ASSY["Raspberry Pi AI HAT+ 2"] = [(n, n, L()) for n in (
        "HAT spacers 16mm", "GPIO stacking header 16mm", "GPIO pins above the HAT", "AI HAT+ 2 board",
        "AI HAT+ 2 chips", "AI HAT+ 2 heatsink", "PCIe ribbon")]
    screws = [cyl(x, y, zh + HAT_T, 2.25, 1.7) for x, y in PI_HOLES]
    part("M2.5 screws", DARK_STEEL, *screws)

    ASSY["Pi 5 computer stack"] = [("Raspberry Pi 5", "Raspberry Pi 5", L()),
                                   ("Active Cooler", "Raspberry Pi Active Cooler", L()),
                                   ("AI HAT+ 2", "Raspberry Pi AI HAT+ 2", L()),
                                   ("HAT screws", "M2.5 screws", L())]


# ---------------------------------------------------------------- nose: camera and radar
CAM_HOLES = [(sy * 10.5, sz) for sy in (1, -1) for sz in (2.57, -9.93)]   # 21 x 12.5 mm pattern; the far pair is 2 mm from the board's edge opposite the connector
CAM_CONN_Z = 9.2                             # ribbon connector centre above the board centre: the camera is mounted connector-up
CAM_CONN = (21.0, 5.5)                       # connector width and height
CAM_BOARD = (1.0, 25.0, 24.0)                # board thickness, width, height (Arducam: 25 x 24)
CAM_VCM = (8.5, 8.5, 5.2)                    # autofocus motor housing: width, height, depth (estimate; 2.8 + 1.0 + 5.2 = Arducam's 9 mm)
CAM_LENS_Z = -(CAM_BOARD[2] / 2 - 9.46)      # lens centre: 9.46 mm from the edge opposite the connector (Pi Camera V2 layout)
NOSE_OPTION = "4G"                           # the printed nose shown on the drone (../printed-parts/pi-deck-and-nose/nose_opts.py)


def build_nose():
    # Arducam 8MP IMX219 autofocus (B0393): 25 x 24 mm board, about 25 x 24 x 9 mm overall (Arducam).
    # Its holes are taken as the Pi Camera V2 pattern it replaces; the motor housing size is an estimate.
    board = box(0.5, 0, 0, CAM_BOARD[0], CAM_BOARD[1], CAM_BOARD[2])
    holes = cq.Workplane("YZ").workplane(offset=-1).pushPoints(CAM_HOLES).circle(1.1).extrude(4)
    part("Camera board", PCB_BLACK, board.cut(holes))
    vcm = box(CAM_BOARD[0] + CAM_VCM[2] / 2, 0, CAM_LENS_Z, CAM_VCM[2], CAM_VCM[0], CAM_VCM[1]).edges("|X").fillet(0.6)
    vcm = vcm.cut(cq.Workplane("YZ").workplane(offset=CAM_BOARD[0] + CAM_VCM[2] - 0.6).center(0, CAM_LENS_Z).circle(2.4).extrude(1.0))
    part("Camera autofocus motor", BLACK, vcm)
    part("Camera lens", GLASS, cq.Workplane("YZ").workplane(offset=CAM_BOARD[0] + CAM_VCM[2] - 0.6).center(0, CAM_LENS_Z).circle(2.3).extrude(0.3))
    part("Camera ribbon connector", CREAM, box(-1.4, 0, CAM_CONN_Z, 2.8, CAM_CONN[0], CAM_CONN[1]))
    ASSY["Arducam IMX219 autofocus camera"] = [(n, n, L()) for n in (
        "Camera board", "Camera autofocus motor", "Camera lens", "Camera ribbon connector")]

    part("Radar board", (0.03, 0.18, 0.12), box(0.6, 0, 0, 1.2, 44, 15))
    patches = []
    for iy in range(4):
        for iz in range(4):
            patches.append(box(1.25, -15 + iy * 3.2, -4.8 + iz * 3.2, 0.12, 2.0, 2.0))
    for iz in range(4):
        patches.append(box(1.25, 4.0, -4.8 + iz * 3.2, 0.12, 2.0, 2.0))
        patches.append(box(1.25, 9.0, -4.8 + iz * 3.2, 0.12, 2.0, 2.0))
    part("Radar antenna patches", GOLD, *patches)
    part("Radar chip", CHIP, box(1.6, 16.5, 0, 0.8, 6, 6))
    ASSY["HLK-LD2450 radar (optional)"] = [(n, n, L()) for n in ("Radar board", "Radar antenna patches", "Radar chip")]


# ---------------------------------------------------------------- the printed Pi deck with camera and radar nose
NOSE = {}                                    # filled by build_printed_nose(): design object, camera and radar locations
CAMERA_CABLE_PTS = []


def build_printed_nose():
    """Option NOSE_OPTION, built as designed and placed PART_DX back, where its holes land on the real screws."""
    sys.path.insert(0, os.path.join(HERE, "..", "printed-parts", "pi-deck-and-nose"))
    import nose_opts                         # imported here: it reads this module's constants
    import deck_nose as DN
    D = [d for d in nose_opts.OPTIONS if d.key == NOSE_OPTION][0]
    part("Pi deck with camera and radar nose (3D print)", PRINT, D.build())
    shift = Location(Vector(PART_DX, 0, 0))
    turn = Location(Vector(0, 0, 0), Vector(1, 0, 0), D.CAM_TURN)
    cam = shift * D.face_loc() * Location(Vector(0, D.Y_CAM, D.U_CAM)) * turn
    NOSE.update(design=D, camera=cam)
    if D.radar:
        yc = D.radar_yc()
        NOSE["radar"] = shift * D.face_loc() * Location(Vector(getattr(D, "N_BACK", 0.0), yc, DN.U_RADAR))
    if hasattr(D, "hardware"):               # the bolt that keeps the radar in, with its nut, in design positions
        part("M3x30 radar bolt and nut", STEEL, *[cq.Workplane("XY").add(s) for _, s in D.hardware()])
        NOSE["bolt"] = shift

    # camera cable (22-way for the Pi 5): off the camera's connector, up through the opening in the deck,
    # back along the deck beside the Pi, up its side and over to the camera socket nearest the USB end
    def at(n, y, u):
        q = D.to_drone(n, y, u)
        return (q[0] + PART_DX, q[1], q[2])
    sx, _ = pw_real(51.2, 12.0)                # the socket nearer the USB end; the cable comes in from the board edge
    zc = Z_DECKTOP + 1.0
    edge_y = PI_Y0 - 2.0
    if D.CAM_TURN:                           # connector at the bottom: down, back through the slot over the bar, up behind the face
        low = D.U_CAM - CAM_BOARD[2] / 2
        us = (low + D.U_BOT) / 2
        xo = at(-D.t_face, 0.0, 0.0)[0] - D.CHUTE / 2         # middle of the opening in the deck
        pts = [at(-1.6, D.Y_CAM, low + 1.5), at(-1.6, D.Y_CAM, us), at(-D.t_face - 2.0, D.Y_CAM, us),
               (xo, D.Y_CAM, Z_DECK0 - 8.0), (xo - 2.0, D.Y_CAM, Z_DECK0), (xo - 8.0, D.Y_CAM, zc + 1.0)]
    else:                                    # connector on top: straight up through the notch in the deck
        top = D.U_CAM + CAM_BOARD[2] / 2
        pts = [at(-1.6, D.Y_CAM, top - 1.0), at(-2.0, D.Y_CAM, 0.0), (at(-2.0, D.Y_CAM, 0.0)[0] - 6.0, D.Y_CAM, zc)]
    pts += [(sx + 8.0, edge_y, zc), (sx, edge_y, zc), (sx, edge_y, Z_PI + PI_T + 3.0), (sx, PI_Y0 + 2.0, Z_PI + PI_T + 3.0)]
    CAMERA_CABLE_PTS[:] = pts
    part("Camera cable", RIBBON, *run(pts, 0.9))


# ---------------------------------------------------------------- small electronics and wiring
BEC_XY = (-71.0, 0.0)                        # the 5 V regulator, flat on the bottom plate of the rear bay (place is an estimate)


def build_small():
    part("Foam tape pad", FOAM, box(0, 0, 1.0, 16, 16, 2.0))
    part("Thin foam tape", FOAM, box(0, 0, 0.5, 12, 10, 1.0))

    part("GPS underside parts", CHIP, box(0, 0, 1.2, 15, 15, 2.4))
    part("GPS board", PCB_BLACK, box(0, 0, 3.0, 20, 20, 1.2))
    part("GPS patch antenna", CERAMIC, box(0, 0, 5.6, 18, 18, 4.0))
    part("GPS antenna plate", STEEL, box(0, 0, 7.7, 13, 13, 0.2))
    ASSY["MicoAir M10G-5883 GPS"] = [(n, n, L()) for n in (
        "GPS underside parts", "GPS board", "GPS patch antenna", "GPS antenna plate")]

    part("Receiver board", PCB_BLACK, box(0, 0, 0.5, 20, 13, 1.0))
    part("Receiver shield", STEEL, box(-2, 0, 2.0, 10, 9, 2.0))
    ASSY["RadioMaster XR1 receiver"] = [(n, n, L()) for n in ("Receiver board", "Receiver shield")]
    ant = cq.Workplane("XY").add(cq.Solid.makeCylinder(1.5, 64.0, Vector(0, -32, 0), Vector(0, 1, 0)))
    part("XR1 T antenna", BLACK, ant.union(box(0, 0, 0, 6, 7, 5)))

    rid = cq.Workplane("XY").add(cq.Solid.makeBox(30, 39, 13, Vector(-15, -19.5, 0))).edges().fillet(1.5)
    PARTS["Remote ID module"] = (shape_of(rid), (0.14, 0.14, 0.15))
    part("Remote ID label", WHITE, box(0, 0, 13.11, 18, 10, 0.2))
    ASSY["Holy Stone Remote ID"] = [(n, n, L()) for n in ("Remote ID module", "Remote ID label")]
    part("Velcro pad", VELCRO, box(0, 0, 1.0, 26, 34, 2.0))

    # indicative wire runs
    zp = Z_HAT + HAT_T + 3.0
    yo = DECK_HW + 3.0
    # 5 V from the BEC through a USB-C pigtail: out on the right of the body, up beside the deck, into the Pi's USB-C socket
    cx, cy = pw_real(11.2, -1.1)               # face of the USB-C socket, on the Pi's right edge
    cz = Z_PI + PI_T + 1.6
    part("Pi power cable (USB-C)", WHITE, *run([(-61.0, 6.0, Z_ARM + 6.5), (-60.0, -8.0, Z_ARM + 7.0), (-60.0, -21.5, 20.0), (-52.0, -26.0, 27.0),
                                                 (cx - 9.0, -29.0, 27.0), (cx - 6.0, -yo - 1.0, 33.0), (cx - 3.0, -yo - 11.0, 44.0),
                                                 (cx, cy - 22.0, cz)], 1.6),
         box(cx, cy - 11.0, cz, 10.6, 18.0, 6.0), box(cx, cy - 1.0, cz, 8.3, 2.0, 2.5))
    ux, uy = pw_real(18.0, 52.5)               # header pins 6, 8 and 10: ground, TX and RX of the link to the flight controller
    part("MAVLink serial lead (TX, RX, ground)", GREEN_WIRE, *run([(STACK_X + 8.0, 14.0, Z_DECK + 15.0), (33.0, SLOT_Y + 5.0, Z_DECK + 18.0),
                                                                     (33.0, SLOT_Y + 5.0, Z_DECKTOP + 3.0), (33.0, yo, Z_DECKTOP + 3.0),
                                                                     (33.0, yo, zp + 2.0), (ux, yo, zp + 2.0), (ux, uy, zp + 2.0)], 1.0))
    # GPS lead: off the module's front edge, out of the rim's open front, down the bracket post's front face (zip-tied
    # to it), out past the edge of the top plate, then forward through the rear bay, outboard of the neck post, to the
    # flight controller
    ym = (GB.Y_IN + GB.Y_OUT) / 2
    part("GPS lead (6 wires)", BLUE, *run([(GPS_X + 10.6, GPS_Y - 4.0, GPS_Z + GPS_PAD + 3.0), (GB.PX1 + 1.6, GPS_Y - 4.0, GPS_Z + GPS_PAD + 1.0),
                                            (GB.PX1 + 1.6, ym, GB.ZP - 8.0), (GB.xf(GB.Z0 + 54.0) + 1.4, ym, GB.Z0 + 54.0),
                                            (GB.xf(GB.Z0 + 14.0) + 1.4, ym, GB.Z0 + 14.0), (GB.XF0 + 3.0, 22.0, Z_ROOF + 2.0),
                                            (GB.XF0 + 6.0, 21.5, Z_MID + 6.0), (-90.0, 15.0, Z_MID + 8.0), (-30.0, 15.0, Z_DECK + 9.0),
                                            (-22.0, 11.0, Z_DECK + 13.0), (STACK_X - 12.0, 10.0, Z_DECK + 15.0)], 1.2))
    part("GPS mast bracket (3D print)", PRINT, GB.build())


# ---------------------------------------------------------------- mass and balance
_BRACKET_X = []


def bracket_centre_x():
    """x of the bracket's centre of volume, measured from its solid."""
    if not _BRACKET_X:
        _BRACKET_X.append(GB.build().val().Center().x)
    return _BRACKET_X[0]


def nose_centre_x():
    """x of the printed nose's centre of volume on the drone, measured from its solid. build() has to run first."""
    return PARTS["Pi deck with camera and radar nose (3D print)"][0].Center().x + PART_DX


# name: (grams, x position). Published weights where given, otherwise estimates.
def mass_table(batt_x):
    pi_x = PI_X0 + PART_DX + 36.0
    return {
        "Frame kit (published)": (357.0, TRACE["frame_centroid_x"]),
        "Less side panels and mast, not fitted (removed_mass.py)": (-26.5, -55.6),
        "GPS mast bracket, D3 keyed (slicer: 8.1 g ASA)": (8.1, bracket_centre_x()),
        "Motors x4 (published 54 g each)": (216.0, MOTOR_CX),
        "Propellers x4": (34.0, MOTOR_CX),
        "Flight stack": (30.0, STACK_X),
        "Pi 5, cooler, AI HAT+ 2, spacers": (127.0, pi_x),
        "Pi deck with camera and radar nose, option 4G (slicer: 20.6 g ASA)": (20.6, nose_centre_x()),
        "Camera and cable (estimate)": (6.0, 105.0 + PART_DX),
        "LD2450 radar (estimate)": (4.0, NOSE["radar"].toTuple()[0][0]),
        "GPS": (9.0, GPS_X),
        "Remote ID module": (20.0, batt_x),
        "Receiver, BEC, capacitor": (13.0, -70.0),
        "Wiring, XT60, straps, pad, screws": (55.0, -70.0),
        "Battery (published)": (339.0, batt_x),
    }


def balance():
    """Estimated centre of gravity, dry mass and all-up mass."""
    t = mass_table(BATT_X)
    total = sum(m for m, x in t.values())
    cg = sum(m * x for m, x in t.values()) / total
    dry = total - t["Battery (published)"][0]
    return cg, dry, total


# ---------------------------------------------------------------- top level
def build():
    build_frame()
    build_motor()
    motor_wires()
    build_props()
    build_stack()
    build_power()
    build_pi()
    build_nose()
    build_printed_nose()
    build_small()

    top = [("Frame", "iFlight Chimera7 ECO frame", L())]
    spin = {"FL": "CW", "FR": "CCW", "RL": "CCW", "RR": "CW"}       # ArduPilot Quad X
    for tag, (x, y) in MOTORS.items():
        ang = arm_angle(tag)
        top.append((f"Motor {tag}", "EMAX ECO II 2807 1300KV motor", L(x, y, Z_MID, (0, 0, 1), ang)))
        top.append((f"Propeller {tag} ({spin[tag]})", f"Propeller {spin[tag]}", L(x, y, Z_PROP)))
        top.append((f"Motor wires {tag}", f"Motor wires {tag}", L()))
        a = math.radians(ang)
        for k, (bx, by) in enumerate(BC19, 1):
            px = x + bx * math.cos(a) - by * math.sin(a)
            py = y + bx * math.sin(a) + by * math.cos(a)
            top.append((f"Motor screw {tag}{k}", "M3x8 motor screw", L(px, py, Z_ARM)))
    top.append(("Stack", "MicoAir743 V2 stack", L(STACK_X, 0, Z_DECK)))
    top.append(("Capacitor", "Capacitor 1000uF 35V", L()))
    top.append(("XT60 lead", "XT60 lead 14AWG", L()))
    top.append(("Battery", "CNHL Black 6S 2000mAh battery", L(BATT_X, 0, Z_BATT)))
    top.append(("Battery strap front", "Battery strap front", L()))
    top.append(("Battery strap rear", "Battery strap rear", L()))
    zb = Z_BATT + BATT_H + STRAP_T + 0.2
    top.append(("Strap buckle front", "Strap buckle", L(STRAP_X[0], 0, zb)))
    top.append(("Strap buckle rear", "Strap buckle", L(STRAP_X[1], 0, zb)))
    top.append(("Remote ID velcro", "Velcro pad", L(BATT_X, 0, zb + 0.6)))
    top.append(("Remote ID", "Holy Stone Remote ID", L(BATT_X, 0, zb + 2.6)))
    top.append(("Pi deck with camera and radar nose", "Pi deck with camera and radar nose (3D print)", L(PART_DX)))
    top.append(("Pi standoffs", "M2.5 nylon standoffs 11mm", L(PART_DX)))
    for i, (x, y) in enumerate(DECK_SCREWS, 1):
        top.append((f"Deck screw {i}", "M3x12 screw", L(x, y, Z_DECKTOP)))
    top.append(("Pi 5 computer stack", "Pi 5 computer stack", L(PI_X0 + PART_DX, PI_Y0, Z_PI)))
    top.append(("Camera", "Arducam IMX219 autofocus camera", NOSE["camera"]))
    top.append(("Camera cable", "Camera cable", L()))
    if "radar" in NOSE:
        top.append(("Radar (optional)", "HLK-LD2450 radar (optional)", NOSE["radar"]))
    if "bolt" in NOSE:
        top.append(("Radar bolt and nut", "M3x30 radar bolt and nut", NOSE["bolt"]))
    top.append(("GPS mast bracket", "GPS mast bracket (3D print)", L()))
    if GPS_PAD:
        top.append(("GPS foam pad", "Foam tape pad", L(GPS_X, GPS_Y, GPS_Z)))
    top.append(("GPS", "MicoAir M10G-5883 GPS", L(GPS_X, GPS_Y, GPS_Z + GPS_PAD)))
    top.append(("GPS lead", "GPS lead (6 wires)", L()))
    top.append(("Receiver tape", "Thin foam tape", L(-100.0, -6.0, Z_ARM)))
    top.append(("Receiver", "RadioMaster XR1 receiver", L(-100.0, -6.0, Z_ARM + 1.0)))
    top.append(("Receiver antenna", "XR1 T antenna", L(ANT_XY[0], ANT_XY[1], ANT_Z, (0, 1, 0), -ANT_LEAN) * L(0, 0, 0, (1, 0, 0), 90)))
    top.append(("BEC tape", "Thin foam tape", L(BEC_XY[0], BEC_XY[1], Z_ARM)))
    top.append(("BEC", "Matek BEC 5V", L(BEC_XY[0], BEC_XY[1], Z_ARM + 1.0)))
    top.append(("Pi power lead", "Pi power cable (USB-C)", L()))
    top.append(("MAVLink serial lead", "MAVLink serial lead (TX, RX, ground)", L()))
    ASSY["Follow Drone 7-inch"] = top
    return PARTS, ASSY


if __name__ == "__main__":
    build()
    print("battery x", BATT_X, "cg, dry, all-up", [round(v, 1) for v in balance()], "thrust centre", round(MOTOR_CX, 1), "strap loop", round(strap_loop_length(), 1))
    print("wheelbase", round(WHEELBASE, 1), "motors", {k: (round(v[0], 1), round(v[1], 1)) for k, v in MOTORS.items()}, "top slots", _slots)
    bad = 0
    for n, (s, c) in PARTS.items():
        ok = s.isValid()
        bad += not ok
        if not ok:
            print("INVALID", n)
    print("parts", len(PARTS), "invalid parts:", bad)
