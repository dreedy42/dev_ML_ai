"""Pi deck with camera and radar nose: one printed part held by the top plate's four front screws.

Replaces the separate Pi deck and the nose camera mount of model v5 (17 Dec, David):
  * bolts to the four front standoff screws (front posts and nose posts) with M3x12 from the kit's
    screw bag, on printed 2 mm bosses that stand in for the battery pad's thickness
  * the front pair of holes is round and locates the part; the nose pair are slots along x, because
    David's two photos put the nose screws about 3 mm further back than the traced product photo
  * the face in front of the nose holds the Arducam IMX219 AF (V2 board: 25 x 24 mm, holes 21 x 12.5,
    self-tapping M2x8 from the kit) and the HLK-LD2450 radar (15 x 44 mm, slides in from the side),
    side by side, tilted TILT degrees down to match the follow code's camera.tilt_down_deg
  * the face clears the kit's camera plates (still fitted) and stays well above the arm bumpers
Drone axes: x forward, y left, z up, mm. Printed upside down: deck top on the bed.
"""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import math

import cadquery as cq
from cadquery import Location, Vector

import model as M

TILT = 15.0                                   # camera and radar look this far below level (config/pi5.yaml)
T_FACE = 3.0
Z_DECK0, Z_DECKTOP = M.Z_DECK0, M.Z_DECKTOP   # 36, 39
BOSS_D, HOLE_D = 7.0, 3.5
NOSE_SLOT = (82.0, 87.0)                      # nose screw may sit anywhere in this x range
NOSE_SLOT_W = 3.9
# Designed round the standoffs as the maker's drawing has them (model revisions 4 and 5). The model's revision 6
# moves them to where David's photos put them, and places this part PART_DX back so its holes sit on the screws.
FRONT = [(48.8, s * 10.2) for s in (1, -1)]
NOSE_Y = 18.3
XF = 114.5                                    # face front surface, at deck-top height (set by the camera plates' rings)

# face layout, in the face's own coordinates: u up the face from deck-top height, y across, n out of the face
CAM_BOARD = (25.0, 24.0)                      # width, height
CAM_HOLES = [(s * 10.5, dz) for s in (1, -1) for dz in (2.57, -9.93)]   # from the board centre, connector edge up
CAM_CONN = (21.0, 5.5, 9.2)                   # width, height, centre above board centre (on the back)
U_CAM = -0.5 - CAM_BOARD[1] / 2               # board top edge just under the deck top: the ribbon folds straight back over the deck
GAP = 1.0
RADAR = (44.4, 15.4, 1.6)                     # channel for the 44 x 15 board: length, height, depth
RAIL, LIP, END = 2.0, 0.8, 1.5
BOSS_RAMP = 3.8          # ramp above each camera boss, for printing
ZIP_W = 2.8              # notch width for a 2.5 mm zip tie
W_FACE = 2.0 + CAM_BOARD[0] + GAP + END + RADAR[0]     # rim, camera, gap, end stop, radar channel
Y_CAM = -W_FACE / 2 + 2.0 + CAM_BOARD[0] / 2               # camera on the right, radar on the left; the pair is centred
Y_END = Y_CAM + CAM_BOARD[0] / 2 + GAP        # radar end stop
Y_FACE = (Y_CAM - CAM_BOARD[0] / 2 - 2.0, Y_END + END + RADAR[0])
U_TOP = 0.0                                   # the face ends level with the deck top, so the part prints deck-down
U_BOT = U_CAM - CAM_BOARD[1] / 2 - 2.0
U_RADAR = U_CAM
LENS = (0.0, Y_CAM, U_CAM - (CAM_BOARD[1] / 2 - 9.46))      # lens centre on the board: 9.46 mm from the far edge (V2 layout)


def face_loc():
    """Face coordinates (n, y, u) -> drone coordinates."""
    return Location(Vector(XF, 0, Z_DECKTOP)) * Location(Vector(0, 0, 0), Vector(0, 1, 0), TILT)


def to_drone(n, y, u):
    t = math.radians(TILT)
    return (XF + n * math.cos(t) + u * math.sin(t), y, Z_DECKTOP - n * math.sin(t) + u * math.cos(t))


def lbox(n0, n1, y0, y1, u0, u1):
    return cq.Workplane("XY").add(cq.Solid.makeBox(n1 - n0, y1 - y0, u1 - u0, Vector(n0, y0, u0)))


def lcyl_n(y, u, r, n0, n1):
    return cq.Workplane("YZ").workplane(offset=n0).center(y, u).circle(r).extrude(n1 - n0)


def face_part():
    y0, y1 = Y_FACE
    f = lbox(-T_FACE, 0, y0, y1, U_BOT, U_TOP).edges("|X").fillet(2.0)
    # camera: bosses behind the four holes, a window behind the board, a notch for the connector open at the top
    for dy, du in CAM_HOLES:
        f = f.union(lcyl_n(Y_CAM + dy, U_CAM + du, 2.6, -T_FACE - 2.0, -T_FACE + 0.1))
        # a ramp on the side that faces the bed when printed, so the boss grows out of the face instead of starting in mid-air
        uc = U_CAM + du
        ramp = (cq.Workplane("XZ").polyline([(-T_FACE + 0.1, uc), (-T_FACE - 2.0, uc), (-T_FACE - 2.0, uc + 2.6),
                                                                (-T_FACE + 0.1, uc + 2.6 + BOSS_RAMP)]).close()
                .extrude(-5.2).translate(Vector(0, Y_CAM + dy - 2.6, 0)))
        f = f.union(ramp)
    f = f.cut(lbox(-T_FACE - 5, 1, Y_CAM - 8.0, Y_CAM + 8.0, U_CAM - 7.5, U_CAM + 6.0))
    f = f.cut(lbox(-T_FACE - 5, 1, Y_CAM - CAM_CONN[0] / 2 - 0.4, Y_CAM + CAM_CONN[0] / 2 + 0.4, U_CAM + 6.0, U_TOP + 1))
    for dy, du in CAM_HOLES:
        f = f.cut(lcyl_n(Y_CAM + dy, U_CAM + du, 0.9, -T_FACE - 4, 1))       # 1.8 mm pilot for M2 self-tapping
    # radar: rails along both long edges and an end stop on the camera side; it slides in from the left end.
    # Lips only where they print cleanly: along the top edge and down the end stop. The bottom edge has no lip
    # (it would print in mid-air); a zip tie through notches at the open end holds that corner instead.
    h = RADAR[1] / 2
    ya, yb = Y_END, y1
    top, bot = U_RADAR + h, U_RADAR - h
    f = f.union(lbox(0, RADAR[2] + 1.2, ya, yb, top, top + RAIL))                       # upper rail
    f = f.union(lbox(RADAR[2], RADAR[2] + 1.2, ya, yb, top - LIP, top + 0.1))             # its lip over the board's top edge
    f = f.union(lbox(0, RADAR[2], ya, yb, bot - RAIL, bot))                              # lower rail, flush with the board's front
    f = f.union(lbox(0, RADAR[2] + 1.2, ya, ya + END, bot - RAIL, top + RAIL))           # end stop
    f = f.union(lbox(RADAR[2], RADAR[2] + 1.2, ya + END - 0.1, ya + END + LIP, bot, top))  # its lip down the board's end
    return f


def build():
    t = math.radians(TILT)
    # deck: the old deck's outline, widened at the front to meet the face
    y0, y1 = Y_FACE
    x_meet = XF - T_FACE / math.cos(t) - 1.0
    outline = [(2.0, -30.0), (86.0, -30.0), (91.0, y0 + 0.3), (x_meet + 2.0, y0 + 0.3),      # wide under the braces, so
               (x_meet + 2.0, y1 - 0.3), (91.0, y1 - 0.3), (86.0, 30.0), (2.0, 30.0)]         # their first layers sit on the deck
    deck = cq.Workplane("XY").workplane(offset=Z_DECK0).polyline(outline).close().extrude(M.DECK_T)
    deck = deck.edges("|Z").fillet(2.0)
    face = face_part().val().moved(face_loc())
    body = deck.union(cq.Workplane().add(face))
    # trim anything of the deck that pokes out through the face's front
    body = body.cut(cq.Workplane().add(cq.Solid.makeBox(40, 200, 80, Vector(0, -100, -40)).moved(face_loc())))
    body = body.cut(cq.Workplane().add(cq.Solid.makeBox(200, 200, 40, Vector(0, -100, Z_DECKTOP))))      # flat top for the bed
    # bosses under the deck: round at the front posts, slotted at the nose posts
    for x, y in FRONT:
        body = body.union(cq.Workplane("XY").workplane(offset=M.Z_ROOF).center(x, y).circle(BOSS_D / 2).extrude(Z_DECK0 - M.Z_ROOF + 0.1))
    for s in (1, -1):
        cx, ln = sum(NOSE_SLOT) / 2, NOSE_SLOT[1] - NOSE_SLOT[0]
        body = body.union(cq.Workplane("XY").workplane(offset=M.Z_ROOF).center(cx, s * NOSE_Y).slot2D(ln + BOSS_D, BOSS_D).extrude(Z_DECK0 - M.Z_ROOF + 0.1))
    # gussets between the deck's underside and the face's back: both ends and between camera and radar
    for ya, yb, zb in ((y0 + 0.5, y0 + 3.5, 21.0), (Y_END - 0.5, Y_END + 2.5, 21.0), (y1 - ZIP_W - 3.4, y1 - ZIP_W - 0.4, 17.0)):
        xb = XF - T_FACE / math.cos(t) - (Z_DECKTOP - zb) * math.tan(t) + 0.3
        xt = XF - T_FACE / math.cos(t) - (Z_DECKTOP - Z_DECK0) * math.tan(t) + 0.3
        tri = (cq.Workplane("XZ").workplane(offset=-yb).polyline([(93.0, Z_DECK0 + 0.1), (xt, Z_DECK0 + 0.1), (xb, zb)]).close().extrude(yb - ya))
        body = body.union(tri)
    # radar window for the parts on the board's back, open at the slide-in end so they can slide in
    h = RADAR[1] / 2
    top, bot = U_RADAR + h, U_RADAR - h
    def local_box(n0, n1, y0_, y1_, u0, u1):
        return cq.Workplane().add(cq.Solid.makeBox(n1 - n0, y1_ - y0_, u1 - u0, Vector(n0, y0_, u0)).moved(face_loc()))
    body = body.cut(local_box(-T_FACE - 1.0, 0.01, Y_END + END + 3.0, y1 + 1.0, bot + 1.2, top - 1.2))
    # zip-tie notches above and below the board at the open end, through the face, the rails and the deck's corner
    for u0, u1 in ((top - LIP - 0.2, top + 1.8), (bot - 1.8, bot + 0.2)):
        body = body.cut(local_box(-T_FACE - 3.0, RADAR[2] + 2.0, y1 - ZIP_W, y1 + 2.0, u0, u1))
    # holes: M3 through the deck and bosses, nose slots; Pi standoffs; wire window; a notch behind the camera connector
    for x, y in FRONT:
        body = body.cut(cq.Workplane("XY").workplane(offset=M.Z_ROOF - 1).center(x, y).circle(HOLE_D / 2).extrude(10))
    for s in (1, -1):
        cx, ln = sum(NOSE_SLOT) / 2, NOSE_SLOT[1] - NOSE_SLOT[0]
        body = body.cut(cq.Workplane("XY").workplane(offset=M.Z_ROOF - 1).center(cx, s * NOSE_Y).slot2D(ln + NOSE_SLOT_W, NOSE_SLOT_W).extrude(10))
    holes_w = [M.pw(x, y) for x, y in M.PI_HOLES]
    for x, y in holes_w:
        body = body.cut(cq.Workplane("XY").workplane(offset=Z_DECK0 - 1).center(x, y).circle(1.35).extrude(10))
    body = body.cut(cq.Workplane().add(cq.Solid.makeBox(12, 30, 10, Vector(27, -15, Z_DECK0 - 2))))
    cx0 = XF - T_FACE / math.cos(t) - 4.0
    body = body.cut(cq.Workplane().add(cq.Solid.makeBox(XF - cx0 - 1.0, CAM_CONN[0] + 1.6, 8, Vector(cx0, Y_CAM - CAM_CONN[0] / 2 - 0.8, Z_DECK0 - 1))))
    return body.clean()


def camera_and_radar():
    """The model v5 camera and radar parts placed on the face: [(name, shape)] in drone coordinates."""
    PARTS, ASSY = M.PARTS, M.ASSY
    out = []
    # the model builds the camera with the board's back at x = 0, centred, connector up; turn it into face coordinates
    for inst, ref, loc in ASSY["Arducam IMX219 autofocus camera"]:
        s = PARTS[ref][0].moved(face_loc() * Location(Vector(0, Y_CAM, U_CAM)) * loc)
        out.append(("Camera/" + inst, s))
    for inst, ref, loc in ASSY["HLK-LD2450 radar (optional)"]:
        s = PARTS[ref][0].moved(face_loc() * Location(Vector(0, (Y_END + END + Y_FACE[1]) / 2, U_RADAR)) * loc)
        out.append(("Radar/" + inst, s))
    return out


def to_print(shape):
    """Upside down, deck top on the bed."""
    s = shape.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 180.0)
    bb = s.BoundingBox()
    return s.translate(Vector(-bb.xmin, -bb.ymin, -bb.zmin))
