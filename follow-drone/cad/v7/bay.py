"""Follow drone rev 7: the open middle of the frame turned into an angular body. Three printed parts:
  * rear bay tub: floor and two faceted side walls between bottom and top plate, carries the 5 V converter (right) and the receiver (left)
  * side cover left / right: faceted, vented panel between the arms, pressed onto the neck and front posts from the side
Axes as base.py: x forward, y left, z up, mm.

How it goes together (top plate off):
  1. tub straight down between the rear posts; four M3x6 button heads from below
  2. converter (wires already soldered) down into its slot on the right until the finger clicks; receiver the same on the left; a 2.5 mm tie round each
  3. battery pair on the two centre saddles, tied; GPS lead pressed into the two high forks on the left; USB-C cable out under the right front beak, tied to
     the sloping front strut (tie through the front window)
  4. top plate on: the four pins on the tub enter the kit's panel holes
  5. side covers pressed on from outside (straight inward) at any time, top plate on or off; one tie round each post through the slot
"""
import os, sys, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cadquery as cq
from cadquery import Vector, Location

PRINT = (0.95, 0.42, 0.08)
LEAN = 21.0                                  # E1's lean
T21, C21, S21 = math.tan(math.radians(LEAN)), math.cos(math.radians(LEAN)), math.sin(math.radians(LEAN))
Z_BOT, Z_DECK, Z_TOP = 3.0, 12.0, 32.0       # bottom plate top, upper plate top, top plate underside
FIT_Z = 0.2                                  # height clearance under the top plate
TIE_W, TIE_T = 3.2, 1.6                      # slot for a 2.5 mm zip tie

# ---- tub
WALL, FLOOR = 1.6, 1.6
KNEE_Y, KNEE_Z = 24.0, 14.0                  # widest line of the tub
SCREWS = [(-88.0 + sx * 15.25, sy * 15.25) for sx in (1, -1) for sy in (1, -1)]
PILOT, SCREW_L = 2.6, 6.0
PINS = [(x, sy * 15.6) for x in (-93.4, -63.0) for sy in (1, -1)]
SADDLES = (-108.5, -60.0)                    # battery pair tie points
Z_BOARD = 5.0                                # lower edge of both boards
BEC_X, BEC_Y = -84.5, -9.0                   # converter centre; inboard face of its board
RX_X, RX_Y = -86.0, 9.6
BEC_SIZE, RX_SIZE = (35.0, 24.0, 5.5), (20.0, 13.0, 4.0)
PCB_BEC, PCB_RX = 1.2, 1.0                   # board thickness: ESTIMATES (from model.py)
SLOT = 2.2                                   # both board slots: loose on purpose, takes any board up to 2 mm; the boards are taped in
END_FIT, TOP_FIT = 0.4, 0.5                  # room at each end of a board, and above it under the snap hook
BEC_FIN = -79.0                              # x of the converter's snap finger and tie
GPS_FORK = (12.0, 24.5)                      # y and bottom z of the GPS lead forks
FORK_X = -65.6                               # front fork; 8 mm in front of the receiver, so its wires can go down with it

# ---- side covers
CT = 2.0                                     # wall
C_Y12 = 33.5                                 # outer face of the middle facet at z 12
POST_N, POST_F, POST_R = (-36.5, 10.2), (46.1, 9.9), 2.5
CLIP_R, CLIP_T, CLIP_OPEN = 2.55, 1.4, 4.3   # bore radius, arm, mouth
END_D = 4.6                                  # outer face of the end facets stands this far from the post centre at the top


# ---------------------------------------------------------------- helpers
def bx(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").add(cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0)))


def rpts(w, pts, r):
    """Closed polygon with corner radius r (0 = sharp; or a list, one per corner) on workplane w."""
    n = len(pts); rs = r if isinstance(r, (list, tuple)) else [r] * n
    segs = []
    for i in range(n):
        a, p, b = pts[i - 1], pts[i], pts[(i + 1) % n]
        if rs[i] <= 0:
            segs.append((p, None, p)); continue
        u = (a[0] - p[0], a[1] - p[1]); v = (b[0] - p[0], b[1] - p[1])
        lu, lv = math.hypot(*u), math.hypot(*v); u = (u[0] / lu, u[1] / lu); v = (v[0] / lv, v[1] / lv)
        h = math.acos(max(-1, min(1, u[0] * v[0] + u[1] * v[1]))) / 2
        d = rs[i] / math.tan(h); assert d < min(lu, lv), (pts, i, d)
        m = (u[0] + v[0], u[1] + v[1]); lm = math.hypot(*m); k = (rs[i] / math.sin(h) - rs[i]) / lm
        segs.append(((p[0] + u[0] * d, p[1] + u[1] * d), (p[0] + m[0] * k, p[1] + m[1] * k), (p[0] + v[0] * d, p[1] + v[1] * d)))
    w = w.moveTo(*segs[0][2])
    for s in segs[1:] + segs[:1]:
        w = w.lineTo(*s[0])
        if s[1]:
            w = w.threePointArc(s[1], s[2])
    return w.close()


def xz(pts, y0, y1, r=0):                    # prism from an (x, z) outline
    return rpts(cq.Workplane("XZ", origin=(0, y1, 0)), pts, r).extrude(y1 - y0)


def xy(pts, z0, z1, r=0):
    return rpts(cq.Workplane("XY", origin=(0, 0, z0)), pts, r).extrude(z1 - z0)


def yz(pts, x0, x1, r=0):
    return rpts(cq.Workplane("YZ", origin=(x0, 0, 0)), pts, r).extrude(x1 - x0)


def below(body, planes, off=0.0):
    """Keep the part of body behind each plane (point, outward normal), planes moved inward by off."""
    for p, n in planes:
        n = Vector(*n).normalized(); o = Vector(*p) - n * off
        xd = Vector(0, 0, 1).cross(n) if abs(n.z) < 0.99 else Vector(1, 0, 0)
        body = body.cut(cq.Workplane(cq.Plane(o, xd, n)).rect(500, 500).extrude(200))
    return body


def octagon(cx, cy, af):
    r = af / 2 / math.cos(math.pi / 8)
    return [(cx + r * math.cos(math.pi / 8 + k * math.pi / 4), cy + r * math.sin(math.pi / 8 + k * math.pi / 4)) for k in range(8)]


def mir(w):
    return w.mirror("XZ")


# ---------------------------------------------------------------- A. tub
def _tub_planes():
    """Outer faces of the left half (y > 0); the right half is its mirror image."""
    k = (0, KNEE_Y, KNEE_Z); a = math.radians(LEAN)
    return [(k, (0, C21, S21)), (k, (0, C21, -S21)),
            ((-106.5, KNEE_Y, 0), (-math.sin(a), math.cos(a), 0))]


SIDE = [(-108.0, Z_BOT), (-54.6, Z_BOT), (-62.7, 24.2), (-58.8, 28.1), (-59.8, Z_TOP - FIT_Z), (-117.0, Z_TOP - FIT_Z), (-118.3, 29.8)]
TUB_GILLS = 4                                # slanted slits in the upper face of both walls, clear of the ribs behind


def _half_shell():
    out = below(bx(-119.1, -54.6, 0, 40, Z_BOT, Z_TOP - FIT_Z), _tub_planes())
    inn = below(bx(-130, -40, -1, 40, 0, 40), _tub_planes(), WALL)
    wall = out.cut(inn).intersect(xz(SIDE, 0, 40))
    for i in range(TUB_GILLS):
        x = -91.8 + 4.4 * i; wall = wall.cut(xz([(x, 17.0), (x + 2.2, 17.0), (x + 2.2 - 10.0 * T21, 27.0), (x - 10.0 * T21, 27.0)], 10, 40, 0.6))
    # floor
    fl = out.intersect(xy([(-113.0, -1), (-113.0, 6.5), (-107.5, 13.5), (-107.5, 30), (-54.6, 30), (-54.6, 16.5), (-57.6, 13.0), (-57.6, -1)], Z_BOT, Z_BOT + FLOOR))
    return wall, fl, out


def _rib(pts, x0, x1, out):
    return yz(pts, x0, x1).intersect(out)


NUTS = os.environ.get("V7_BAY_NUTS") == "1"     # rear bay bolted through with lock nuts (True) or with M3x6 screws that cut their own thread
NUT_AF, NUT_CLEAR, BOLT_D = 5.5, 0.25, 3.3     # M3 nut across flats, room round it in total, through hole
NUT_Z, NUT_TOP = Z_BOT + 1.6, 9.0            # the nut's seat; top of its pad


def _hex(x, y, af):
    r = af / math.sqrt(3); return [(x + r * math.cos(k * math.pi / 3), y + r * math.sin(k * math.pi / 3)) for k in range(6)]      # flats face left and right


def tub(nuts=False):
    """nuts=False: four M3x6 cut their own thread from below. nuts=True: through holes, and a pocket for a lock nut in each pad."""
    wl, fl, outl = _half_shell()
    outr = mir(outl)
    t = wl.union(fl); t = t.union(mir(t))
    zf = Z_BOT + FLOOR
    # floor openings (weight): centre row, then under the boards
    for pts in ([(-103.6, -5.6), (-103.6, 5.6), (-93.4, 5.6), (-87.0, -5.6)], [(-83.0, -5.6), (-89.4, 5.6), (-65.0, 5.6), (-65.0, -5.6)],
                [(-97.5, 12.2), (-92.0, 17.4), (-80.0, 17.4), (-80.0, 12.2)]):
        t = t.cut(xy(pts, 0, zf + 1, 1.5))
    for a, b in ((-98.5, -84.0),):
        t = t.cut(xy([(a, -17.4), (a, -13.0), (b, -13.0), (b, -17.4)], 0, zf + 1, 1.0))
    # screw bosses, chamfered pads
    for x, y in SCREWS:
        t = t.union(xy(octagon(x, y, 9.4), Z_BOT, NUT_TOP) if nuts else xy(octagon(x, y, 7.4), Z_BOT, 7.6))
    # battery saddles
    for x in SADDLES:
        t = t.union(yz([(-6.6, Z_BOT), (-4.9, 6.2), (4.9, 6.2), (6.6, Z_BOT)], x - 3.2, x + 2.4))
        for s in (1, -1):
            t = t.cut(bx(x - 2.0, x + 1.2, *sorted((s * 5.3, s * 9.0)), 0, 9))
        t = t.cut(bx(x - 2.0, x + 1.2, -6, 6, 0, Z_BOT + TIE_T))
    # ---- right: converter
    x0, x1 = BEC_X - BEC_SIZE[0] / 2, BEC_X + BEC_SIZE[0] / 2
    yi, yo = BEC_Y + 0.12, BEC_Y + 0.12 - SLOT                          # slot faces
    blk = [(yi + 1.6, zf - 0.5), (yi + 1.6, 26.0), (yi, 28.0), (yo, 28.0), (yo - 1.7, 26.0), (yo - 1.7, zf - 0.5)]
    r = yz(blk, x0 - 1.7, x0 + 1.2).union(_rib([(yo, zf - 0.5), (yo, 23.0), (-22, 26.0), (-30, 20), (-30, zf - 0.5)], x0 - 1.7, x0 - 0.1, outr))
    f = yz([(yi + 1.6, zf - 0.5), (yi + 1.6, 7.2), (yo - 1.7, 7.2), (yo - 1.7, zf - 0.5)], x1 - 1.2, x1 + 1.7)      # low corner only: pads and wires stay free
    f = f.union(_rib([(-16.6, zf - 0.5), (-16.6, 20.6), (yo, 20.6 + 16.6 + yo), (yo, 28.4), (yo - 0.9, 29.3), (-30, 29.3), (-30, zf - 0.5)], x1 - 4.8, x1 - 3.2, outr))   # backs the top corner
    t = t.union(r).union(f)
    t = t.cut(bx(x0 - END_FIT, x1 + END_FIT, yo, yi, Z_BOARD - 0.05, 40))
    zt = Z_BOARD + BEC_SIZE[1] + TOP_FIT
    fin = yz([(yi, zf - 0.5), (yi, zt), (yi - 0.95, zt), (yi - 0.95, zt + 0.7), (yi + 0.3, 31.4), (yi + 1.6, 31.4), (yi + 1.6, zf + 1.2), (yi + 2.4, zf), (yi + 2.4, zf - 0.5)], BEC_FIN - 4, BEC_FIN + 4)
    fin = fin.cut(bx(BEC_FIN - TIE_W / 2, BEC_FIN + TIE_W / 2, yi + 1.0, yi + 9, 0, 40))                 # tie groove
    t = t.union(fin).cut(bx(BEC_FIN - TIE_W / 2, BEC_FIN + TIE_W / 2, -17.2, -6.2, 0, Z_BOARD - 0.1))
    # ---- left: receiver, and the GPS lead forks on its two ribs
    x0, x1 = RX_X - RX_SIZE[0] / 2, RX_X + RX_SIZE[0] / 2
    yi, yo = RX_Y - 0.12, RX_Y - 0.12 + SLOT
    gy, gz = GPS_FORK
    rib = [(yi - 1.6, zf - 0.5), (yi - 1.6, 28.4), (yi - 0.6, 29.4), (gy - 2.2, 29.4), (gy - 1.3, 28.2), (gy - 1.7, 27.4), (gy - 1.7, gz + 0.8), (gy - 0.9, gz),
           (gy + 0.9, gz), (gy + 1.7, gz + 0.8), (gy + 1.7, 27.4), (gy + 1.3, 28.2), (gy + 2.2, 29.4), (30, 29.4), (30, zf - 0.5)]
    for a in (x0 - 1.7, FORK_X):
        r = _rib(rib, a, a + 1.6, outl)
        t = t.union(r.cut(yz([(10.4, 7.4), (18.6, 7.4), (18.6, 11.5), (10.4, 21.0)], a - 1, a + 3, 1.0)) if a == FORK_X else r)
    for a, b, top in ((x0 - 1.7, x0 + 1.2, 16.0), (x1 - 1.2, x1 + 1.7, 7.2)):
        t = t.union(yz([(yi - 1.6, zf - 0.5), (yi - 1.6, top), (yo + 1.5, top), (yo + 1.5, zf - 0.5)], a, b))
    t = t.cut(bx(x0 - END_FIT, x1 + END_FIT, yi, yo, Z_BOARD - 0.05, 22))
    zt = Z_BOARD + RX_SIZE[1] + TOP_FIT
    fin = yz([(yi, zf - 0.5), (yi, zt), (yi + 0.8, zt), (yi + 0.8, zt + 0.6), (yi - 0.2, zt + 2.0), (yi - 1.4, zt + 2.0), (yi - 1.4, zf + 1.0), (yi - 2.0, zf), (yi - 2.0, zf - 0.5)], RX_X - 3.4, RX_X + 3.4)
    fin = fin.cut(bx(RX_X - TIE_W / 2, RX_X + TIE_W / 2, yi - 9, yi - 0.8, 0, 40))
    t = t.union(fin).cut(bx(RX_X - TIE_W / 2, RX_X + TIE_W / 2, 6.4, 16.0, 0, Z_BOARD - 0.1))
    # ---- pins into the top plate's panel holes: whole ones on wedges at the front; at the rear only the outer half, straight on the
    #      wall, so the converter passes them on its way down (left and right together still locate the plate both ways)
    zt = Z_TOP - FIT_Z
    for x, y in PINS:
        s = 1 if y > 0 else -1
        p = xy(octagon(x, y, 2.98), zt - 0.5, Z_TOP + 1.3).union(xy(octagon(x, y, 2.3), Z_TOP + 1.2, Z_TOP + 1.7))
        if x < -80:
            p = p.intersect(bx(x - 5, x + 5, *sorted((s * 15.5, s * 20)), 0, 50))
        else:
            w = yz([(s * 18.5, 24.5), (s * 13.2, 29.8), (s * 13.2, zt), (s * 18.5, zt)], x - 3.4, x + 3.4).intersect(outl if s > 0 else outr)
            t = t.union(w.intersect(xz(SIDE, -40, 40)))
        t = t.union(p)
    # ---- screw pilots last
    for x, y in SCREWS if nuts else ():
        t = t.cut(cq.Workplane("XY", origin=(x, y, 0)).circle(BOLT_D / 2).extrude(20)).cut(xy(_hex(x, y, NUT_AF + NUT_CLEAR), NUT_Z, 14.0))
        t = t.cut(xy(_hex(x, y, NUT_AF + NUT_CLEAR), 13.99, 14.0).faces(">Z").workplane().circle(3.3).workplane(offset=3.0).circle(0.3).loft())      # the ribs over the right pads close again in a cone that prints
    for x, y in () if nuts else SCREWS:
        t = t.cut(cq.Workplane("XY", origin=(x, y, Z_BOT - 1)).circle(PILOT / 2).extrude(4.6)).cut(
            cq.Workplane("XY", origin=(x, y, Z_BOT)).circle(1.7).workplane(offset=0.5).circle(PILOT / 2).loft())
    return t


def bec_loc():
    """Converter: long edge down, parts outward (right), solder-pad edge forward."""
    return Location(Vector(BEC_X, BEC_Y, Z_BOARD + BEC_SIZE[1] / 2), Vector(1, 0, 0), 90)


def rx_loc():
    """Receiver: long edge down, shield outward (left), solder-pad edge forward."""
    return Location(Vector(RX_X, RX_Y, Z_BOARD + RX_SIZE[1] / 2), Vector(1, 0, 0), -90)


def bec_pads():
    """Pads on the forward short edge (order and spacing are an ESTIMATE; check against the board's print)."""
    x, y = BEC_X + BEC_SIZE[0] / 2 - 1.2, BEC_Y - PCB_BEC
    return {"BAT+": (x, y, 22.5), "BAT-": (x, y, 18.5), "GND out": (x, y, 13.5), "5V out": (x, y, 9.5)}


def rx_pads():
    x, y = RX_X + RX_SIZE[0] / 2 - 1.2, RX_Y + PCB_RX
    return {n: (x, y, 8.4 + 2.2 * i) for i, n in enumerate(("GND", "5V", "RX", "TX"))}


# ---------------------------------------------------------------- B. side covers
Z0, Z1 = Z_DECK, Z_TOP - FIT_Z


PLAN = 38.0                                             # the end facets turn this far in, seen from above
TAIL_Y12 = 24.0 + 2.0 * T21                              # tail: same plane as the tub's upper side wall, so the two read as one panel
SEAM = 1.0                                               # gap between tail and tub


def _facets():
    """The left cover's outer faces: (name, point at z 12, horizontal unit normal). All lean 21 degrees."""
    a = math.radians(PLAN); d = END_D + (Z1 - Z0) * T21
    nf, nr = (math.sin(a), math.cos(a)), (-math.sin(a), math.cos(a))
    return [("mid", (0.0, C_Y12), (0.0, 1.0)), ("front", (POST_F[0] + d * nf[0], POST_F[1] + d * nf[1]), nf),
            ("rear", (POST_N[0] + d * nr[0], POST_N[1] + d * nr[1]), nr)]


LINK, LINK_T = (4.0, 28.0), 1.6                          # x range and depth of the rib behind the link under the cable notch
X_F, X_R = POST_F[0] + 1.6, POST_N[0] - 1.6             # end faces
ZG = Z0 - 0.5
GATE_F = [(7.6, ZG), (8.4, 17.6), (11.4, 20.8), (21.6, 20.8), (25.0, 17.4), (26.2, ZG)]       # motor wires, front arm
GATE_R = [(-27.8, ZG), (-27.0, 17.4), (-20.8, 20.8), (-4.4, 20.8), (-1.4, 17.6), (-0.6, ZG)]  # motor wires, rear arm
USB = [(-13.6, 15.0), (-13.6, 22.6), (-10.6, 25.8), (2.6, 25.8), (5.4, 22.8), (5.4, 18.0), (2.4, 15.0)]     # right cover: the flight controller's USB-C
NOTCH = [(10.2, 40), (10.2, 26.6), (12.2, 24.6), (21.4, 24.6), (23.4, 26.6), (23.4, 40)]    # top edge: the two cables rise to the Pi here, under the front body


def _prism_n(pts, p, n, along, r):
    """Cutter from an outline (s, z): s runs along the facet's plan line from point p, cut along its horizontal normal."""
    pl = cq.Plane(origin=(p[0] - n[0] * 14, p[1] - n[1] * 14, 0), xDir=(along[0], along[1], 0), normal=(n[0], n[1], 0))
    w = cq.Workplane(pl)
    if pl.yDir.z < 0:
        pts = [(s, -z) for s, z in pts]
    return rpts(w, pts, r).extrude(30)


def gills(s0, n, step, z0, z1, w=2.2):
    """n narrow slanted slits, leaning like everything else."""
    return [[(s0 + i * step, z0), (s0 + i * step + w, z0), (s0 + i * step + w + (z1 - z0) * T21, z1), (s0 + i * step + (z1 - z0) * T21, z1)] for i in range(n)]


def cover_body():
    pl = [((p[0], p[1], Z0), (n[0] * C21, n[1] * C21, S21)) for _, p, n in _facets()]
    pt = [((0, TAIL_Y12, Z0), (0, C21, S21))]
    edge = [(-57.99 + SEAM, Z0), (-62.7 + SEAM, 24.2), (-58.8 + SEAM, 28.1), (-59.8 + SEAM, Z1), (-34.0, Z1), (-34.0, Z0)]
    out = below(bx(X_R, X_F, 0, 40, Z0, Z1), pl).union(below(bx(-70, -34, 0, 40, Z0, Z1), pt).intersect(xz(edge, 0, 40)))
    inn = below(bx(X_R - 1, X_F - CT, -5, 45, 0, 40), pl, CT).union(below(bx(-75, -33, -5, 45, 0, 40), pt, CT))
    return out, out.cut(inn), pl


def _corner(name):
    """Plan point where an end facet meets the middle facet, halfway up."""
    zc = 21.0; dy = (zc - Z0) * T21
    F = {k: (p, n) for k, p, n in _facets()}
    p, n = F[name]; y = C_Y12 - dy; q = (p[0] - n[0] * dy, p[1] - n[1] * dy)
    return (q[0] - (y - q[1]) * n[1] / n[0], y)


def cover(usb=False):
    """Left cover. usb=True: the shape of the right one before mirroring, with the opening for the flight controller's USB-C."""
    out, c, pl = cover_body()
    for pts, r in [(GATE_F, 0.8), (GATE_R, 0.8)] + ([(USB, 0.8)] if usb else []):
        c = c.cut(xz(pts, 15, 45, [0] + [r] * (len(pts) - 2) + [0] if pts[0][1] == ZG else r))
    if usb:                                                            # no middle leg on this side: what the window leaves of it is too thin to print or to last
        c = c.cut(xz([(-20.0, ZG), (-20.8, 20.8), (-15.8, 25.8), (2.6, 25.8), (7.6, 20.8), (12.0, 20.8), (12.0, ZG)], 15, 45, 0))
    rib = below(bx(LINK[0], LINK[1], 0, 40, 20.8, Z1), pl, CT - 0.2).cut(below(bx(-90, 90, -5, 45, 0, 40), pl, CT + LINK_T))    # thicker behind the thin links
    rib = rib.intersect(yz([(26.5, 24.6), (25.3, 23.3), (25.3, 20.0), (40, 20.0), (40, 24.6)], *LINK))                  # sloped top: room for the serial wires, and it prints clean
    c = c.union(rib.cut(xz(GATE_F, 15, 45, [0] + [0.8] * 4 + [0])).cut(xz(USB, 15, 45, 0.8)) if usb else rib.cut(xz(GATE_F, 15, 45, [0] + [0.8] * 4 + [0])))
    c = c.cut(xz(NOTCH, 15, 45, 0))
    n = {k: v for k, _, v in _facets()}["front"]
    for pts in gills(2.6, 2, 4.4, 15.6, 26.4):
        c = c.cut(_prism_n(pts, _corner("front"), n, (n[1], -n[0]), 0.6))
    for i in range(4):                                                 # on the tail: the tub's row of slits carried on
        x = -54.4 + 4.4 * i; c = c.cut(xz([(x, 17.0), (x + 2.2, 17.0), (x + 2.2 - 10.0 * T21, 27.0), (x - 10.0 * T21, 27.0)], 14, 40, 0.6))
    px, py = POST_F
    c = c.cut(bx(X_F - CT - 5, X_F + 5, -5, py + POST_R + 0.6, 0, 40))
    zt = 20.6
    for (px, py), zr in ((POST_F, Z0), (POST_N, zt + TIE_W / 2 + 0.2)):       # post saddles; the rear one's rib stays above the tie and the USB-C cable
        s = xy(octagon(px, py, 2 * (CLIP_R + CLIP_T)), Z0, Z1).union(bx(px - 2.4, px + 2.4, py + CLIP_R, py + 14, zr, Z1).intersect(out))
        s = s.cut(cq.Workplane("XY", origin=(px, py, 0)).circle(CLIP_R).extrude(50))
        m = CLIP_OPEN / 2; ym = py - math.sqrt(CLIP_R ** 2 - m ** 2)
        s = s.cut(xy([(px - m, py), (px - m, ym), (px - m - 1.6, py - 5), (px + m + 1.6, py - 5), (px + m, ym), (px + m, py)], 0, 50))
        s = s.cut(yz([(py - 0.2, 29.6), (py - 6, 29.6), (py - 6, 17.6), (py - 0.2, 23.4)], px - 8, px + 8))
        c = c.union(s)
    px, py = POST_F                                                    # front tie: round post and saddle, through the panel behind it
    return c.cut(bx(px - 8, px + 8, py + CLIP_R + CLIP_T - 0.5, py + CLIP_R + CLIP_T + TIE_T - 0.5, zt - TIE_W / 2, zt + TIE_W / 2))


def open_area():
    """Share of the cover's outer faces that is open."""
    pl = [((p[0], p[1], Z0), (n[0] * C21, n[1] * C21, S21)) for _, p, n in _facets()]
    out, full, _ = cover_body(); c = cover()

    def area(w):
        a = 0
        for f in w.val().Faces():
            if f.geomType() != "PLANE": continue
            n, p = f.normalAt(), f.Center()
            for q, m in pl:
                m = Vector(*m)
                if n.dot(m) > 0.999 and abs((p - Vector(*q)).dot(m)) < 0.05: a += f.Area()
        return a
    return 1 - area(c) / area(full)


def clip_strain(t=CLIP_T):
    """Curved-beam estimate of the bending strain in a lip as the 5 mm post passes the mouth."""
    b = math.pi - math.asin(CLIP_OPEN / 2 / CLIP_R); R = CLIP_R + t / 2; c = math.cos(b); d = POST_R - CLIP_OPEN / 2
    k = b / 2 + math.sin(2 * b) / 4 - 2 * c * math.sin(b) + c * c * b
    return (1 - c) * d * t / (2 * k * R * R)


def lanes():
    """The wire lanes through these parts, as solids of the real bundle size (centre lines inside the brief's boxes)."""
    from model import run
    r = lambda pts, d: run(pts, d / 2)[0].val()
    return {"P1": r([(-20, 0, 20), (-54, 0, 18), (-60, 0, 10.4), (-117, 0, 10.4)], 8.2),
            "P3": r([(-61, -12, 22), (-58.6, -20, 24), (-52, -26.8, 27), (-10, -26.8, 28), (5, -26.8, 28)], 4.0),
            "S1": r([(-18, 0, 27), (-24, 12, 27), (-20, 18.0, 27.0), (-12, 19.3, 26.6), (13, 19.3, 26.6), (17, 21.0, 26.5), (18, 27.0, 27.0), (19, 31.0, 36.0)], 1.8),
            "S2": r([(-18, 7.5, 27), (-30, 5.2, 27), (-42, 5.2, 27), (-60, 12, 26.2), (-111, 12, 26.2)], 3.0),
            "S3": r([(-18, -9, 27), (-30, -4.5, 27), (-50, -1, 27), (-60, 5.6, 22), (-70.6, 6.2, 17), (-74.0, 11.4, 11.7)], 2.2),
            "USB plug": bx(-4.05 - 6.25, -4.05 + 6.25, -50, -18.6, 21.4 - 3.75, 21.4 + 3.75).val(),
            "P2 rear": bx(-14, -4, 21.6, 32, 17.7, 20).val(), "P2 front": bx(11, 23, 21.6, 32, 17.7, 20).val(),
            "P2 rear low": bx(-14, -4, 23, 32, 12, 18).val(), "P2 front low": bx(11, 23, 23, 32, 12, 18).val()}


# ---------------------------------------------------------------- interface
def _one(w):
    v = w.val() if isinstance(w, cq.Workplane) else w
    return v.Solids()[0] if len(v.Solids()) == 1 else v


_CACHE = {}


def flip(s):
    """Covers print standing on their straight top edge: one long footprint, and the arm openings face up, so they need no bridges."""
    return s.rotate(Vector(0, 0, 0), Vector(1, 0, 0), 180)


def parts():
    if not _CACHE:
        t, l, r = _one(tub(NUTS).clean()), _one(cover().clean()), _one(cover(True).clean()).mirror("XZ")
        _CACHE["p"] = [dict(name="Rear bay tub", shape=t, print=t, rgb=PRINT, qty=1),
                       dict(name="Side cover left", shape=l, print=flip(l), rgb=PRINT, qty=1),
                       dict(name="Side cover right", shape=r, print=flip(r), rgb=PRINT, qty=1)]
    return _CACHE["p"]


def hardware():
    import base
    if not base.ASSY:
        base.build()
    out = []
    for asm, loc in (("Matek BEC 5V", bec_loc()), ("RadioMaster XR1 receiver", rx_loc())):
        for n, pn, l in base.ASSY[asm]:
            s, rgb = base.PARTS[pn]
            out.append((n, s.moved(loc * l), rgb))
    for i, (x, y) in enumerate(SCREWS):
        s = cq.Workplane("XY", origin=(x, y, -1.65)).circle(2.85).extrude(1.65).union(cq.Workplane("XY", origin=(x, y, 0)).circle(1.5).extrude(10.0 if NUTS else SCREW_L))
        s = s.cut(cq.Workplane("XY", origin=(x, y, -1.65)).polygon(6, 2.31).extrude(1.0))
        out.append((f"Rear bay bolt M3x10 button head {i + 1}" if NUTS else f"Tub screw M3x6 button head {i + 1}", s.val(), (0.22, 0.22, 0.24)))
        if NUTS:
            out.append((f"Rear bay lock nut M3 {i + 1}", xy(_hex(x, y, NUT_AF), NUT_Z, NUT_Z + 4.0).cut(cq.Workplane("XY", origin=(x, y, 0)).circle(1.5).extrude(20)).val(), (0.75, 0.75, 0.78)))
    return out


if __name__ == "__main__":
    from kit import load, report, clashes, gaps, item, mass
    B = load(); P = parts(); H = hardware()
    for p in P:
        report(p["name"], p["shape"], B, printed=p["print"])
    hs = [item(n, s, c) for n, s, c in H]
    for p in P:
        print("own hardware vs", p["name"], ": overlaps", clashes(p["shape"], hs), " gaps", gaps(p["shape"], hs, 1.5))
        print("   other printed parts:", clashes(p["shape"], [item(q["name"], q["shape"]) for q in P if q is not p], 0.0) or "none")
    for n, s, c in H:
        x = clashes(s, B)
        if x: print("   hardware overlap", n, x)
    print("converter to frame/electronics:", gaps(H[1][1], B, 3.0), " open area %.0f %%  clip strain %.2f %% (%.2f %% at the corners)" % (100 * open_area(), 100 * clip_strain(), 100 * clip_strain(1.65)))
    # can they go in?  moved out along their way in, against everything that is there at that moment
    noTop = [o for o in B if not o["path"].startswith(("Frame/Top plate", "Frame/Battery pad", "Battery", "GPS")) and "top" not in o["path"]]
    print("tub lowered:", [(d, clashes(P[0]["shape"].translate(Vector(0, 0, d)), noTop)) for d in (1, 4, 10, 18, 26)])
    print("cover pushed in (post overlap = lips flexing):", [(d, clashes(P[1]["shape"].translate(Vector(0, d, 0)), B)) for d in (0.6, 2, 4, 8, 14)])
    tb = [item("tub", P[0]["shape"])]
    print("boards lowered (tub overlap = finger flexing):", [(d, [clashes(h[1].translate(Vector(0, 0, d)), tb, 0.05) for h in H[:4]]) for d in (0.3, 2, 8, 16, 25)])
    print("lanes:", {k: clashes(v, tb + [item(p["name"], p["shape"]) for p in P[1:]] + hs, 0.05) for k, v in lanes().items()})
    print("grams: tub", mass(P[0]["shape"]), " covers", 2 * mass(P[1]["shape"]))
