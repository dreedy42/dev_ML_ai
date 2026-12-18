"""Lighter versions of the Pi deck + camera/radar nose (17 Dec, David: "a bit bulky, give like 10 options").

Every option keeps what made the first one fit: the four front screws (M3x12, round holes on the front
posts, slots on the nose posts), the 2 mm bosses, the deck top at z 39, and the camera 15 deg down.
What changes: the deck's pattern and thickness, whether the radar is on the face, where the camera sits,
and how much face there is. Drone axes: x forward, y left, z up, mm. Printed deck-top down.
"""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import math

import cadquery as cq
from cadquery import Location, Vector

import deck_nose as B
import model as M


def lbox(n0, n1, y0, y1, u0, u1):
    return cq.Workplane("XY").add(cq.Solid.makeBox(n1 - n0, y1 - y0, u1 - u0, Vector(n0, y0, u0)))


def lcyl_n(y, u, r, n0, n1):
    return cq.Workplane("YZ").workplane(offset=n0).center(y, u).circle(r).extrude(n1 - n0)


class Design:
    def __init__(self, key, title, radar=True, cam_y=None, deck="plate", t_deck=3.0, t_face=3.0,
                 trim=False, boss_l=2.0, half_w=30.0, rear_x=2.0, bar=7.0, xf=None):
        self.key, self.title = key, title
        self.radar, self.deck_style, self.t_deck, self.t_face = radar, deck, t_deck, t_face
        self.trim, self.boss_l, self.half_w, self.rear_x, self.bar = trim, boss_l, half_w, rear_x, bar
        self.TILT, self.Z_DECKTOP, self.Z_DECK0 = B.TILT, B.Z_DECKTOP, B.Z_DECKTOP - t_deck
        self.FRONT, self.NOSE_Y = B.FRONT, B.NOSE_Y
        # David's top and front photos, screws measured with the fitted cameras: front pair 19.5-19.9 apart (drawing 20.4),
        # nose pair 35.5-36.4 (36.6), front to nose 33.8-35.1 along the drone (36.9). So: the front holes are short slots
        # across the drone (+-0.55 mm), and the nose slots run 80-87: nose screws 31.2-38.2 mm in front of the front pair
        self.NOSE_SLOT, self.NOSE_SLOT_W = (80.0, 87.0), 4.2
        self.FRONT_SLOT = 4.6                                   # length across the drone of the 3.5 mm front holes
        self.XF = B.XF if xf is None else xf
        self.U_CAM, self.U_BOT = B.U_CAM, B.U_BOT
        self.Y_END = None
        if radar:
            self.Y_CAM, self.Y_END, self.Y_FACE = B.Y_CAM, B.Y_END, B.Y_FACE
        elif cam_y is None:                                     # camera where it is now, on the right
            self.Y_CAM = B.Y_CAM
            self.Y_FACE = (B.Y_CAM - B.CAM_BOARD[0] / 2 - 2.0, B.Y_CAM + B.CAM_BOARD[0] / 2 + 4.0)
        else:                                                   # camera on the centre line
            self.Y_CAM = cam_y
            self.Y_FACE = (cam_y - 20.0, cam_y + 20.0)          # ears outside the kit's camera plates carry the braces
        self.LENS = (0.0, self.Y_CAM, self.U_CAM - (B.CAM_BOARD[1] / 2 - 9.46))

    def face_loc(self):
        return Location(Vector(self.XF, 0, self.Z_DECKTOP)) * Location(Vector(0, 0, 0), Vector(0, 1, 0), self.TILT)

    def to_drone(self, n, y, u):
        t = math.radians(self.TILT)
        return (self.XF + n * math.cos(t) + u * math.sin(t), y, self.Z_DECKTOP - n * math.sin(t) + u * math.cos(t))

    # ------------------------------------------------------------------ face
    def face_part(self):
        y0, y1 = self.Y_FACE
        T = self.t_face
        if self.radar and self.trim:
            h = B.RADAR[1] / 2
            ub = B.U_RADAR - h - B.RAIL - 0.8                    # under the radar, only as deep as its lower rail
            ys = self.Y_END + B.END + 3.0
            pts = [(y0, self.U_BOT), (ys, self.U_BOT), (ys + 3.0, ub), (y1, ub), (y1, 0.0), (y0, 0.0)]
            f = cq.Workplane("YZ").workplane(offset=-T).polyline(pts).close().extrude(T)
        else:
            f = lbox(-T, 0, y0, y1, self.U_BOT, 0)
        try:
            g = f.edges("|X").fillet(2.0)
            if len(g.val().Solids()) == 1 and g.val().isValid():
                f = g
        except Exception:
            pass
        L = self.boss_l
        for dy, du in B.CAM_HOLES:
            uc = B.U_CAM + du
            f = f.union(lcyl_n(self.Y_CAM + dy, uc, 2.6, -T - L, -T + 0.1))
            ramp = (cq.Workplane("XZ").polyline([(-T + 0.1, uc), (-T - L, uc), (-T - L, uc + 2.6), (-T + 0.1, uc + 2.6 + 1.9 * L)])
                    .close().extrude(-5.2).translate(Vector(0, self.Y_CAM + dy - 2.6, 0)))
            f = f.union(ramp)
        f = f.cut(lbox(-T - 5, 1, self.Y_CAM - 8.0, self.Y_CAM + 8.0, B.U_CAM - 7.5, B.U_CAM + 6.0))
        f = f.cut(lbox(-T - 5, 1, self.Y_CAM - B.CAM_CONN[0] / 2 - 0.4, self.Y_CAM + B.CAM_CONN[0] / 2 + 0.4, B.U_CAM + 6.0, 1.0))
        for dy, du in B.CAM_HOLES:
            f = f.cut(lcyl_n(self.Y_CAM + dy, B.U_CAM + du, 0.9, -T - L - 2, 1))
        if self.radar:
            h = B.RADAR[1] / 2
            ya, yb = self.Y_END, y1
            top, bot = B.U_RADAR + h, B.U_RADAR - h
            d, R, LP, E = B.RADAR[2], B.RAIL, B.LIP, B.END
            f = f.union(lbox(0, d + 1.2, ya, yb, top, top + R))
            f = f.union(lbox(d, d + 1.2, ya, yb, top - LP, top + 0.1))
            f = f.union(lbox(0, d, ya, yb, bot - R, bot))
            f = f.union(lbox(0, d + 1.2, ya, ya + E, bot - R, top + R))
            f = f.union(lbox(d, d + 1.2, ya + E - 0.1, ya + E + LP, bot, top))
        return f

    def braces(self):
        y0, y1 = self.Y_FACE
        if self.radar:
            return [(y0 + 0.5, y0 + 3.5, 21.0), (self.Y_END - 0.5, self.Y_END + 2.5, 21.0), (y1 - B.ZIP_W - 3.4, y1 - B.ZIP_W - 0.4, 17.0)]
        if y1 < 0:
            return [(y0 + 0.5, y0 + 3.5, 21.0), (y1 - 3.5, y1 - 0.5, 21.0)]
        return [(y0 + 0.7, y0 + 3.7, 21.0), (y1 - 3.7, y1 - 0.7, 21.0)]

    def brace_centres(self):
        return [(a + b) / 2 for a, b, _ in self.braces()]

    # ------------------------------------------------------------------ deck pattern
    def outline(self):
        y0, y1 = self.Y_FACE
        hw, t = self.half_w, math.radians(self.TILT)
        xm = self.XF - self.t_face / math.cos(t) - 1.0 + 2.0
        right = [(86.0, -hw), (91.0, y0 + 0.3)] if y0 <= -20 else [(90.0, -hw), (93.0, y0 + 0.3)]
        left = [(91.0, y1 - 0.3), (86.0, hw)] if y1 >= 20 else [(93.0, y1 - 0.3), (90.0, hw)]
        return [(self.rear_x, -hw)] + right + [(xm, y0 + 0.3), (xm, y1 - 0.3)] + left + [(self.rear_x, hw)]

    def deck(self):
        z0, t = self.Z_DECK0, self.t_deck
        P = self.outline()
        plate = cq.Workplane("XY").workplane(offset=z0).polyline(P).close().extrude(t)
        pi = [M.pw(x, y) for x, y in M.PI_HOLES]
        nose_c = (sum(self.NOSE_SLOT) / 2, self.NOSE_Y)

        def bar(p, q, w):
            mx, my = (p[0] + q[0]) / 2, (p[1] + q[1]) / 2
            L = math.hypot(q[0] - p[0], q[1] - p[1])
            ang = math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))
            return cq.Workplane("XY").workplane(offset=z0).center(mx, my).slot2D(L + w, w, ang).extrude(t)

        def pad(p, r):
            return cq.Workplane("XY").workplane(offset=z0).center(*p).circle(r).extrude(t)

        def front_zone(x_from):
            return plate.intersect(cq.Workplane().add(cq.Solid.makeBox(200, 200, 20, Vector(x_from, -100, z0 - 5))))

        y0, y1 = self.Y_FACE

        def front_frame():
            """A strip along the face, a bar under each brace, pads round the nose slots and a link from each pad to the strip."""
            f = front_zone(101.0)
            for yc in self.brace_centres():
                f = f.union(bar((90.5, yc), (111.0, yc), 6.0))
            for s in (1, -1):
                f = f.union(bar((self.NOSE_SLOT[0], s * self.NOSE_Y), (self.NOSE_SLOT[1], s * self.NOSE_Y), 11.5))
                ty = min(max(s * self.NOSE_Y, y0 + 4.0), y1 - 4.0)
                f = f.union(bar((self.NOSE_SLOT[1], s * self.NOSE_Y), (104.0, ty), 6.0))
            return f.intersect(plate)

        if self.deck_style == "plate":
            d = plate
            try:
                d = d.edges("|Z").fillet(2.0)
            except Exception:
                pass
            return d.cut(cq.Workplane().add(cq.Solid.makeBox(12, 30, 10, Vector(27, -15, z0 - 2))))
        w = self.bar
        if self.deck_style == "pockets":
            inner = cq.Workplane("XY").workplane(offset=z0 - 1).polyline(P).close().offset2D(-5.0).extrude(t + 2)
            keep = front_frame()
            for p in pi:
                keep = keep.union(pad(p, 5.5))
            for p in self.FRONT:
                keep = keep.union(pad(p, 6.0))
            for x in (pi[0][0], self.FRONT[0][0], pi[1][0]):
                keep = keep.union(bar((x, -40), (x, 40), 5.0))
            keep = keep.union(bar((0, 0), (90, 0), 5.0))
            keep = keep.union(bar((pi[0][0], -24.5), (self.FRONT[0][0], 0), 5.0)).union(bar((pi[0][0], 24.5), (self.FRONT[0][0], 0), 5.0))
            pockets = inner.cut(keep)
            try:
                pockets = pockets.edges("|Z").fillet(2.0)
            except Exception:
                pass
            d = plate.cut(pockets)
            try:
                d = d.edges("|Z").fillet(1.0)
            except Exception:
                pass
            return d.cut(cq.Workplane().add(cq.Solid.makeBox(12, 30, 10, Vector(27, -15, z0 - 2))))
        parts = [front_frame()]
        for p in pi:
            parts.append(pad(p, 4.6))
        for p in self.FRONT:
            parts.append(pad(p, 6.0))
        if self.deck_style == "ladder":
            parts += [bar(pi[0], pi[1], w), bar(pi[2], pi[3], w),                   # rails under the Pi's long sides
                      bar(pi[0], pi[2], w), bar(pi[1], pi[3], w),                   # cross bars at its holes
                      bar((self.FRONT[0][0], -24.5), (self.FRONT[0][0], 24.5), w)]  # cross bar through the front screws
            parts += [bar(pi[1], (82.0, -self.NOSE_Y), w), bar(pi[3], (82.0, self.NOSE_Y), w)]
        elif self.deck_style == "x":
            parts += [bar(pi[0], pi[3], w), bar(pi[2], pi[1], w),                   # an X between the Pi's holes
                      bar(pi[0], pi[2], w), bar(pi[1], pi[3], w)]
            parts += [bar(pi[1], (82.0, -self.NOSE_Y), w), bar(pi[3], (82.0, self.NOSE_Y), w)]
        d = parts[0]
        for p in parts[1:]:
            d = d.union(p)
        d = d.intersect(plate)
        # the flight controller's serial lead comes up through the deck at about x 33, y 10.5
        return d.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(33.0, 10.5).slot2D(9.0, 6.0, 0).extrude(t + 2))

    # ------------------------------------------------------------------ whole part
    def build(self):
        t = math.radians(self.TILT)
        y0, y1 = self.Y_FACE
        T = self.t_face
        XF, ZT, Z0 = self.XF, self.Z_DECKTOP, self.Z_DECK0
        body = self.deck().union(cq.Workplane().add(self.face_part().val().moved(self.face_loc())))
        body = body.cut(cq.Workplane().add(cq.Solid.makeBox(40, 200, 80, Vector(0, -100, -40)).moved(self.face_loc())))
        body = body.cut(cq.Workplane().add(cq.Solid.makeBox(200, 200, 40, Vector(0, -100, ZT))))
        for x, y in self.FRONT:
            body = body.union(cq.Workplane("XY").workplane(offset=M.Z_ROOF).center(x, y).circle(4.25).extrude(Z0 - M.Z_ROOF + 0.1))
        cx, ln = sum(self.NOSE_SLOT) / 2, self.NOSE_SLOT[1] - self.NOSE_SLOT[0]
        for s in (1, -1):
            body = body.union(cq.Workplane("XY").workplane(offset=M.Z_ROOF).center(cx, s * self.NOSE_Y).slot2D(ln + 8.0, 8.0).extrude(Z0 - M.Z_ROOF + 0.1))
        for ya, yb, zb in self.braces():
            xb = XF - T / math.cos(t) - (ZT - zb) * math.tan(t) + 0.3
            xt = XF - T / math.cos(t) - (ZT - Z0) * math.tan(t) + 0.3
            body = body.union(cq.Workplane("XZ").workplane(offset=-yb).polyline([(93.0, Z0 + 0.1), (xt, Z0 + 0.1), (xb, zb)]).close().extrude(yb - ya))

        def local_box(n0, n1, a, b, u0, u1):
            return cq.Workplane().add(cq.Solid.makeBox(n1 - n0, b - a, u1 - u0, Vector(n0, a, u0)).moved(self.face_loc()))
        if self.radar:
            h = B.RADAR[1] / 2
            top, bot = B.U_RADAR + h, B.U_RADAR - h
            body = body.cut(local_box(-T - 1.0, 0.01, self.Y_END + B.END + 3.0, y1 + 1.0, bot + 1.2, top - 1.2))
            for u0, u1 in ((top - B.LIP - 0.2, top + 1.8), (bot - 1.8, bot + 0.2)):
                body = body.cut(local_box(-T - 3.0, B.RADAR[2] + 2.0, y1 - B.ZIP_W, y1 + 2.0, u0, u1))
        for x, y in self.FRONT:
            body = body.cut(cq.Workplane("XY").workplane(offset=M.Z_ROOF - 1).center(x, y).slot2D(self.FRONT_SLOT, B.HOLE_D, 90).extrude(10))
        for s in (1, -1):
            body = body.cut(cq.Workplane("XY").workplane(offset=M.Z_ROOF - 1).center(cx, s * self.NOSE_Y).slot2D(ln + self.NOSE_SLOT_W, self.NOSE_SLOT_W).extrude(10))
        for x, y in [M.pw(x, y) for x, y in M.PI_HOLES]:
            body = body.cut(cq.Workplane("XY").workplane(offset=Z0 - 1).center(x, y).circle(1.35).extrude(10))
        cx0 = XF - T / math.cos(t) - 4.0
        body = body.cut(cq.Workplane().add(cq.Solid.makeBox(XF - cx0 - 1.0, B.CAM_CONN[0] + 1.6, 8,
                                                            Vector(cx0, self.Y_CAM - B.CAM_CONN[0] / 2 - 0.8, Z0 - 1))))
        return body.clean()

    def camera_and_radar(self):
        out = []
        for inst, ref, loc in M.ASSY["Arducam IMX219 autofocus camera"]:
            out.append(("Camera/" + inst, M.PARTS[ref][0].moved(self.face_loc() * Location(Vector(0, self.Y_CAM, B.U_CAM)) * loc)))
        if self.radar:
            for inst, ref, loc in M.ASSY["HLK-LD2450 radar (optional)"]:
                yc = (self.Y_END + B.END + self.Y_FACE[1]) / 2
                out.append(("Radar/" + inst, M.PARTS[ref][0].moved(self.face_loc() * Location(Vector(0, yc, B.U_RADAR)) * loc)))
        return out

    def to_print(self, shape):
        return B.to_print(shape)


OPTIONS = [
    Design("1", "Same shape, pocketed deck", deck="pockets"),
    Design("2", "Ladder deck", deck="ladder"),
    Design("3", "Ladder deck, trimmed face", deck="ladder", trim=True),
    Design("4", "X deck, trimmed face", deck="x", trim=True),
    Design("5", "Thin ladder (2.4 mm), trimmed face", deck="ladder", trim=True, t_deck=2.4, t_face=2.4, bar=8.0),
    Design("6", "Camera only, pocketed deck", radar=False, deck="pockets"),
    Design("7", "Camera only, ladder deck", radar=False, deck="ladder"),
    Design("8", "Camera centred, ladder deck", radar=False, cam_y=0.0, deck="ladder", xf=115.3),
    Design("9", "Camera centred, X deck", radar=False, cam_y=0.0, deck="x", xf=115.3),
    Design("10", "Camera centred, thin ladder (2.4 mm)", radar=False, cam_y=0.0, deck="ladder", t_deck=2.4, t_face=2.4, bar=8.0, xf=115.3),
]


class ScrewLockDesign(Design):
    """Option 4 with the radar held by a screw (18 Dec, David: "how do we expect to hold it, there are no screw holes").

    The LD2450 has no mounting holes, so the part holds it by its edges. It slides in from the left end of the face,
    under the lip along its top edge, until it stops against the end stop and its lip. Then one M2 self-tapping screw
    (the same kind as the camera's) goes into the face just below the board's bottom-left corner: its head clamps
    that corner against the face, which stops it sliding back out and keeps the bottom edge from lifting.
    The zip-tie notches of option 4 are gone; the face is no wider, so the propeller clearance is unchanged.
    A lip along the bottom edge is left out on purpose: printed deck-down it would start in mid-air.
    """
    LOCK_IN = 2.5            # screw centre this far in from the board's open end
    LOCK_DROP = 1.15         # and this far below the channel's bottom edge: the M2 shank (r 1.0) clears it by 0.15 mm
    HEAD_R = 2.5             # an M2 washer, 5 mm across, under the screw head: it covers the board's bottom edge by about 1.1 mm
    BOSS_L = 1.5             # boss behind the face: 3 mm face + 1.5 mm boss of thread for an M2x6
    TAB = 2.6                # the face reaches this far below the screw centre round the screw

    def lock(self):
        h = B.RADAR[1] / 2
        bot = B.U_RADAR - h
        return self.Y_FACE[1] - self.LOCK_IN, bot - self.LOCK_DROP

    def radar_centre_y(self):
        return (self.Y_END + B.END + self.Y_FACE[1]) / 2

    def face_part(self):
        f = super().face_part()
        T = self.t_face
        ys, us = self.lock()
        # a tab on the face under the screw, and a boss behind it with a ramp above it so it prints like the camera bosses
        f = f.union(lbox(-T, 0, ys - 3.2, ys + 2.5, us - self.TAB, us + 1.0))
        # the boss stops short of the window behind the radar (it starts 1.2 mm above the board's bottom edge),
        # and its bed-facing side slopes up into the face so it doesn't start in mid-air
        L, u_top = self.BOSS_L, B.U_RADAR - B.RADAR[1] / 2 + 1.0
        keep = (cq.Workplane("XZ").polyline([(-T + 0.1, us - 5), (-T - L - 0.1, us - 5), (-T - L - 0.1, u_top - 1.9 * L), (-T + 0.1, u_top)])
                .close().extrude(-8.0).translate(Vector(0, ys - 4.0, 0)))
        f = f.union(lcyl_n(ys, us, 2.6, -T - L, -T + 0.1).intersect(keep))
        # clear the lower rail round the head, so the head seats on the board instead of on the rail
        f = f.cut(lcyl_n(ys, us, self.HEAD_R + 0.4, 0.0, B.RADAR[2] + 2.0))
        f = f.cut(lcyl_n(ys, us, 0.9, -T - self.BOSS_L - 2.0, 3.0))       # 1.8 mm pilot for M2 self-tapping
        return f

    def build(self):
        # option 4 cuts zip-tie notches at the open end; build without them
        zw = B.ZIP_W
        try:
            B.ZIP_W = 0.0
            body = super().build()
        finally:
            B.ZIP_W = zw
        return body

    def braces(self):
        y0, y1 = self.Y_FACE
        return [(y0 + 0.5, y0 + 3.5, 21.0), (self.Y_END - 0.5, self.Y_END + 2.5, 21.0), (y1 - 9.0, y1 - 6.0, 17.0)]


OPTIONS.append(ScrewLockDesign("4S", "X deck, trimmed face, radar slides in and is held by one M2 screw", deck="x", trim=True))
