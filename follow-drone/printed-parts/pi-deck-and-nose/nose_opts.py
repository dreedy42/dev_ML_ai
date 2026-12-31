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
    CAM_TURN = 0             # 180 where the camera goes in the right way up: its connector and ribbon at the bottom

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

    def radar_yc(self):
        return (self.Y_END + B.END + self.Y_FACE[1]) / 2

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
        if self.radar and not getattr(self, 'sleeve', False):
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
        # trim the deck where it pokes out through the face's front, before adding the face. (Until 18 Dec this cut
        # came after the face was added, and so also removed everything on the face's front: the radar rails and lips.)
        deck = self.deck().cut(cq.Workplane().add(cq.Solid.makeBox(40, 200, 80, Vector(0, -100, -40)).moved(self.face_loc())))
        body = deck.union(cq.Workplane().add(self.face_part().val().moved(self.face_loc())))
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
        turn = Location(Vector(0, 0, 0), Vector(1, 0, 0), self.CAM_TURN)
        for inst, ref, loc in M.ASSY["Arducam IMX219 autofocus camera"]:
            out.append(("Camera/" + inst, M.PARTS[ref][0].moved(self.face_loc() * Location(Vector(0, self.Y_CAM, B.U_CAM)) * turn * loc)))
        if self.radar:
            for inst, ref, loc in M.ASSY["HLK-LD2450 radar (optional)"]:
                yc = self.radar_yc()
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


class OpenSlideDesign(Design):
    """Option 4 with the radar held by its edges, front open (18 Dec, David: "i want it to be open ... i just want it
    to slide in place and hold somehow ... so my current hardware works").

    The LD2450 (44 x 15 mm, Hi-Link) slides in from the outer (left) end with its top edge in a groove and its bottom
    edge in a sloped groove, until it stops against the end stop by the camera. Nothing covers its antennas. It stands
    N_BACK off the face, which leaves room behind it for the connector and the parts on its back, and lets both rails
    stay joined to the face along their whole length (a first try cut the face away behind the radar instead, and
    OrcaSlicer rightly flagged the bottom rail as a cantilever). One M3 bolt from the kit runs down through both rails
    just past the board's end, with a nut underneath, so it can't slide back out.
    Printing deck-down: the top rail runs down to the bed; the bottom rail's underside and its groove's front wall
    are sloped so they grow out of what is printed before them.
    """
    sleeve = True            # skip option 4's rails in Design.face_part
    EXT = 5.0                # face this much longer at the outer end, for the bolt
    BOARD = (44.0, 15.0, 1.6)
    N_BACK = 5.0             # board's back this far in front of the face: room for its parts and connector
    SLOT = 2.0               # groove width across the board (1.6 mm board + 0.4)
    LIP = 1.2                # how far each groove covers the board's edge (antennas start about 1.7 mm in)
    RAIL_FR = 1.6            # rail material in front of the groove
    RAIL_U = 2.2             # rail height beyond the groove
    RAIL_UB = 3.3            # the bottom rail reaches just past the face's lower edge, so the nut sits clear of it
    BOLT_D = 3.4             # M3 clearance

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.y_board1 = self.Y_FACE[1]
        self.Y_FACE = (self.Y_FACE[0], self.Y_FACE[1] + self.EXT)
        self.BOLT_N = self.N_BACK + self.BOARD[2] / 2           # bolt axis on the board's mid-plane

    def radar_yc(self):
        return (self.Y_END + B.END + self.y_board1) / 2

    def edges_u(self):
        h = self.BOARD[1] / 2
        return B.U_RADAR - h, B.U_RADAR + h            # board's bottom and top edges

    def bolt_y(self):
        return self.y_board1 + 0.3 + self.BOLT_D / 2 + 0.1

    def camera_and_radar(self):
        out = super().camera_and_radar()
        sh = Location(Vector(self.N_BACK, 0, 0))
        return [(n, s.moved(self.face_loc() * sh * self.face_loc().inverse)) if n.startswith("Radar") else (n, s) for n, s in out]

    def face_part(self):
        f = super().face_part()
        y0, y1 = self.Y_END, self.Y_FACE[1]
        ub, ut = self.edges_u()
        n0 = self.N_BACK - 0.2
        n1 = n0 + self.SLOT
        RN, L = n1 + self.RAIL_FR, self.LIP
        ext = (y1 + 1) - (y0 + B.END)
        # top rail: from the groove all the way to past the deck's top, so it stands on the bed when printed
        f = f.union(lbox(0, RN, y0, y1, ut - L, 4.0))
        f = f.cut(lbox(n0, n1, y0 + B.END, y1 + 1, ut - L - 1.0, ut + 0.3))
        # bottom rail: its underside slopes back to the face at 45 deg, and the groove's front wall slopes 2:1
        ut_b = ub + L + 1.0
        sec = cq.Workplane("XZ").polyline([(0, ub - self.RAIL_UB), (RN, ub - self.RAIL_UB), (RN, ut_b), (n0, ut_b),
                                           (0, ut_b + n0)]).close()
        f = f.union(sec.extrude(-(y1 - y0)).translate(Vector(0, y0, 0)))
        g = cq.Workplane("XZ").polyline([(n0, ub - 0.3), (n1, ub - 0.3), (n1 + 0.5 * (L + 1.3), ut_b), (RN + 1, ut_b),
                                         (RN + 1, ub + 12), (n0, ub + 12)]).close()
        f = f.cut(g.extrude(-ext).translate(Vector(0, y0 + B.END, 0)))
        # end stop by the camera, full height
        f = f.union(lbox(0, RN, y0, y0 + B.END, ub - self.RAIL_UB, 4.0))
        # the bolt: down through both rails just past the board's end
        yb, nb = self.bolt_y(), self.BOLT_N
        f = f.cut(cq.Workplane("XY").workplane(offset=ub - self.RAIL_UB - 1).center(nb, yb).circle(self.BOLT_D / 2).extrude(30))
        return f

    def build(self):
        zw = B.ZIP_W
        try:
            B.ZIP_W = 0.0
            body = super().build()
        finally:
            B.ZIP_W = zw
        # Design.build cuts a window in the face behind the radar (option 4's radar sits in it). Here the radar stands
        # in front of the face, so put the face back: it is what joins the bottom rail to the rest along its length.
        h = B.RADAR[1] / 2
        T = self.t_face
        plate = cq.Solid.makeBox(T + 0.02, self.Y_FACE[1] - self.Y_END, 2 * h + 0.2, Vector(-T, self.Y_END, B.U_RADAR - h - 0.1))
        body = body.union(cq.Workplane().add(plate.moved(self.face_loc())))
        # room for the bolt head where the bolt comes out through the deck's corner
        t = math.radians(self.TILT)
        u_head = self.BOLT_N * math.tan(t)
        cb = cq.Workplane("XY").workplane(offset=u_head).center(self.BOLT_N, self.bolt_y()).circle(3.2).extrude(12.0).val()
        return body.cut(cq.Workplane().add(cb.moved(self.face_loc())))

    def braces(self):
        y0, y1 = self.Y_FACE
        return [(y0 + 0.5, y0 + 3.5, 21.0), (self.Y_END - 0.5, self.Y_END + 2.5, 21.0), (y1 - 3.5, y1 - 0.5, 17.0)]

    def hardware(self):
        """M3x30 bolt and nut where they go, in drone coordinates, for pictures and clash checks."""
        ub, ut = self.edges_u()
        yb, nb = self.bolt_y(), self.BOLT_N
        # the head sits on the part's flat top (the deck-top plane); find where the bolt axis meets it
        t = math.radians(self.TILT)
        u_head = nb * math.tan(t)                      # deck-top plane z = Z_DECKTOP in face coordinates along the axis
        shank = cq.Workplane("XY").workplane(offset=u_head - 30.0).center(nb, yb).circle(1.5).extrude(30.0).val()
        head = cq.Workplane("XY").workplane(offset=u_head).center(nb, yb).circle(2.75).extrude(3.0).val()
        nut = cq.Workplane("XY").workplane(offset=ub - self.RAIL_UB - 2.4).center(nb, yb).polygon(6, 6.35).extrude(2.4).val()
        return [(nm, s.moved(self.face_loc())) for nm, s in (("Bolt", shank), ("Bolt head", head), ("Nut", nut))]


OPTIONS.append(OpenSlideDesign("4C", "X deck, radar slides in open, held by an M3 bolt and nut", deck="x", trim=True))

class SlideBothDesign(OpenSlideDesign):
    """Option 4C with the camera held the same way as the radar: no screws (20 Dec, David: "instead of the screw,
    i want it to slide in the same way that the radar chip did").

    The camera board (25 x 24 mm, 1 mm thick) stays exactly where it was, flat on the face's front. It drops in from
    above, with its two side edges in grooves that are closed at the bottom, so it rests there under its own weight
    and the ribbon leaves upwards through the slot the face already has. The grooves run nearly straight up when the
    part is printed deck-down, so they need no support. The four M2 pilot holes stay, in case a screw is wanted.
    """
    CAM_T = 1.0              # camera board thickness
    CAM_SLOT = 1.35          # groove depth out of the face: board + 0.35
    CAM_LIP = 1.0            # how far each groove covers the board's side edge (its screw holes start 0.9 mm in)
    CAM_SIDE = 0.25          # clearance beside each edge
    CAM_FR = 1.4             # rail material in front of the groove
    CAM_SEAT = 0.2           # the board rests this far below its screwed position at most

    def face_part(self):
        f = super().face_part()
        hw, hh = B.CAM_BOARD[0] / 2, B.CAM_BOARD[1] / 2
        yc, uc = self.Y_CAM, B.U_CAM
        RN = self.CAM_SLOT + self.CAM_FR
        seat = uc - hh - self.CAM_SEAT
        for s, y_out in ((-1, self.Y_FACE[0]), (1, self.Y_END)):
            edge = yc + s * hw                                   # the board's side edge
            y_in = edge - s * self.CAM_LIP                       # the lip reaches this far over the board
            f = f.union(lbox(0, RN, min(y_out, y_in), max(y_out, y_in), self.U_BOT, 4.0))
            g0, g1 = sorted((edge + s * self.CAM_SIDE, y_in - s * 0.5))
            f = f.cut(lbox(-0.01, self.CAM_SLOT, g0, g1, seat, 5.0))
        return f

    def camera_slide_check(self, others=()):
        """Volume the camera overlaps the part (and anything in `others`) with as it is lifted out, every 2 mm."""
        part = self.build().val()
        cam = [s for n, s in self.camera_and_radar() if n.startswith("Camera")]
        out = []
        for du in range(0, 31, 2):
            mv = self.face_loc() * Location(Vector(0, 0, du)) * self.face_loc().inverse
            v = sum(part.intersect(c.moved(mv)).Volume() for c in cam)
            w = sum(o.intersect(c.moved(mv)).Volume() for c in cam for o in others)
            out.append((du, round(v, 3), round(w, 3)))
        return out


OPTIONS.append(SlideBothDesign("4D", "X deck, radar and camera both slide in, no camera screws", deck="x", trim=True))


class SlideBothLooseDesign(SlideBothDesign):
    """Option 4D after its first print (20 Dec, David: "there is a clearance issue ... i needed to use a drill for it
    to even slide in"). His photo shows the camera board jammed crooked and standing proud of the deck top: the parts on
    its back reach nearly edge to edge, but the face was only open 16 mm wide behind it, and the grooves were a
    0.35 mm fit.

    Here the face is open behind the whole board except a 1.2 mm ledge under each side edge and a 1 mm ledge under its
    bottom edge, and the grooves are looser all round. The screw bosses go with the opening: this one is slide-in only.
    """
    CAM_SLOT = 1.9           # groove depth out of the face: board + 0.9
    CAM_LIP = 0.8            # front lip over each side edge
    CAM_SIDE = 0.5           # clearance beside each edge
    CAM_SEAT = 0.3
    CAM_LEDGE = 1.2          # face left behind each side edge of the board
    CAM_FOOT = 1.0           # face left behind the board's bottom edge

    def face_part(self):
        f = super().face_part()
        hw, hh = B.CAM_BOARD[0] / 2, B.CAM_BOARD[1] / 2
        yc, uc = self.Y_CAM, B.U_CAM
        w = hw - self.CAM_LEDGE
        return f.cut(lbox(-self.t_face - self.boss_l - 6, 0.01, yc - w, yc + w, uc - hh + self.CAM_FOOT, 5.0))


OPTIONS.append(SlideBothLooseDesign("4E", "X deck, radar and camera slide in, camera opening and grooves loosened",
                                    deck="x", trim=True))


class SlideBothSnugDesign(SlideBothLooseDesign):
    """Option 4E after its print (21 Dec, David: "cable fits weird cant fully seat wo bending the cable ... needs to be
    like a little tighter to seat, less than 1mm ... on the radar the slide print quality is poor").

    Ribbon: the camera's connector sat level with the deck top, so the ribbon's stiff end stood above the deck and the
    ribbon had to fold hard over the deck's edge. Here the camera sits CAM_DROP lower on the face and the deck has a
    longer opening behind it with a sloped rear edge: the stiff end stays inside the opening and the ribbon curves back.
    Camera grooves: 0.45 mm shallower and 0.4 mm narrower in total than 4E.
    Radar: the bottom groove's floor is its ceiling as printed, and was a flat lying 15 deg off level. It is peaked
    here (60 deg flanks), so it prints as two walls. The board's edge sits 0.35 mm deeper on the flanks. The rest of
    the ragged rail is a print-settings matter (slower outer walls, thinner layers), not geometry.
    """
    CAM_SLOT = 1.45
    CAM_SIDE = 0.3
    CAM_DROP = 5.0           # camera this much lower on the face than before
    CHUTE = 9.0              # deck opening for the ribbon, this far behind the face's back
    ROOF = math.tan(math.radians(60))          # slope of the bottom groove's peaked floor

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.U_CAM -= self.CAM_DROP
        self.U_BOT -= self.CAM_DROP
        self.LENS = (0.0, self.Y_CAM, self.LENS[2] - self.CAM_DROP)

    def _dropped(self):
        d = self

        class _Ctx:
            def __enter__(self):
                self.old = (B.U_CAM,)
                B.U_CAM = d.U_CAM

            def __exit__(self, *exc):
                B.U_CAM, = self.old
        return _Ctx()

    def face_part(self):
        with self._dropped():
            f = super().face_part()
        # peak the floor of the radar's bottom groove (its ceiling as printed): two 60 deg flanks instead of a flat
        y0, y1 = self.Y_END, self.Y_FACE[1]
        ub, _ = self.edges_u()
        n0 = self.N_BACK - 0.2
        n1 = n0 + self.SLOT
        fl = ub - 0.3
        sec = cq.Workplane("XZ").polyline([(n0, fl + 0.01), (n1, fl + 0.01), ((n0 + n1) / 2, fl - self.SLOT / 2 * self.ROOF)]).close()
        return f.cut(sec.extrude(-((y1 + 1) - (y0 + B.END))).translate(Vector(0, y0 + B.END, 0)))

    def build(self):
        with self._dropped():
            body = super().build()
        t = math.radians(self.TILT)
        XF, ZT, Z0, T = self.XF, self.Z_DECKTOP, self.Z_DECK0, self.t_face
        xb = XF - T / math.cos(t)                       # face's back at deck-top height
        w = B.CAM_BOARD[0] / 2 - self.CAM_LEDGE
        x0 = xb - self.CHUTE
        # opening through the deck, rear edge sloped 45 deg so the ribbon leaves over a ramp, not a corner
        sec = cq.Workplane("XZ").polyline([(x0, Z0 - 1), (xb + 0.5, Z0 - 1), (xb + 0.5, ZT + 1), (x0 - (ZT - Z0) - 2, ZT + 1)]).close()
        return body.cut(sec.extrude(-2 * w).translate(Vector(0, self.Y_CAM - w, 0))).clean()

    def camera_and_radar(self):
        with self._dropped():
            return super().camera_and_radar()


OPTIONS.append(SlideBothSnugDesign("4F", "X deck, camera lower with a ribbon ramp, snugger camera grooves, peaked radar groove",
                                   deck="x", trim=True))


class SlideBothRibbonDownDesign(SlideBothSnugDesign):
    """Option 4F after its print (23 Dec, David: "the camera when in it stretches it a bit its too skinny, also if the
    camera is the right way up the cable hits the mount", then "make the bottom have a bar so it doesn't flex").
    Grooves 26.4 mm wide (board 25 mm), the face open below the camera so the ribbon leaves downwards, and a 3 mm bar
    under that slot tying both side rails together. The camera is drawn the right way up, connector and ribbon at the
    bottom; it also fits the other way up (check_opts.py checks both)."""
    CAM_SIDE = 0.70
    CAM_LIP = 1.20
    CAM_SLOT = 1.70
    BAR_H = 3.0
    CAM_TURN = 180

    def turn_camera(self, turn):
        """Which way up the camera goes: 180 the right way up, 0 with the connector on top. Moves the lens with it."""
        self.CAM_TURN = turn
        lens = B.CAM_BOARD[1] / 2 - 9.46                       # lens to board centre, away from the connector
        self.LENS = (0.0, self.Y_CAM, self.U_CAM + (lens if turn else -lens))

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.turn_camera(self.CAM_TURN)

    def face_part(self):
        f = super().face_part()
        hw, hh = B.CAM_BOARD[0] / 2, B.CAM_BOARD[1] / 2
        w = hw - self.CAM_LEDGE
        top = self.U_CAM - hh + self.CAM_FOOT + 0.01
        y0, y1 = self.Y_CAM - hw - 2.0, self.Y_CAM + hw + 2.0
        f = f.union(lbox(-self.t_face, self.CAM_SLOT + self.CAM_FR, y0, y1, self.U_BOT - self.BAR_H, self.U_BOT))
        return f.cut(lbox(-self.t_face - self.boss_l - 6, 0.01, self.Y_CAM - w, self.Y_CAM + w, self.U_BOT, top))

OPTIONS.append(SlideBothRibbonDownDesign("4G", "X deck, camera grooves widened, ribbon can leave downwards", deck="x", trim=True))


class StrongDesign(SlideBothRibbonDownDesign):
    """Option 4G after it broke (24 Dec, David: "pimount broke, lets redesign for strength just like the gps mount").
    Pocketed plate deck, thicker camera rails and bar, camera grooves 26.65 mm."""
    CAM_SIDE = 0.825
    CAM_LIP = 1.35
    CAM_FR = 2.0
    BAR_H = 4.0


OPTIONS.append(StrongDesign("4H", "Pocketed plate deck, thicker camera rails and bar, camera grooves 26.65 mm", deck="pockets", trim=True))
