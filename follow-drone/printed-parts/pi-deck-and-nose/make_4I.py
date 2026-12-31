"""Builds Pi mount option 4I (generative deck) and runs its checks. Run in this folder: python make_4I.py
It writes stl/superseded/Option 4I.stl, because check_opts.py keeps stl/ for the nose on the drone model (4G)."""
import sys, runpy, pathlib
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "cad")); sys.path.insert(0, str(HERE))
import os; os.chdir(HERE)
import math
import cadquery as cq
from cadquery import Location, Vector
import deck_nose as B
import model as M
import nose_opts as NO
from nose_opts import *  # noqa
from nose_opts import SlideBothSnugDesign, lbox, OPTIONS
GEN_DECK = '{"polys":[[[8.796,-29.492],[5.531,-26.355],[5.614,-21.426],[6.565,-20.565],[8.971,-20.38],[10.354,-18.623],[11.913,-18.772],[13.21,-20.455],[16.695,-20.479],[18.354,-18.623],[21.055,-18.33],[22.217,-16.691],[25.055,-16.33],[26.497,-14.57],[37.055,-14.33],[37.493,-13.598],[37.57,-7.497],[40.645,-4.531],[53.0,-4.5],[54.247,-5.167],[54.492,-18.204],[52.5,-20.537],[52.578,-21.882],[53.402,-22.493],[62.79,-22.455],[64.087,-20.772],[66.882,-20.422],[67.967,-18.866],[69.051,-18.5],[70.033,-18.866],[70.794,-20.206],[72.051,-20.845],[72.867,-22.272],[74.524,-22.905],[75.48,-21.778],[75.507,-13.853],[76.293,-12.677],[82.79,-12.455],[83.857,-10.972],[84.796,-10.508],[101.055,-10.33],[101.5,-9.463],[101.5,5.463],[101.133,6.272],[86.354,6.623],[84.971,8.38],[81.967,8.866],[79.055,12.33],[76.565,12.565],[75.753,13.167],[75.493,21.598],[75.055,22.33],[72.945,22.33],[70.033,18.866],[68.796,18.508],[67.857,18.972],[66.971,20.38],[64.087,20.772],[63.133,22.272],[61.389,22.993],[61.045,24.364],[61.729,25.287],[63.133,25.728],[63.845,27.051],[66.796,29.492],[71.574,29.386],[72.386,28.574],[72.945,25.67],[76.79,25.545],[77.949,27.155],[79.272,27.867],[79.949,29.155],[81.206,29.794],[81.967,31.134],[84.971,31.62],[86.354,33.377],[90.79,33.545],[92.645,35.469],[101.055,35.67],[101.493,36.402],[101.529,40.293],[102.426,41.386],[111.147,41.493],[112.247,40.833],[112.5,-36.0],[111.833,-37.247],[103.0,-37.5],[102.048,-37.16],[101.507,-36.147],[101.493,-28.402],[100.882,-27.578],[86.796,-27.492],[84.598,-25.507],[76.181,-25.493],[74.745,-24.833],[72.67,-25.945],[72.435,-28.435],[71.707,-29.323],[66.949,-29.5],[65.967,-29.134],[65.206,-27.794],[63.949,-27.155],[63.133,-25.728],[62.0,-25.414],[60.867,-25.728],[59.503,-27.43],[53.305,-27.521],[51.503,-29.43],[47.118,-29.578],[46.033,-31.134],[45.051,-31.5],[28.796,-31.492],[27.857,-31.028],[26.79,-29.545],[20.354,-29.377],[18.598,-27.507],[15.118,-27.578],[13.355,-29.469],[8.796,-29.492]],[[58.794,25.794],[60.495,25.122],[60.979,24.252],[60.197,22.672],[53.402,22.493],[52.545,21.79],[52.62,20.029],[54.134,19.033],[54.5,18.051],[54.493,5.853],[54.061,4.939],[53.147,4.507],[40.497,4.57],[37.57,7.497],[37.493,13.598],[36.971,14.38],[26.645,14.531],[24.971,16.38],[22.087,16.772],[20.971,18.38],[18.217,18.691],[16.79,20.455],[13.21,20.455],[12.033,18.866],[10.796,18.508],[9.857,18.972],[9.055,20.33],[6.426,20.614],[5.507,21.853],[5.623,26.646],[7.206,27.794],[8.354,29.377],[13.355,29.469],[15.118,27.578],[18.598,27.507],[20.354,29.377],[26.79,29.545],[27.857,31.028],[28.796,31.492],[45.355,31.469],[47.118,29.578],[51.503,29.43],[53.029,27.62],[57.503,27.43],[58.794,25.794]]],"holes":[[],[]]}'

class _RD4I(SlideBothSnugDesign):
    """Option 4F after its print (23 Dec, David: "the camera when in it stretches it a bit its too skinny, also if the
    camera is the right way up the cable hits the mount").

    Grooves: 0.25 mm more clearance beside each edge (26.1 mm between the groove bottoms for the 25 mm board), and the
    front lips 0.25 mm longer, so the board still has at least 0.5 mm of lip in front of it when pushed to one side.
    Ribbon down: the face strip under the board is cut away across the connector's width, so with the camera right way
    up the ribbon leaves straight down. The board's bottom corners still sit on the groove floors in the side rails.
    Ribbon up still works through the deck opening of 4F.
    """
    CAM_SIDE = 0.70
    CAM_LIP = 1.20
    CAM_SLOT = 1.70
    BAR_H = 3.0

    def face_part(self):
        f = super().face_part()
        hw, hh = B.CAM_BOARD[0] / 2, B.CAM_BOARD[1] / 2
        w = hw - self.CAM_LEDGE
        top = self.U_CAM - hh + self.CAM_FOOT + 0.01
        # a bar under the camera ties the two side rails together, BAR_H tall, below a ribbon window SLOT_H tall
        y0, y1 = self.Y_CAM - hw - 2.0, self.Y_CAM + hw + 2.0
        f = f.union(lbox(-self.t_face, self.CAM_SLOT + self.CAM_FR, y0, y1, self.U_BOT - self.BAR_H, self.U_BOT))
        return f.cut(lbox(-self.t_face - self.boss_l - 6, 0.01, self.Y_CAM - w, self.Y_CAM + w, self.U_BOT - self.BAR_H + self.BAR_H, top))




class _Strong4I(_RD4I):
    """Option 4G after a print broke (24 Dec, David: "pimount broke, lets redesign for strength just like the gps mount
    ... also make the picam slide like .2-.3mm wider it has too much tension").

    Deck: the solid plate with pockets instead of the thin X, about 1.5x as stiff where it bends behind the nose.
    Camera: 0.125 mm more clearance beside each edge (26.65 mm between groove floors), longer lips to match, side rails
    and the bar under the camera thicker. Print it solid (see HOW_TO_PRINT): most of the gain is in the print settings.
    """
    CAM_SIDE = 0.825
    CAM_LIP = 1.35
    CAM_FR = 2.0
    BAR_H = 4.0




class _Gen4I(_Strong4I):
    """Option 4I after the 4G broke (24 Dec, David: "i slid down the camera and the bottom corner snapped off the side
    ... more sleek, for the strength just beef up the mounts in the front ... generative").

    Deck: the layout from a 3D topology optimisation (SIMP, 35 % of the deck area; loads: Pi at 6 g down, nose payload
    down, a nose bump up and back on one corner; held at the four front screws), smoothed so no member is under about
    4 mm, stored in GEN_DECK at the top of this file. Front mounts: pads round the front screws 6 -> 7.5 mm radius, nose slot
    bars 11.5 -> 14 mm wide. Camera: gussets in the two lower corners of the ribbon window tie each side rail into the
    bar, where the 4G's corner snapped.
    """
    GUSSET = 3.0

    def deck(self):
        import json as _json
        z0, t = self.Z_DECK0, self.t_deck
        P = self.outline()
        plate = cq.Workplane("XY").workplane(offset=z0).polyline(P).close().extrude(t)
        g = _json.loads(GEN_DECK)
        d = None
        for poly, holes in zip(g["polys"], g["holes"]):
            w = cq.Workplane("XY").workplane(offset=z0).polyline(poly[:-1]).close().extrude(t)
            for h in holes:
                w = w.cut(cq.Workplane("XY").workplane(offset=z0 - 1).polyline(h[:-1]).close().extrude(t + 2))
            d = w if d is None else d.union(w)
        pi = [M.pw(x, y) for x, y in M.PI_HOLES]
        for p in pi:
            d = d.union(cq.Workplane("XY").workplane(offset=z0).center(*p).circle(4.6).extrude(t))
        for p in self.FRONT:
            d = d.union(cq.Workplane("XY").workplane(offset=z0).center(*p).circle(7.5).extrude(t))
        for s in (1, -1):
            cx, ln = sum(self.NOSE_SLOT) / 2, self.NOSE_SLOT[1] - self.NOSE_SLOT[0]
            d = d.union(cq.Workplane("XY").workplane(offset=z0).center(cx, s * self.NOSE_Y).slot2D(ln + 14.0, 14.0).extrude(t))
            # a 5 mm link from each front-screw pad to its nose pad, so the part is one piece without the Pi fitted
            (fx, fy), (nx_, ny_) = (48.8, s * 10.2), (self.NOSE_SLOT[0], s * self.NOSE_Y)
            L, ang = math.hypot(nx_ - fx, ny_ - fy), math.degrees(math.atan2(ny_ - fy, nx_ - fx))
            d = d.union(cq.Workplane("XY").workplane(offset=z0).center((fx + nx_) / 2, (fy + ny_) / 2).slot2D(L + 5.0, 5.0, ang).extrude(t))
        d = d.union(plate.intersect(cq.Workplane().add(cq.Solid.makeBox(200, 200, 20, Vector(101.0, -100, z0 - 5)))))
        d = d.intersect(plate)
        try:
            d = d.edges("|Z").fillet(1.0)
        except Exception:
            pass
        d = d.cut(cq.Workplane().add(cq.Solid.makeBox(12, 30, 10, Vector(27, -15, z0 - 2))))
        return d.cut(cq.Workplane("XY").workplane(offset=z0 - 1).center(33.0, 10.5).slot2D(9.0, 6.0, 0).extrude(t + 2))

    def face_part(self):
        f = super().face_part()
        hw = B.CAM_BOARD[0] / 2
        w = hw - self.CAM_LEDGE
        G = self.GUSSET
        for s in (-1, 1):
            yc = self.Y_CAM + s * w
            tri = cq.Workplane("YZ").workplane(offset=-self.t_face).polyline([(yc, self.U_BOT), (yc - s * G, self.U_BOT), (yc, self.U_BOT + G)]).close().extrude(self.t_face)
            f = f.union(tri)
        return f

NO.OPTIONS[:] = [d for d in NO.OPTIONS if d.key != "4I"]
NO.OPTIONS.append(_Gen4I("4I", "Generative deck, beefed-up front mounts, camera corner gussets, grooves 26.65 mm", deck="x", trim=True))
sys.argv = ["check_opts.py", "4I"]
runpy.run_path(str(HERE / "check_opts.py"), run_name="__main__")
