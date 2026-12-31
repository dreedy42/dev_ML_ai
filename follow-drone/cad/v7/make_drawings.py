"""Drawing set for the parts of rev 7 that stay whatever body goes on the front.  python3 make_drawings.py OUTDIR [sheet names ...]
Sheets: wiring pins routes tub cover arm mast e1.  The whole-drone, exploded and front-end sheets follow once the front body is chosen."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kit, bay, harness as HA, nose, assemble as A
import dwg_schem as DS
from drawings import *

FRONT = "The front end (camera, radar and Pi mount) is provisional: wires S1, S4 and the last part of P3 will change with the front body."
UP = lambda s: shp(s).rotate(Vector(0, 0, 0), Vector(1, 0, 0), 90)            # clips: profile (x, y) to (x, z), length along -y
c3 = lambda x, y, z: (x, -z, y)


def wiring(bk):
    d = DS.placeholder_wiring(); d["notes"] = [*d["notes"], "GPS and receiver wire colours are typical ones: go by the names printed at each end, not by the colour.", "Twist the battery's own two leads together (one turn per 45 mm) and keep them low, away from the GPS."]
    bk.wiring_sheet(**d)


def pins(bk):
    bk.pin_sheet(DS.pin_rows(HA.pins()))


def routes(bk):
    W = A.wires(); q = nose.ribbon_points(); q = q[0] if len(q) == 2 else q
    rib = [p.toTuple() if hasattr(p, "toTuple") else p for p in q]
    L = DS.from_harness(W, ribbon=rib)
    for l in L:
        l["cut"] = {"Receiver antenna": "own", "ESC to FC lead": "own", "Capacitor 470 uF": "own", "Camera ribbon": "200"}.get(l["name"], l["cut"])
        if l["name"].startswith("Converter output"): l["spec"] = "USB-C, 4 mm"
    its = kept_items(kit.load(skip=())) + [item(p["name"], p["shape"]) for p in bay.parts() + HA.parts()]
    bk.route_sheet(its, L, title="Wire routes", notes=[
        "Path = length along the route. Cut = path plus slack and stripping. own = the part's own lead or legs: do not shorten the antenna. Buy the camera ribbon 200 mm long.",
        "Wires are drawn over everything in front of them. Front (F) and rear (R) motor wires: two clips on each arm.",
        "P1 battery wires run as a twisted pair. P3 needs a right-angle USB-C plug with the cable leaving downwards.", FRONT])


def tub(bk):
    s = bay.parts()[0]["shape"]; zf = 3.0
    def dims(p):
        A_ = p.holes; f = p.far
        return [H("top", f((-1, 0, 0)), f((1, 0, 0)), "bottom"), V("front", f((0, 0, -1), (-1, 0, 0)), f((0, 0, 1), (-1, 0, 0)), "left"),
                V("front", f((0, 0, -1), (-1, 0, 0)), p.pt(-117.0, 15.7, 31.8, 3), "left"),
                H("top", A_[0].pos, A_[2].pos, "bottom"), V("top", A_[0].pos, A_[1].pos, "right"), V("top", f((0, -1, 0)), f((0, 1, 0)), "left"),
                H("top", f((-1, 0, 0)), A_[0].pos, "bottom"), HOLE("top", A_),
                V("right", f((0, 0, -1)), f((0, 1, 0)), "right")]
    bk.part_sheet("Rear bay tub", s, base="side", dims=dims, sections=[("x", -79.0)], print_shape=s, notes=[
        "Print standing on its floor, no supports, 0.4 mm nozzle, 0.2 mm layers.",
        "Fix from below with four M3x6 button-head screws. They cut their own thread in holes A1 to A4: stop when snug.",
        "Right side holds the 5 V converter, left side the receiver, each with one 2.5 mm zip tie. The slots fit boards of 35 x 24 x 1.2 mm and 20 x 13 x 1.0 mm. The thicknesses are estimates: measure both boards first.",
        "The four pins on top enter the holes in the top plate."])


def cover(bk):
    s = bay.parts()[1]["shape"]
    def dims(p):
        f = p.far; n, g = bay.POST_N, bay.POST_F
        return [H("top", f((-1, 0, 0)), f((1, 0, 0)), "bottom"), V("front", f((0, 0, -1), (-1, 0, 0)), f((0, 0, 1), (-1, 0, 0)), "left"),
                V("top", f((0, -1, 0)), f((0, 1, 0)), "left"), H("top", p.fillet((n[0], n[1] + 2.55, 14))[2], p.fillet((g[0], g[1] + 2.55, 14))[2], "bottom"),
                RAD("top", p.fillet((n[0], n[1] + 2.55, 14)), 2), ANG("right", f((0, 1, 0), (1, 0, 0)), f((0, 0, 1), (0, 1, 0), (1, 0, 0)), "v")]
    bk.part_sheet("Side cover", s, base="side", dims=dims, sections=[("x", 3.0)], print_shape=s, qty=2, titles=dict(front="SEEN FROM INSIDE THE DRONE"), notes=[
        "Drawn: left cover. The right cover is its mirror image plus an opening for the flight controller's USB-C port. Make one of each.",
        "Print standing on its lower edge, no supports, 0.4 mm nozzle, 0.2 mm layers.",
        "Press straight in from the side onto the neck post and the front post, then one 2.5 mm zip tie round each post.",
        "The two openings in the lower edge let the motor wires out. The notch in the upper edge is for the two cables that rise to the Pi, under the front body."])


def arm(bk):
    s = UP(HA.arm_clip())
    def dims(p):
        q = lambda *a: p.pt(*c3(*a))
        return [H("front", q(-9.7, -.3, 8), q(9.7, -.3, 8), "bottom"), H("front", q(-7.9, 0, 8), q(7.9, 0, 8), "bottom"), H("front", q(-6.4, -.05, 8), q(6.4, -.05, 8), "bottom"), H("front", q(-3.95, 6, 8), q(3.95, 6, 8), "top"),
                V("front", q(-5, 11, 6.3), q(-8.2, -1.8, 8), "left"), V("front", q(7.9, -.05, 8), q(7.9, 6, 8), "right"), V("front", q(7.9, -.05, 8), q(3.2, 8.25, 7.4), "right"),
                H("right", q(8.2, -1.8, 0), q(8.2, -1.8, 8), "bottom"), H("right", q(5, 11, 1.9), q(5, 11, 6.1), "top"), ANG("right", q(3.9, 6.6, 8), q(5, 11, 6.3), "v")]
    bk.part_sheet("Arm wire clip", s, base="side", dims=dims, print_shape=HA.arm_clip(), titles=dict(front="ACROSS THE ARM", right="ALONG THE ARM"), material="TPU 95A, printed", rho=1.21, qty=8, notes=[
        "Print lying on the flat end face, no supports.",
        "Two on every arm: 26 and 60 mm from the arm bolt at the front, 30 and 90 mm at the rear. Sloping end towards the motor.",
        "Snap on from above over the three motor wires lying side by side, then one 2.5 mm zip tie in the groove.",
        "Snap force not tested: print one and try it first."])


def mast(bk):
    s = UP(HA.mast_clip())
    def dims(p):
        q = lambda *a: p.pt(*c3(*a))
        return [H("front", q(-11.05, -2.3, 8), q(7.95, -3, 8), "bottom"), V("front", q(-5.1, -5.8, 8), q(-5.1, 5.8, 8), "left"), H("front", q(-4.4, 4.1, 8), q(4.4, 3.2, 8), "top"),
                V("front", q(4.4, -4.1, 8), q(4.4, 3.2, 8), "right"), V("front", q(6.3, -1.6, 8), q(6.3, 1.6, 8), "right"), RAD("front", p.fillet(c3(-5.9, 0, 4))), H("right", q(5.5, -5.8, 0), q(5.5, -5.8, 8), "bottom")]
    bk.part_sheet("Mast clip", s, base="side", dims=dims, print_shape=HA.mast_clip(), titles=dict(front="ALONG THE LEG (nose to the right)", right="FROM THE NOSE", top="FROM OUTSIDE"), material="TPU 95A, printed", rho=1.21, qty=2, notes=[
        "Print lying on the flat end face, no supports.",
        "Pushes onto the left leg of GPS holder E1 from behind. The front channel takes the GPS lead, the rear channel the receiver's antenna rod.",
        "One 2.5 mm zip tie in the groove. Snap force not tested: print one and try it first."])


def e1(bk): e1_sheet(bk)


ALL = dict(wiring=wiring, routes=routes, pins=pins, tub=tub, cover=cover, arm=arm, mast=mast, e1=e1)
if __name__ == "__main__":
    out = sys.argv[1]; os.makedirs(out, exist_ok=True); bk = Book()
    for n in sys.argv[2:] or ALL:
        try: ALL[n](bk)
        except Exception as e:
            if len(sys.argv) == 3: raise
            print("FAILED", n, repr(e))
    bk.save(out + "/Follow Drone rev 7 drawings.pdf", out + "/dxf"); bk.png(out, 110)
