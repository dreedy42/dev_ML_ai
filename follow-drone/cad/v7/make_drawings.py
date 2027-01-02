"""Drawing set of rev 7.  python3 make_drawings.py OUTDIR [sheet names ...]
Sheets: ga exploded wiring routes pins base clamp hood tub cover arm mast e1.  All of them take about two minutes."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kit, bay, harness as HA, nose, assemble as A, massprops as MP
import dwg_schem as DS
from drawings import *

FRONT = "Seven Dupont plugs sit on the Pi's own pins, in the gap under the AI HAT: 6, 8, 10 for the flight controller, 4, 30, 32, 33 for the radar. Leave pin 34 empty."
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
    bk.route_sheet(its, L, title="Wire routes", half=47.0, notes=[
        "Path = length along the route. Cut = path plus slack and stripping. own = the part's own lead or legs: do not shorten the antenna. Buy the camera ribbon 200 mm long.",
        "Wires are drawn over everything in front of them. Front (F) and rear (R) motor wires: two clips on each arm.",
        "P1 battery wires run as a twisted pair. P3 has a straight USB-C plug in the hole on the right of the cover. Its cable passes 9 mm above the front right propeller: tie it where it enters the right side cover, so that it can't swing out.", FRONT])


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
        "Right side holds the 5 V converter, left side the receiver, each with one 2.5 mm zip tie. The slots are 2.2 mm wide, loose on purpose, for boards of 35 x 24 mm and 20 x 13 mm up to 2 mm thick. Tape the boards in.",
        "The four pins on top enter the holes in the top plate."])


def cover(bk):
    s = bay.parts()[1]["shape"]
    def dims(p):
        f = p.far; n, g = bay.POST_N, bay.POST_F
        return [H("top", f((-1, 0, 0)), f((1, 0, 0)), "bottom"), V("front", f((0, 0, -1), (-1, 0, 0)), f((0, 0, 1), (-1, 0, 0)), "left"),
                V("top", f((0, -1, 0)), f((0, 1, 0)), "left"), H("top", p.fillet((n[0], n[1] + 2.55, 14))[2], p.fillet((g[0], g[1] + 2.55, 14))[2], "bottom"),
                RAD("top", p.fillet((n[0], n[1] + 2.55, 14)), 2), ANG("right", f((0, 1, 0), (1, 0, 0)), f((0, 0, 1), (0, 1, 0), (1, 0, 0)), "v")]
    bk.part_sheet("Side cover", s, base="side", dims=dims, sections=[("x", 3.0)], print_shape=bay.flip(s), qty=2, titles=dict(front="SEEN FROM INSIDE THE DRONE"), notes=[
        "Drawn: left cover. The right cover is its mirror image plus an opening for the flight controller's USB-C port. Make one of each.",
        "Print standing on its straight top edge, no supports, 0.4 mm nozzle, 0.2 mm layers.",
        "Press straight in from the side onto the neck post and the front post, then one 2.5 mm zip tie round each post.",
        "The two openings in the lower edge let the motor wires out. The notch in the upper edge is for the serial cable that rises to the Pi, under the front body. The Pi's power cable comes in through the window of the right cover."])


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


_G = {}
def groups():
    if not _G: _G.update(MP.groups())
    return _G


def ga(bk):
    G = groups(); al = [i for v in G.values() for i in v]; M, c = centroid(al)
    seen = [i for i in al if not i["name"].startswith("Wire ") or i["name"] == "Wire Receiver antenna"]
    bk.ga_sheet(seen, cg=c, mass=M, notes=["Wires are left out of the views but are in the weight and the balance point. See the wire routes sheet.", "Weight and balance with the battery as drawn. Small screws and zip ties are not in the weight. Lens, wire and board weights are estimates.",
                                 "Dash-dot-dot circles: the area swept by the propellers. Overall sizes are taken over these circles."])


def exploded(bk):
    G = groups(); its = [dict(i) for i in G["kept"]]; of = lambda pre, L: [i for i in L if i["name"].startswith(pre)]
    def join(name, L, qty, off, **k):
        return dict(L[0], name=name, shapes=[s for i in L for s in i["shapes"]], mass=sum(i["mass"] for i in L), qty=qty, offset=off, **k)
    s, f, b = G["stay"], G["front"], G["boards"]
    its += [join("Rear bay tub", of("Rear bay", s), 1, (-20, 0, -160)), join("Side covers, left and right", of("Side cover", s), 2, (0, 0, 20)),
            join("Arm wire clip", of("Arm wire", s), 8, (0, 0, 5)), join("Mast clip", of("Mast", s), 2, (-100, 0, 175)),
            join("5 V converter BEC12S-PRO", b[:1], 1, (-20, -45, -110)), join("Receiver XR1", b[1:], 1, (-20, 45, -110)),
            join("Shard base", of("Front body base", f), 1, (75, 0, 130)), join("Shard sensor clamp", of("Front body sensor", f), 1, (125, 0, 175)),
            join("Camera IMX219", of("Camera", f), 1, (165, 0, 130)), join("Radar LD2450", of("Radar", f), 1, (165, 0, 130)), join("Shard cover", of("Front body cover", f), 1, (75, 0, 285))]
    n = {i["name"]: i for i in its}; n["GPS M10G-5883"]["offset"] = (-60, 0, 220)
    bk.exploded_sheet(its, notes=[f"Wiring (about {sum(i['mass'] for i in G['wires']):.0f} g), small screws and zip ties are not shown or counted here. See the wire routes sheet."])


def shard(name, key, notes, sections):
    def f(bk):
        s = [q for n, q in A.body()[0] if key in n][0]
        bk.part_sheet(name, s, sections=sections, notes=notes)
    return f


PR = "0.4 mm nozzle, 0.2 mm layers. Outer faces are many flat facets: use the STEP file for the shape, this sheet for sizes and holes."
base_ = shard("Shard base", "base", [PR, "Holds the camera, the radar and the Pi. Fix to the frame with the four M3x12 deck screws.", "The camera stands upside down in its slot and its ribbon leaves upwards, through the gap in the sensor clamp. The hole in the deck near the front left is for the radar cable, which turns round inside the bulge on the left wall.", "Side holes F1 and G1 are for the cover's M3x8 screws. The same two are on the other side, mirrored."], [("y", -22.45)])
clamp = shard("Shard sensor clamp", "clamp", [PR, "Holds down the camera and the radar. Three M2.5x8 screws into the base. The camera's ribbon comes up through the gap in the rear edge."], [])
hood = shard("Shard cover", "cover", [PR, "Four M3x8 screws from the sides into the base, in flat seats sunk 2.4 mm: holes A1 and B1, and the same two mirrored on the other side.", "The hole in the right flank is for a straight USB-C plug, up to about 11 x 6 mm."], [("y", 0.0)])


ALL = dict(ga=ga, exploded=exploded, wiring=wiring, routes=routes, pins=pins, base=base_, clamp=clamp, hood=hood, tub=tub, cover=cover, arm=arm, mast=mast, e1=e1)
if __name__ == "__main__":
    out = sys.argv[1]; os.makedirs(out, exist_ok=True); bk = Book()
    for n in sys.argv[2:] or ALL:
        try: ALL[n](bk)
        except Exception as e:
            if len(sys.argv) == 3: raise
            print("FAILED", n, repr(e))
    bk.save(out + "/Follow Drone rev 7 drawings.pdf", out + "/dxf"); bk.png(out, 110)
