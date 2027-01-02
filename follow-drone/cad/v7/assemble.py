"""Follow drone rev 7, whole. Puts base + nose + bay + harness + hat together, checks it, and writes the deliverables.
  python assemble.py step     whole-drone STEP, one STEP and STL per printed part, wires.json
  python assemble.py check    every new part and wire against everything else, masses, centre of gravity
Printed parts are orange in the STEP so they stand out; the real filament is Polymaker ASA, black.
"""
import os, sys, json, math
import base
import cadquery as cq
import numpy as np
from cadquery import Vector, Location
import cadkit as C
import model as M
from model import L, PARTS, ASSY
import nose, bay, harness as HA
OUT = os.environ.get("V7_OUT", "/mnt/project-files/Whole drone redesign")      # also holds parts/hat.step, which another design owns
HAT = OUT + "/parts/hat.step"
ORANGE = base.PRINT
ZDK, DECK_SINK = 39.0, 1.8                         # deck top; the deck screws' heads sit this far below it since rev H
TOP = "Follow Drone rev 7"
one = lambda s: s.val() if isinstance(s, cq.Workplane) else s


BODY = OUT + "/parts/A3 Shard body/A3 Shard body.step"            # the front body David picked; its own thread draws it


def front_screws():
    """The cover's M3x8 side screws and the clamp's M2.5x8 screws, rev H places (shard.py: SCR, reach, SINK, CL). The STEP holds only the three prints."""
    cy = cq.Solid.makeCylinder; out = []
    for x, z, y in ((31.0, 35.3, 35.775), (94.0, 33.0, 36.834)):                   # y: where the head seats
        for s in (1, -1):
            d = Vector(0, -s, 0); out.append(cy(2.85, 1.65, Vector(x, s * (y + 1.65), z), d).fuse(cy(1.5, 8.0, Vector(x, s * y, z), d)))
    for x, y in ((108.2, -37.0), (105.0, 37.2), (104.2, -8.2)): out.append(cy(2.2, 1.6, Vector(x, y, ZDK + 2.6)).fuse(cy(1.0, 9.0, Vector(x, y, ZDK - 6.4))))
    return [(f"Front body screw {i}", q) for i, q in enumerate(out, 1)]


def body():
    """[(name, shape)]: base, cover, sensor clamp, then its screws. Told apart by size: the file's names are lost on import."""
    s = sorted(cq.importers.importStep(BODY).val().Solids(), key=lambda q: -q.Volume()); big = sorted(s[:2], key=lambda q: q.BoundingBox().zmax)
    return [("Front body base", big[0]), ("Front body cover", big[1]), ("Front body sensor clamp", s[2])], front_screws()


def hat():
    return cq.importers.importStep(HAT).val().Solids()[0]


def wires():
    return HA.wires(camera_loc=nose.camera_loc(), radar_plug=nose.radar_plug(), ribbon_points=nose.ribbon_points(), bec_pads=bay.bec_pads(), rx_pads=bay.rx_pads())


def new_parts():
    """[(name, shape, print shape, material, group)] of every printed part."""
    out = [(p["name"], one(p["shape"]), one(p["print"]), p.get("material", "ASA")) for m in (bay, HA) for p in m.parts()]
    out += [(n, q, q, "ASA") for n, q in body()[0]]
    return out


def loose():
    """Screws, nuts, connector and boards the new design places: [(name, shape, rgb)]."""
    out = [(n, one(s), c) for m in (bay, HA) for n, s, c in m.hardware()] + [(n, q, M.DARK_STEEL) for n, q in body()[1]] + [(n, one(s), c) for n, s, c in HA.battery_pigtail()]
    return out


def build():
    base.build()
    top = [k for k in ASSY[TOP] if k[0] not in ("GPS holder E1",)]
    ASSY["CNHL Black 6S 2000mAh battery"] = [k for k in ASSY["CNHL Black 6S 2000mAh battery"] if not k[0].startswith("Battery lead")]
    pass
    G = {"1 Frame": [], "2 Motors and propellers": [], "3 Electronics and sensors": [], "4 Battery": [], "5 Printed parts": [], "6 Wires": [], "7 New screws and connectors": []}
    for k in top:
        n = k[0]
        g = "1 Frame" if n == "Frame" else "2 Motors and propellers" if n.startswith(("Motor", "Prop")) else "4 Battery" if n.startswith(("Battery", "Strap", "Remote")) else "3 Electronics and sensors"
        G[g].append(k)
    for i, (x, y) in enumerate(M.DECK_SCREWS, 1):
        G["7 New screws and connectors"].append((f"Deck screw {i}", "M3x12 screw", L(x, y, M.Z_DECKTOP - DECK_SINK)))
    G["3 Electronics and sensors"] += [("Camera", "Arducam IMX219 camera", nose.camera_loc()), ("Radar", "HLK-LD2450 radar (optional)", nose.radar_loc())]

    def put(g, n, s, rgb):
        PARTS[n] = (s, rgb); G[g].append((n, n, L()))
    G["5 Printed parts"].append(("GPS holder E1", "GPS holder E1 (3D print)", L()))
    for n, s, _, mat in new_parts():
        put("5 Printed parts", f"{n} (3D print, {mat})", s, ORANGE)
    for n, s, c in loose():
        elec = n.startswith(("Matek", "Receiver"))
        put("3 Electronics and sensors" if elec else "4 Battery" if n.startswith("Battery lead") else "7 New screws and connectors", n, s, c)
    W = wires()
    for w in W:
        for i, (s, c) in enumerate(w["pieces"]):
            put("6 Wires", f"Wire - {w['name']} {i + 1}" if len(w["pieces"]) > 1 else f"Wire - {w['name']}", one(s), tuple(c))
    ASSY.update(G); ASSY[TOP] = [(g, g, L()) for g in G]
    return W


def wires_json(W):
    out = []
    for w in W:
        P = []
        for i, (s, c) in enumerate(w["pieces"]):
            d = dict(step_name=f"Wire - {w['name']} {i + 1}" if len(w["pieces"]) > 1 else f"Wire - {w['name']}", rgb=[round(v, 3) for v in c])
            cl = getattr(s, "centre_line", None)
            if cl is not None:
                n = max(8, int(cl.Length() / 1.5)); d.update(diameter_mm=round(2 * s.radius, 2), points_mm=[[round(v, 2) for v in p.toTuple()] for p in cl.positions([k / n for k in range(n + 1)])])
            else:
                b = one(s).BoundingBox(); d.update(kind="connector, housing, ribbon or component: use its shape from the STEP", box_mm=[round(v, 1) for v in (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)])
            P.append(d)
        out.append({k: w[k] for k in ("name", "gauge", "conductors", "pins", "length_mm", "cut_mm", "lane", "held_by", "notes")} | {"from": w["from_"], "to": w["to"], "pieces": P})
    rib = [r for r in out if r["name"] == "Camera ribbon"][0]
    q = nose.ribbon_points(); q = q[0] if len(q) == 2 else q
    rib["ribbon_centre_line_mm"] = [[round(float(v), 2) for v in (p.toTuple() if hasattr(p, "toTuple") else p)] for p in q]; rib["ribbon_width_mm"] = 16
    for n, s, c in HA.battery_pigtail():
        cl = s.centre_line; k = int(cl.Length() / 1.5)
        out.append(dict(name=n + " (the battery's own lead)", gauge="12 AWG", **{"from": "battery", "to": "XT60"}, pieces=[dict(step_name=n, rgb=list(c), diameter_mm=round(2 * s.radius, 2), points_mm=[[round(v, 2) for v in p.toTuple()] for p in cl.positions([i / k for i in range(k + 1)])])]))
    return dict(axes="x forward, y left, z up, mm, the STEP's own axes", note="Every wire is a curved centre line. Printed parts are orange in the STEP; the filament is Polymaker ASA, black.", wires=out)


if __name__ == "__main__":
    if "step" in sys.argv:
        d = sys.argv[2] if len(sys.argv) > 2 else OUT
        os.makedirs(d + "/parts", exist_ok=True)
        W = build()
        print("parts, assemblies:", C.write_step(PARTS, ASSY, TOP, d + "/FollowDrone_rev7_whole.step"))
        json.dump(wires_json(W), open(d + "/wires.json", "w"), indent=1)
        r, kids, size = C.read_step(d + "/FollowDrone_rev7_whole.step")
        print(r, kids, [round(v, 1) for v in size], "placed", len(C.placed(ASSY, TOP)))
