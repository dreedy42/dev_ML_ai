"""Build one self-contained HTML file with an interactive 3D view of the model (no network needed to open it).

The geometry is the same solids that export.py writes to STEP, tessellated finely. Numbers on the card come from facts.json.
"""
import base64
import os
import json
import datetime
import numpy as np
from cadquery import Location, Vector
import model

PARTS, ASSY = model.build()
TOP = "Follow Drone 7-inch"
R = Location(Vector(0, 0, 0), Vector(1, 1, 1), -120)          # build axes -> viewer axes (X left, Y up, Z forward), as in the STEP file
F = json.load(open("facts.json"))["facts"]
REV = "v6"
OUT = "viewer/FollowDrone_v6_3D_viewer.html"
TOL, ANG = 0.08, 0.25                                          # mesh accuracy: 0.08 mm chord error

METAL = {model.STEEL, model.BELL, model.ALU, model.GOLD, model.DARK_STEEL, model.COPPER, model.ANODISED, model.TITANIUM}
GLOSS = {model.CARBON, model.CARBON_TOP, model.WEAVE, model.GLASS, model.PROP, model.BATT}
GROUPS = ["Frame", "Motors and propellers", "Electronics and sensors", "Battery and straps", "3D-printed parts"]


def group_of(inst):                                            # the same five groups as the grouped STEP file
    if inst == "Frame":
        return 0
    if inst.startswith(("Motor ", "Propeller ", "Motor wires ", "Motor screw ")):
        return 1
    if inst.startswith(("Battery", "Strap buckle")):
        return 3
    if inst.startswith(("Pi deck", "Deck spacers", "Deck screw", "Nose camera mount", "GPS mast bracket", "Radar bolt")):
        return 4
    return 2


def mat(loc):
    t = loc.wrapped.Transformation()
    m = np.eye(4)
    for i in range(3):
        for j in range(4):
            m[i, j] = t.Value(i + 1, j + 1)
    return m


inst, used = [], []


def walk(an, m, path, tl):
    for n, ref, loc in ASSY[an]:
        mm = m @ mat(loc)
        t = tl or n
        if ref in ASSY:
            walk(ref, mm, path + [n], t)
        else:
            if ref not in used:
                used.append(ref)
            ex = (path[1] if len(path) > 1 else n) if (path and path[0] in ("Frame", "Pi 5 computer stack")) else t
            inst.append({"p": used.index(ref), "e": ex, "g": group_of(t), "n": "/".join(path + [n]),
                         "m": [round(float(x), 4) for x in mm.flatten()[:12]],
                         "s": (1 if "(CCW)" in t else -1) if t.startswith("Propeller") else 0})


walk(TOP, mat(R), [], None)

parts, nv, nt = [], 0, 0
b64 = lambda a: base64.b64encode(a.tobytes()).decode()
for pn in used:
    shape, col = PARTS[pn]
    v, t = shape.tessellate(TOL, ANG)
    pos = np.array([[p.x, p.y, p.z] for p in v], dtype=np.float64)
    idx = np.array(t, dtype=np.uint32)
    lo, hi = pos.min(0), pos.max(0)
    size = np.maximum(hi - lo, 1e-6)
    q = np.round((pos - lo) / size * 65535).astype(np.uint16)      # 16-bit positions: steps of 0.005 mm or finer
    nv += len(pos)
    nt += len(idx)
    parts.append({"n": pn, "c": [round(c, 3) for c in col], "k": 2 if col in METAL else (1 if col in GLOSS else 0),
                  "o": [round(float(x), 4) for x in lo], "z": [round(float(x), 5) for x in size],
                  "v": b64(q), "i": b64(idx.astype(np.uint16) if len(pos) < 65536 else idx), "w": 2 if len(pos) < 65536 else 4})

data = {"groups": GROUPS, "parts": parts, "inst": inst}
card = [
    ("Frame", "iFlight Chimera7 ECO"),
    ("Motor to motor", "327 mm diagonal"),
    ("Size over the propellers", f"{F['overall_length']:.0f} \u00d7 {F['overall_width']:.0f} \u00d7 {F['overall_height']:.0f} mm"),
    ("Propellers", "HQProp 7 \u00d7 4 in, three-blade"),
    ("Motors", "EMAX ECO II 2807 1300KV"),
    ("Flight stack", "MicoAir743 V2 + 55 A ESC"),
    ("Computer", "Raspberry Pi 5 + AI HAT+ 2"),
    ("Camera", "Arducam 8MP IMX219 autofocus"),
    ("Battery", "6S 2000 mAh"),
    ("Weight (estimate)", f"about {F['all_up_mass'] / 1000:.2f} kg with battery"),
    ("Orange parts", "3D-printed"),
    ("Parts", f"{len(used)} unique, {len(inst)} placed"),
]
card_html = "\n".join(f"    <dt>{k}</dt><dd>{v}</dd>" for k, v in card)
today = datetime.date.today()
today = f"{today.day} {today:%B %Y}"
html = open("share_template.html", encoding="utf-8").read()
# three.js r128 (MIT licence) is inlined into the page. Get build/three.min.js from "npm install three@0.128.0"
# and put it in vendor/, or point THREE_JS at it.
three = open(os.environ.get("THREE_JS", "vendor/three.min.js"), encoding="utf-8").read()
assert "</script" not in three
payload = json.dumps(data, separators=(",", ":"))
assert "</script" not in payload
html = html.replace("__CARD__", card_html).replace("__REV__", REV).replace("__DATE__", today)
assert "__" not in html.split("<script")[0], "unfilled placeholder in the page head"
a, b = html.split("/*__THREE__*/")              # insert the library and the data last, so nothing inside them is replaced
html = a + three + b
a, b = html.split("__DATA__")
html = a + payload + b
open(OUT, "w", encoding="utf-8", newline="\n").write(html)
print(f"{OUT}: {len(html) / 1e6:.2f} MB; {len(used)} parts, {len(inst)} placed, {nv} vertices, {nt} triangles (unique parts)")
