"""Picture of the three bracket options on the rear-left corner of the drone, next to the one David printed."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import json
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import cadkit                     # noqa: E402
import gps_bracket as GB          # noqa: E402
import gps_mast_v2 as V           # noqa: E402
import model                      # noqa: E402


def untrimmed_pad():
    """The kit's anti-slip pad as it really is: model.py trims its corner round the printed bracket, this does not."""
    pad = model.prism(model.TRACE["top_plate"], model.Z_ROOF, model.Z_PAD).intersect(
        model.box(-35.0, 0, model.Z_ROOF + model.Z_PAD / 2, 170.0, 31.0, model.Z_PAD))
    for s in model.TRACE["top_slots"]:
        pad = pad.cut(model.prism(s, model.Z_ROOF - 1.0, model.Z_PAD + 2.0))
    return pad.val()



R = json.load(open("results/v2_checks.json"))
STRENGTH = {"printed": (100, 100), "A": (54, 50), "B": (24, 25), "C": (20, 44)}      # from the strength run (side, fore-aft)
PARTS, ASSY = model.build()
HIDE = ("GPS mast bracket", "GPS lead", "Receiver antenna", "Battery pad", "Battery", "Strap", "Pi ", "Raspberry", "AI HAT",
        "Active Cooler", "Deck", "MAVLink", "Pi power", "Camera cable")
ml_all = cadkit.meshes(PARTS, ASSY, "Follow Drone 7-inch", tol=0.15, ang=0.35)
base = [m for m in ml_all if not any(h in m[0] for h in HIDE) and not m[0].startswith("GPS")]
gps = [m for m in ml_all if m[0].startswith("GPS/") or m[0].startswith("GPS foam pad")]
old_gps = np.array([model.GPS_X, model.GPS_Y, model.GPS_Z])


def mesh_of(shape, col, name):
    v, t = shape.tessellate(0.05, 0.2)
    return (name, np.array([[p.x, p.y, p.z] for p in v]), np.array(t), col)


pad = mesh_of(untrimmed_pad(), model.PAD, "pad")
VIEW, ZOOM, FOCUS = tuple(float(v) for v in sys.argv[1].split(",")) if len(sys.argv) > 1 else (0.15, -1.0, 1.1), 2.6, (-118.0, 12.0, 58.0)
font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 34)
small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 25)
panels = []
for key, title in (("printed", "What you printed"), ("A", V.VARIANTS["A"]["name"]), ("B", V.VARIANTS["B"]["name"]), ("C", V.VARIANTS["C"]["name"])):
    if key == "printed":
        solid, gpos, col = GB.build().val(), np.array(R["printed"]["gps_centre"]), (0.80, 0.80, 0.80)
    else:
        p = V.VARIANTS[key]
        solid, gpos, col = V.build(p).val(), np.array(V.Geo(p).GPS), model.PRINT
    d = gpos - old_gps
    ml = base + [pad, mesh_of(solid, col, "bracket")] + [(n, v + d, t, c) for n, v, t, c in gps]
    side, _ = cadkit.render(ml, (-0.45, 1.0, 0.42), W=900, H=860, zoom=2.8, focus=(-120.0, 16.0, 70.0))
    im, proj = cadkit.render(ml, VIEW, W=900, H=760, zoom=ZOOM * 0.92, focus=FOCUS)
    pt = proj((-110.5, 10.0, 37.0))                                       # where the printed foot overlaps the pad
    di = ImageDraw.Draw(im)
    di.ellipse([pt[0] - 40, pt[1] - 40, pt[0] + 40, pt[1] + 40], outline=(210, 30, 30) if key == "printed" else (30, 150, 60), width=5)
    col_im = Image.new("RGB", (900, 150 + 860 + 760), "white")
    col_im.paste(side.crop((0, 0, 900, 860)), (0, 150))
    col_im.paste(im, (0, 150 + 860))
    dr = ImageDraw.Draw(col_im)
    dr.text((24, 14), title.replace("  ", ": "), fill=(20, 20, 20), font=font)
    r = R[key]
    s = STRENGTH[key]
    gap = r["battery_pad_gap_mm"]
    padtxt = "sits on the battery pad" if r["battery_pad_overlap_mm3"] > 0 else f"clears the battery pad by {gap:.1f} mm"
    strtxt = "strength: reference" if key == "printed" else f"strength vs yours: {min(s)}-{max(s)} %"
    lines = [f"{r['rise_mm']:.1f} mm tall,  about {r['mass_g']:.1f} g,  base {r['base_footprint_mm'][0]:.0f} x {r['base_footprint_mm'][1]:.0f} mm",
             f"{padtxt},  {strtxt}"]
    for i, ln in enumerate(lines):
        dr.text((24, 64 + i * 36), ln, fill=(60, 60, 60), font=small)
    dr.rectangle([0, 150 + 860, 900, 150 + 860 + 50], fill=(255, 255, 255))
    dr.text((24, 150 + 860 + 12), "from above, inside: foot vs battery pad (circled)", fill=(90, 90, 90), font=small)
    dr.text((24, 162), "side view, from outside the drone", fill=(90, 90, 90), font=small)
    im = col_im
    panels.append(im)
W, H = panels[0].size
sheet = Image.new("RGB", (W * 4 + 30, H), "white")
for i, im in enumerate(panels):
    sheet.paste(im, (i * (W + 10), 0))
sheet.save("../images/gps_bracket_options.jpg", quality=88)
print(sheet.size)
