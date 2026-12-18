"""One sheet showing the ten lighter options next to the solid version. Reads results/*.json; run check_opts.py first."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import json, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import cadkit, model as M, nose_opts as NO, deck_nose as B

PARTS, ASSY = M.build()
REPL = ("Pi deck", "Nose camera mount", "Camera", "Radar (optional)", "Deck spacers", "Deck screw", "Camera cable")
HIDE = ("Battery", "Strap", "Raspberry", "AI HAT", "Active Cooler", "Pi 5", "Pi power", "MAVLink", "Remote ID", "HAT screws", "GPS")
base = [m for m in cadkit.meshes(PARTS, ASSY, "Follow Drone 7-inch", tol=0.15, ang=0.35) if not m[0].startswith(REPL)]
cols = {"Camera board": (0.08, 0.40, 0.18), "Camera autofocus motor": (0.75, 0.75, 0.78), "Camera lens": (0.1, 0.1, 0.12),
        "Camera ribbon connector": M.CREAM, "Radar board": (0.03, 0.18, 0.12), "Radar antenna patches": M.GOLD, "Radar chip": M.CHIP}


def mesh(s, col, name, tol=0.06):
    v, t = s.tessellate(tol, 0.2)
    return (name, np.array([[p.x, p.y, p.z] for p in v]), np.array(t), col)


def tile(part, mounted, label, sub, W=760, H=560, view=(1.0, 0.5, 0.75), zoom=2.0, focus=(70.0, 0.0, 30.0)):
    ml = list(base) + [mesh(part, M.PRINT, "printed")]
    for name, s in mounted:
        ml.append(mesh(s, cols.get(name.split("/")[1], (0.3, 0.3, 0.3)), name, 0.1))
    im, _ = cadkit.render(ml, view, W=W, H=H, zoom=zoom, focus=focus, hide=HIDE)
    dr = ImageDraw.Draw(im)
    dr.rectangle([0, 0, W, 76], fill=(255, 255, 255))
    dr.text((14, 8), label, fill=(20, 20, 20), font=BOLD)
    dr.text((14, 44), sub, fill=(70, 70, 70), font=FONT)
    return im


BOLD = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 27)
FONT = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 23)

if __name__ == "__main__":
    res = json.load(open("results/options_checks.json"))
    cur = json.load(open("results/deck_nose_checks.json"))
    tiles = [tile(B.build().val(), B.camera_and_radar(), "Printing now (for comparison)", f"{cur['mass_g_est']} g, deck solid, face 74 mm, radar")]
    for D in NO.OPTIONS:
        r = res[D.key]
        sub = f"{r['mass_g']} g, face {round(r['face_width_mm'])} mm, " + ("radar" if D.radar else "no radar")
        tiles.append(tile(D.build().val(), D.camera_and_radar(), f"{D.key}. {D.title}", sub))
        print(D.key, flush=True)
    W, H = tiles[0].size
    cols_n = 4
    rows = (len(tiles) + cols_n - 1) // cols_n
    sheet = Image.new("RGB", (cols_n * W + (cols_n - 1) * 8, 70 + rows * (H + 8)), "white")
    for i, im in enumerate(tiles):
        sheet.paste(im, ((i % cols_n) * (W + 8), 70 + (i // cols_n) * (H + 8)))
        ImageDraw.Draw(sheet).rectangle([(i % cols_n) * (W + 8), 70 + (i // cols_n) * (H + 8), (i % cols_n) * (W + 8) + W - 1, 70 + (i // cols_n) * (H + 8) + H - 1], outline=(200, 200, 200), width=2)
    ImageDraw.Draw(sheet).text((14, 16), "Lighter Pi deck + nose: 10 options (orange = the print; Pi hidden so the deck shows)", fill=(10, 10, 10), font=BOLD)
    sheet.save("../images/pi_deck_nose_10_options.jpg", quality=88)
    print("saved", sheet.size)
