"""Pictures of the Pi deck + camera/radar nose: on the drone from four sides, and as it lies on the print bed."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import cadkit, deck_nose as D, model as M
PARTS, ASSY = M.build()
REPL = ("Pi deck", "Nose camera mount", "Camera", "Radar (optional)", "Deck spacers", "Deck screw", "Camera cable")
ml = [m for m in cadkit.meshes(PARTS, ASSY, "Follow Drone 7-inch", tol=0.12, ang=0.3) if not m[0].startswith(REPL)]
def mesh(s, col, name, tol=0.05):
    v, t = s.tessellate(tol, 0.2); return (name, np.array([[p.x, p.y, p.z] for p in v]), np.array(t), col)
part = D.build().val()
ml += [mesh(part, M.PRINT, "Pi deck with camera and radar nose")]
cols = {"Camera board": (0.08, 0.40, 0.18), "Camera autofocus motor": (0.75, 0.75, 0.78), "Camera lens": (0.1, 0.1, 0.12),
        "Camera ribbon connector": M.CREAM, "Radar board": (0.03, 0.18, 0.12), "Radar antenna patches": M.GOLD, "Radar chip": M.CHIP}
for name, s in D.camera_and_radar():
    ml.append(mesh(s, cols.get(name.split("/")[1], (0.3, 0.3, 0.3)), name, 0.1))
font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 28)
bold = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 30)
views = [((1.0, 0.75, 0.6), 1.15, None, "Whole drone"),
         ((1.0, -0.55, 0.25), 2.6, (100.0, 0.0, 28.0), "Nose: camera (right) and radar (left), tilted 15 deg down"),
         ((0.0, 1.0, 0.05), 2.3, (90.0, 0.0, 30.0), "From the left: face clears the camera plates, 15 mm above the bumpers"),
         ((0.35, -0.3, 1.0), 1.6, (60.0, 0.0, 36.0), "From above: four front screws (two round holes, two slots)")]
tiles = []
for d, z, f, lab in views:
    im, proj = cadkit.render(ml, d, W=1100, H=800, zoom=z, focus=f, hide=() if f is None else ("Battery", "Strap", "Raspberry", "AI HAT", "Active Cooler", "Pi 5", "Pi power", "MAVLink", "Remote ID", "HAT screws"))
    dr = ImageDraw.Draw(im); dr.rectangle([0, 0, 1100, 50], fill=(255, 255, 255)); dr.text((16, 10), lab, fill=(30, 30, 30), font=font)
    tiles.append(im)
sheet = Image.new("RGB", (2210, 1700), "white")
for i, im in enumerate(tiles):
    sheet.paste(im, ((i % 2) * 1110, 90 + (i // 2) * 810))
ImageDraw.Draw(sheet).text((16, 22), "Pi deck with camera and radar nose: one print, orange", fill=(20, 20, 20), font=bold)
sheet.save("../images/pi_deck_nose_solid.jpg", quality=90)
flat = D.to_print(part)
im, _ = cadkit.render([mesh(flat, M.PRINT, "p")], (0.6, -0.8, 0.7), W=900, H=600)
im.save("../images/pi_deck_nose_print_orientation.png")
print("ok")
