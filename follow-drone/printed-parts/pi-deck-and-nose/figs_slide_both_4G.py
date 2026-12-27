"""Pictures of option 4G: wider camera grooves, a ribbon slot in the face and a bar under it, camera the right way up."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
from cadquery import Location, Vector
from PIL import Image, ImageDraw
import cadkit
import figs_opts as F
import nose_opts as NO

D = [d for d in NO.OPTIONS if d.key == "4G"][0]
on_drone = Location(Vector(F.M.PART_DX, 0, 0))                # the part is drawn at design positions, then slid onto the screws
part = D.build().val().moved(on_drone)
bolt = [("Lock/" + n, s.moved(on_drone)) for n, s in D.hardware()]
for n in ("Bolt", "Bolt head", "Nut"):
    F.cols[n] = (0.72, 0.72, 0.76)
F.cols["Camera cable"] = F.M.RIBBON
mounted = [(nm, s.moved(on_drone)) for nm, s in D.camera_and_radar()]
cable = [("Cable/Camera cable", F.PARTS[pn][0].moved(loc)) for p, tl, pn, loc in cadkit.placed(F.ASSY, "Follow Drone 7-inch") if tl == "Camera cable"]
lift = D.face_loc() * Location(Vector(0, 0, 14.0)) * D.face_loc().inverse
sliding = [(nm, s.moved(lift)) if nm.startswith("Camera") else (nm, s) for nm, s in mounted]
v, f = (1.0, -0.75, 0.35), (110.0, -14.0, 23.0)
back, fb = (-1.0, -0.95, 0.75), (98.0, -20.0, 24.0)
tiles = [
    F.tile(part, mounted + bolt + cable, "Camera and radar in", "The camera slides into two side grooves, no screws", view=v, zoom=5.0, focus=f),
    F.tile(part, sliding + bolt, "Sliding the camera in", "From above; thread the ribbon through the slot first", view=v, zoom=5.0, focus=f),
    F.tile(part, [], "The holder on its own", "Ribbon slot low in the face, 3 mm bar under it", view=v, zoom=5.0, focus=f),
    F.tile(part, mounted + bolt + cable, "From behind", "The ribbon comes out of the slot and up through the deck", view=back, zoom=5.0, focus=fb),
]
W, H = tiles[0].size
sheet = Image.new("RGB", (2 * W + 8, 70 + 2 * (H + 8)), "white")
for i, im in enumerate(tiles):
    sheet.paste(im, ((i % 2) * (W + 8), 70 + (i // 2) * (H + 8)))
ImageDraw.Draw(sheet).text((14, 16), "Nose option 4G: 26.4 mm camera grooves, ribbon slot, bar under the camera", fill=(10, 10, 10), font=F.BOLD)
sheet.save("../images/slide_both_4G.jpg", quality=90)
print("saved")
