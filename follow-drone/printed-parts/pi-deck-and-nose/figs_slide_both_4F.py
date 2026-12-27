"""Pictures of option 4F: camera lower with a ribbon ramp, snugger grooves, peaked radar groove."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
from cadquery import Location, Vector
from PIL import Image, ImageDraw
import figs_opts as F
import nose_opts as NO

D = [d for d in NO.OPTIONS if d.key == "4F"][0]
part = D.build().val()
bolt = [("Lock/" + n, s) for n, s in D.hardware()]
for n in ("Bolt", "Bolt head", "Nut"):
    F.cols[n] = (0.72, 0.72, 0.76)
mounted = D.camera_and_radar()
lift = D.face_loc() * Location(Vector(0, 0, 14.0)) * D.face_loc().inverse
sliding = [(nm, s.moved(lift)) if nm.startswith("Camera") else (nm, s) for nm, s in mounted]
v, f = (1.0, -0.75, 0.35), (112.0, -14.0, 25.0)
tiles = [
    F.tile(part, mounted + bolt, "Camera and radar in", "The camera sits in two side grooves, no screws", view=v, zoom=5.0, focus=f),
    F.tile(part, sliding + bolt, "Dropping the camera in", "From above; the grooves are closed at the bottom", view=v, zoom=5.0, focus=f),
    F.tile(part, [], "The holder on its own", "Camera grooves on the right, radar rails on the left", view=v, zoom=5.0, focus=f),
    F.tile(part, mounted + bolt, "From the front", "Camera 5 mm lower on the face than 4E", view=(1.0, 0.0, 0.1), zoom=4.5, focus=(112.0, 0.0, 25.0)),
]
W, H = tiles[0].size
sheet = Image.new("RGB", (2 * W + 8, 70 + 2 * (H + 8)), "white")
for i, im in enumerate(tiles):
    sheet.paste(im, ((i % 2) * (W + 8), 70 + (i // 2) * (H + 8)))
ImageDraw.Draw(sheet).text((14, 16), "Nose option 4F: camera 5 mm lower, ribbon ramp, snugger grooves, peaked radar groove", fill=(10, 10, 10), font=F.BOLD)
sheet.save("../images/slide_both_4F.jpg", quality=90)
print("saved")
