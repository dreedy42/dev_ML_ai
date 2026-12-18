"""Pictures of option 4C: the radar slides in, open front and back, and an M3 bolt with a nut stops it."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
from cadquery import Location, Vector
from PIL import Image, ImageDraw
import figs_opts as F
import nose_opts as NO

D = [d for d in NO.OPTIONS if d.key == "4C"][0]
part = D.build().val()
bolt = [("Lock/" + n, s) for n, s in D.hardware()]
for n in ("Bolt", "Bolt head", "Nut"):
    F.cols[n] = (0.72, 0.72, 0.76)
mounted = D.camera_and_radar()
sliding = [(nm, s.moved(Location(Vector(0, 32.0, 0)))) if nm.startswith("Radar") else (nm, s) for nm, s in mounted]
v, f = (1.0, 0.75, 0.35), (112.0, 12.0, 25.0)
tiles = [
    F.tile(part, mounted + bolt, "Radar in, bolt in", "M3x25 bolt down past the radar's end, nut underneath", view=v, zoom=5.0, focus=f),
    F.tile(part, sliding, "Sliding the radar in", "Edges run in the top and bottom grooves", view=v, zoom=5.0, focus=f),
    F.tile(part, [], "The holder on its own", "Open front, open back, end stop by the camera", view=v, zoom=5.0, focus=f),
    F.tile(part, mounted + bolt, "From behind", "Room behind the radar for its connector and parts", view=(-0.6, 1.0, 0.3), zoom=4.5, focus=f),
]
W, H = tiles[0].size
sheet = Image.new("RGB", (2 * W + 8, 70 + 2 * (H + 8)), "white")
for i, im in enumerate(tiles):
    sheet.paste(im, ((i % 2) * (W + 8), 70 + (i // 2) * (H + 8)))
ImageDraw.Draw(sheet).text((14, 16), "Nose option 4C: the radar slides in, an M3 bolt and nut stop it", fill=(10, 10, 10), font=F.BOLD)
sheet.save("../images/radar_open_4C.jpg", quality=90)
print("saved")
