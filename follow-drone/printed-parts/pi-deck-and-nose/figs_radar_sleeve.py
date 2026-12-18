"""Pictures of option 4B: the radar slides into a closed sleeve and a bolt with a nut stops it sliding out."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parent))
import cadquery as cq
from cadquery import Location, Vector
from PIL import Image, ImageDraw
import figs_opts as F
import nose_opts as NO
import deck_nose as B

D = [d for d in NO.OPTIONS if d.key == "4B"][0]
part = D.build().val()
y0, u0, u1, yb = D.pocket()
W = D.WALL
n = D.D_IN / 2
shank = cq.Workplane("XY").workplane(offset=u0 - W - 2.4).center(n, yb).circle(1.5).extrude(u1 - u0 + 2 * W + 4.4).val()
head = cq.Workplane("XY").workplane(offset=u1 + W).center(n, yb).circle(2.75).extrude(3.0).val()
nut = cq.Workplane("XY").workplane(offset=u0 - W - 2.4).center(n, yb).polygon(6, 6.35).extrude(2.4).val()
bolt = [("Lock/Bolt", s.moved(D.face_loc())) for s in (shank, head, nut)]
F.cols.update({"Bolt": (0.72, 0.72, 0.76)})
mounted = D.camera_and_radar()
sliding = [(nm, s.moved(Location(Vector(0, 32.0, 0)))) if nm.startswith("Radar") else (nm, s) for nm, s in mounted]
v, f = (1.0, 0.75, 0.35), (112.0, 12.0, 25.0)
tiles = [
    F.tile(part, mounted + bolt, "Radar in, bolt in", "The bolt crosses the open end; a nut underneath", view=v, zoom=5.0, focus=f),
    F.tile(part, sliding, "Sliding the radar in", "Into the open end, antennas facing forward", view=v, zoom=5.0, focus=f),
    F.tile(part, [], "The sleeve on its own", "Closed on 3 sides, thin front wall over the antennas", view=(1.0, 1.1, 0.2), zoom=5.0, focus=f),
    F.tile(part, mounted + bolt, "From the side", "Radar and camera tilted 15 deg down", view=(0.15, 1.0, 0.25), zoom=4.0, focus=f),
]
Wd, H = tiles[0].size
sheet = Image.new("RGB", (2 * Wd + 8, 70 + 2 * (H + 8)), "white")
for i, im in enumerate(tiles):
    sheet.paste(im, ((i % 2) * (Wd + 8), 70 + (i // 2) * (H + 8)))
ImageDraw.Draw(sheet).text((14, 16), "Nose option 4B: the radar slides into a sleeve, a bolt and nut stop it sliding out", fill=(10, 10, 10), font=F.BOLD)
sheet.save("../images/radar_sleeve_4B.jpg", quality=90)
print("saved")
