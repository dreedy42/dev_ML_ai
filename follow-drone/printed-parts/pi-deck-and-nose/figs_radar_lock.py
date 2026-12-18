"""Pictures of option 4S: the radar slides in from the left and one M2 screw with a washer clamps its corner."""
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

D = [d for d in NO.OPTIONS if d.key == "4S"][0]
part = D.build().val()
ys, us = D.lock()
washer = cq.Workplane("YZ").workplane(offset=1.25).center(ys, us).circle(2.5).circle(1.1).extrude(0.4).val().moved(D.face_loc())
head = cq.Workplane("YZ").workplane(offset=1.65).center(ys, us).circle(1.9).extrude(1.3).val().moved(D.face_loc())
F.cols.update({"Screw head": (0.75, 0.75, 0.78), "Washer": (0.85, 0.85, 0.88)})
screw = [("Lock/Washer", washer), ("Lock/Screw head", head)]
mounted = D.camera_and_radar()
sliding = [(n, s.moved(Location(Vector(0, 30.0, 0)))) if n.startswith("Radar") else (n, s) for n, s in mounted]
v_front, f_nose = (1.0, 0.75, 0.35), (112.0, 10.0, 25.0)
tiles = [
    F.tile(part, mounted + screw, "Radar in, screw in", "One M2 screw + washer clamps the radar's bottom outer corner", view=v_front, zoom=5.0, focus=f_nose),
    F.tile(part, sliding, "Sliding the radar in", "From the outer end, gold side facing out, under the top lip", view=v_front, zoom=5.0, focus=f_nose),
    F.tile(part, [], "The part on its own", "Top lip, end stop by the camera, screw hole at the outer end", view=v_front, zoom=5.0, focus=f_nose),
    F.tile(part, mounted + screw, "From the side", "Radar and camera tilted 15 deg down", view=(0.15, 1.0, 0.25), zoom=4.0, focus=f_nose),
]
W, H = tiles[0].size
sheet = Image.new("RGB", (2 * W + 8, 70 + 2 * (H + 8)), "white")
for i, im in enumerate(tiles):
    sheet.paste(im, ((i % 2) * (W + 8), 70 + (i // 2) * (H + 8)))
ImageDraw.Draw(sheet).text((14, 16), "Nose option 4S: the radar slides in and one M2 screw holds it", fill=(10, 10, 10), font=F.BOLD)
sheet.save("../images/radar_slide_in_4S.jpg", quality=90)
print("saved")
