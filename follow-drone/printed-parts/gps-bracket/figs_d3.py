"""Picture of the D3 keyed GPS bracket on the drone: from outside, the GPS in its rim, and the foot."""
import pathlib as _pathlib  # noqa: E402
import sys as _sys  # noqa: E402
_sys.path.insert(0, str(_pathlib.Path(__file__).resolve().parents[2] / "cad"))   # follow-drone/cad: the drone model
import cadkit                     # noqa: E402
import model                      # noqa: E402
from PIL import Image, ImageDraw, ImageFont

PARTS, ASSY = model.build()
assert model.GB.VARIANT == "D3", "the model shows another bracket now"
ml = cadkit.meshes(PARTS, ASSY, "Follow Drone 7-inch", tol=0.08, ang=0.25)
BARE = ("Battery", "Strap", "Remote ID", "Pi ", "MAVLink", "Camera cable")       # hidden so the bracket shows; the frame's battery pad stays
RIM = BARE + ("GPS/", "GPS lead")                          # and the GPS, to show the rim's open front and the arrow
bold, small = ImageFont.truetype(cadkit.font_path(bold=True), 27), ImageFont.truetype(cadkit.font_path(), 23)
W, H = 900, 820
tiles = []
for label, sub, view, zoom, focus, hide in (
        ("From outside", "Solid 6.5 mm arm on the rear-left top plate screw", (-0.5, 1.0, 0.35), 2.9, (-118.0, 12.0, 66.0), BARE),
        ("GPS taken out", "One-way rim: open side and arrow towards the nose", (0.7, -0.55, 0.8), 6.6, (-129.0, 9.0, 88.0), RIM),
        ("Foot", "Screw head in its pocket, 2.4 mm clear of the battery pad", (-0.2, -0.8, 1.0), 5.2, (-113.0, 8.0, 46.0), RIM)):
    im, _ = cadkit.render([m for m in ml if not m[0].startswith(hide)], view, W=W, H=H, zoom=zoom, focus=focus)
    dr = ImageDraw.Draw(im)
    dr.rectangle([0, 0, W, 76], fill=(255, 255, 255))
    dr.text((14, 8), label, fill=(20, 20, 20), font=bold)
    dr.text((14, 44), sub, fill=(70, 70, 70), font=small)
    tiles.append(im)
sheet = Image.new("RGB", (3 * W + 16, H), "white")
for i, im in enumerate(tiles):
    sheet.paste(im, (i * (W + 8), 0))
sheet.save(_pathlib.Path(__file__).resolve().parents[1] / "images" / "gps_bracket_d3_keyed.jpg", quality=90)
print("saved")
