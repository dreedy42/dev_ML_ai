"""Annotated views of the 7-inch model. Run verify.py (facts.json) and export.py (mesh.pkl) first. Pictures go to ../docs/images/."""
import json
import math
import numpy as np
from PIL import Image, ImageDraw
import annot as A
import model
import render as R

F = json.load(open("facts.json"))["facts"]
OUT = "../docs/images/"
sw = lambda x, y, z: np.array([y, z, x], float)          # build frame -> exported frame
C = A.centre
W, H = 1600, 1000
STACK_ZOOM = 1.72
NOSE = "Pi deck with camera and radar nose"


def verts(prefix):
    out = [R.meshes[pn][0] @ m[:3, :3].T + m[:3, 3] for path, pn, m, tl in R.instances if path.startswith(prefix)]
    return np.concatenate(out)          # exported frame: columns are build y, z, x


nose_v = verts(NOSE)
nose_top = sw(106.0, 14.0, model.Z_DECKTOP)               # on the flat shelf behind the radar


def dim_line(dr, p0, p1, text, off=(0, 0), col=A.BLUE, fnt=None):
    fnt = fnt or A.font(22, True)
    dr.line([p0, p1], fill=col, width=3)
    for p in (p0, p1):
        dr.ellipse([p[0] - 5, p[1] - 5, p[0] + 5, p[1] + 5], fill=col)
    mx, my = (p0[0] + p1[0]) / 2 + off[0], (p0[1] + p1[1]) / 2 + off[1]
    w, h = dr.textbbox((0, 0), text, font=fnt)[2:]
    dr.rounded_rectangle([mx - w / 2 - 6, my - h / 2 - 5, mx + w / 2 + 6, my + h / 2 + 7], 5, fill=(255, 255, 255), outline=col)
    dr.text((mx - w / 2, my - h / 2 - 2), text, font=fnt, fill=col)


# ---- 1 layout
im, proj = A.shot(sw(1.0, 0.85, 0.75), zoom=1.0, W=W, H=H)
items = [
    (C("Pi 5 computer stack/AI HAT+ 2"), "Pi 5 + cooler + AI HAT+ 2", {"y": 340}),
    (nose_top, "Printed Pi deck and nose", {"side": "l", "y": 880}),
    (C("Camera/"), "Autofocus camera", {"y": 740}),
    (C("Radar (optional)"), "Radar (optional)", {"y": 810}),
    (C("Propeller FL"), "7-inch propeller", {"y": 880}),
    (C("Motor FL/"), "2807 motor", {"side": "r", "y": 810}),
    (C("GPS/"), "GPS on its printed bracket", {"y": 150}),
    (C("Remote ID/"), "Remote ID module", {"y": 160}),
    (C("Battery/Battery body"), "6S 2000 mAh battery", {"y": 250}),
    (C("Battery/XT60 battery side") + sw(-3, -14, -6.5), "XT60 in the rear mount", {"side": "r", "y": 215}),
    (sw(model.STACK_X + 12, 20, 21), "Flight stack, inside the body", {"side": "r", "y": 680}),
]
A.callouts(im, proj, items, "Layout: where each part sits", W=W, H=H).save(OUT + "layout.png")

# ---- 2 top view with propeller clearance
BAND = 150
im, proj = A.shot(sw(0.0001, 0, 1), zoom=0.93, W=W, H=H + BAND, top=BAND, focus=sw((model.FRONT_M[0] + model.REAR_M[0]) / 2, 0, 0))
dr = ImageDraw.Draw(im)
dr.text((40, 28), "Top view: propeller clearance", font=A.font(34, True), fill=A.INK)
zp = F["prop_plane_z"]
for tag, (mx, my) in model.MOTORS.items():
    pts = [proj(sw(mx + model.PROP_R * math.cos(a), my + model.PROP_R * math.sin(a), zp)) for a in np.linspace(0, 2 * math.pi, 121)]
    for k in range(0, 120, 2):
        dr.line([pts[k], pts[k + 1]], fill=A.RED, width=3)
fm, rm = model.FRONT_M, model.REAR_M


def gap_from(px, py, m):
    d = math.hypot(px - m[0], py - m[1])
    return (m[0] + (px - m[0]) * model.PROP_R / d, m[1] + (py - m[1]) * model.PROP_R / d), d - model.PROP_R


# the nose's nearest corner beside the front-left propeller, battery corner beside the rear propeller
near = nose_v[(nose_v[:, 1] > model.Z_PROP - 8.0) & (nose_v[:, 1] < model.Z_PROP + model.HUB_H + 10.0)]
px, py = min(((v[2], v[0]) for v in near), key=lambda p: math.hypot(p[0] - fm[0], p[1] - fm[1]))
q, g1 = gap_from(px, py, fm)
assert abs(g1 - F["prop_clearance"][NOSE]) < 0.3, (g1, F["prop_clearance"][NOSE])
dim_line(dr, proj(sw(px, py, zp)), proj(sw(q[0], q[1], zp)), f"{g1:.0f} mm", off=(-36, -82))
px, py = model.BATT_REAR, -model.BATT_W / 2
q, g2 = gap_from(px, py, (rm[0], -rm[1]))
assert abs(g2 - F["prop_clearance"]["Battery and straps"]) < 0.3, (g2, F["prop_clearance"]["Battery and straps"])
dim_line(dr, proj(sw(px, py, zp)), proj(sw(q[0], q[1], zp)), f"{g2:.0f} mm", off=(-50, 6))
dim_line(dr, proj(sw(fm[0], fm[1], zp)), proj(sw(fm[0], -fm[1], zp)), "270 mm between front motors", col=A.GREEN)
dim_line(dr, proj(sw(fm[0], -fm[1] - 62, zp)), proj(sw(rm[0], -fm[1] - 62, zp)), "199 mm", off=(52, 0), col=A.GREEN)
fnt = A.font(24)
A.label(dr, (40, 108), "Red dashed circles: the area each propeller sweeps", fnt)
A.label(dr, (700, 108), "Blue: gaps from the nose (the smallest) and the battery", fnt)
A.label(dr, (W - 40, 46), "Nose is at the top of this view", fnt, anchor="r")
im.save(OUT + "top.png")
json.dump({"nose_gap": round(g1, 1), "battery_gap": round(g2, 1)}, open("fig_gaps.json", "w"))

# ---- 3 side view with heights
im, proj = A.shot(sw(0, 1, 0.0001), zoom=1.0, W=W, H=H, hide=("Propeller FL", "Propeller RL", "Motor FL", "Motor RL", "Motor wires FL", "Motor wires RL", "Motor screw FL", "Motor screw RL", "Frame/Arm FL", "Frame/Arm RL", "Frame/Arm bumper FL", "Frame/Arm bumper RL"))
dr = ImageDraw.Draw(im)
dr.text((40, 28), "Side view: heights", font=A.font(34, True), fill=A.INK)


def hmark(z0, z1, x, text, off):
    dim_line(dr, proj(sw(x, 140, z0)), proj(sw(x, 140, z1)), text, off=off)


hmark(0, 34, 129, "frame body 34 mm", (10, 110))
hmark(34, F["pi_top_z"], 60, f"Pi stack {F['pi_top_z'] - 34:.0f} mm above the frame", (60, -110))
hmark(34, F["battery_top_z"], -40, f"battery {F['battery_top_z'] - 34:.0f} mm above the frame", (-60, -190))
hmark(F["lowest_point"], F["height_above_frame_bottom"], -175, f"{F['overall_height']:.0f} mm overall", (0, 170))
A.label(dr, (40, 120), "Left-hand motors and arms hidden", A.font(24))
A.label(dr, (40, 170), "Nose is on the left", A.font(24))
im.save(OUT + "side.png")

# ---- 4 computer stack close-up: a framed detail panel with the labels outside it
hide = tuple(f"{p} {t}" for p in ("Propeller", "Motor", "Motor wires", "Motor screw") for t in ("FL", "FR", "RL", "RR"))
PX, PY, PW, PH = 440, 90, 720, 880
pim, pproj = A.shot(sw(0.9, 1.0, 0.6), zoom=STACK_ZOOM, W=PW, H=PH, focus=sw(64, -9, 34), hide=hide + ("Frame/Arm", "Battery", "Strap", "XT60", "GPS", "Receiver antenna", "Frame/Rear mount", "Frame/Antenna mast", "Remote ID"))
im = Image.new("RGB", (W, H), (247, 248, 249))
im.paste(pim, (PX, PY))
ImageDraw.Draw(im).rectangle([PX, PY, PX + PW - 1, PY + PH - 1], outline=A.EDGE, width=2)
proj = lambda p: (pproj(p)[0] + PX, pproj(p)[1] + PY)
v = verts("Pi 5 computer stack/Raspberry Pi 5/Pi 5 ports")
front = v[v[:, 2] > v[:, 2].max() - 4]
usb = np.array([0.0, front[:, 1].max(), front[:, 2].max() - 6])
v = verts("Pi 5 computer stack/AI HAT+ 2/AI HAT+ 2 board")
hat = np.array([v[:, 0].max() - 8, v[:, 1].max(), v[:, 2].max() - 10])       # near the board's front-left corner
items = [
    (C("Pi 5 computer stack/AI HAT+ 2/AI HAT+ 2 heatsink"), "AI HAT+ 2 heatsink", {"side": "r"}),
    (hat, "AI HAT+ 2", {"side": "l"}),
    (sw(model.PI_X0 + 42, model.PI_Y0 + 50, model.Z_PI + 8), "Active Cooler, under the HAT", {"side": "r", "y": 732}),
    (sw(model.PI_X0 + 70, model.PI_Y0 + 54, model.Z_PI + 1), "Raspberry Pi 5", {"side": "l"}),
    (usb, "USB end faces the nose", {"side": "l"}),
    (sw(model.PI_X0 + 61.5, model.PI_Y0 + 52.5, model.Z_PI - 5), "11 mm nylon standoffs", {"side": "r", "y": 871}),
    (nose_top, "Printed Pi deck and nose", {"side": "l"}),
    (C("Pi 5 computer stack/AI HAT+ 2/GPIO pins"), "Header pins", {"side": "r"}),
    (C("MAVLink serial lead"), "Serial lead to flight controller", {"side": "r", "y": 594}),
    (C("Camera/"), "Autofocus camera", {"side": "l"}),
    (C("Radar (optional)"), "Radar (optional)", {"side": "l"}),
]
A.callouts(im, proj, items, "Computer stack and camera", W=W, H=H).save(OUT + "stack.png")

# ---- 5 battery and power connector
im, proj = A.shot(sw(-1.0, 0.8, 0.75), zoom=1.08, W=W, H=H, top=80, hide=hide)
zt = model.Z_BATT + model.BATT_H + 1.5
items = [
    (sw(model.BATT_X + 8, 30, model.Z_BATT + 20), "Battery on its wide face"),
    (sw(model.STRAP_X[0], 22, zt), "Front strap, through the top plate slots"),
    (sw(model.STRAP_X[1], 22, zt), "Rear strap"),
    (C("Remote ID/"), "Remote ID module, on velcro"),
    (C("Battery/XT60 battery side"), "XT60 in the rear mount's holder"),
    (C("GPS/"), "GPS on its printed bracket"),
    (C("Receiver antenna"), "Receiver antenna"),
    (C("Pi 5 computer stack/AI HAT+ 2"), "Pi stack, in front of the battery", {"side": "l", "y": 125}),
]
A.callouts(im, proj, items, "Battery and power connector", W=W, H=H).save(OUT + "battery.png")
print("figures written")
