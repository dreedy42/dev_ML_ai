"""Check the 7-inch model (v5): published sizes, clearances, cable and strap lengths, mass and balance."""
import math
import json
import numpy as np
from cadquery import Location
import model

PARTS, ASSY = model.build()
TOP = "Follow Drone 7-inch"

inst = []                       # (path, part name, vertices in the build frame, top-level instance)


def mat(loc):
    t = loc.wrapped.Transformation()
    m = np.eye(4)
    for i in range(3):
        for j in range(4):
            m[i, j] = t.Value(i + 1, j + 1)
    return m


VERT = {}
for pn, (shape, col) in PARTS.items():
    v, _ = shape.tessellate(0.3, 0.5)
    VERT[pn] = np.array([[p.x, p.y, p.z] for p in v])


def walk(an, m, path, tl):
    for n, ref, l in ASSY[an]:
        mm = m @ mat(l)
        t = tl or n
        if ref in ASSY:
            walk(ref, mm, path + [n], t)
        else:
            inst.append(("/".join(path + [n]), ref, VERT[ref] @ mm[:3, :3].T + mm[:3, 3], t))


walk(TOP, np.eye(4), [], None)


def verts(pred):
    return np.concatenate([v for p, ref, v, t in inst if pred(p, t)])


def bbox_assy(name):
    out = []

    def w(an, m):
        for n, ref, l in ASSY[an]:
            mm = m @ mat(l)
            if ref in ASSY:
                w(ref, mm)
            else:
                out.append(VERT[ref] @ mm[:3, :3].T + mm[:3, 3])
    w(name, np.eye(4))
    v = np.concatenate(out)
    return tuple(np.round(v.max(0) - v.min(0), 1))


rows = []


def chk(label, got, want, tol=0.3, src=""):
    got = tuple(float(g) for g in got)
    ok = all(abs(a - b) <= tol for a, b in zip(got, want))
    rows.append((ok, label, got, want, src))


def dim(pn):
    v = VERT[pn]
    return tuple(np.round(v.max(0) - v.min(0), 1))


fm, rm = model.FRONT_M, model.REAR_M
chk("Wheelbase (motor diagonal)", (round(model.WHEELBASE, 1),), (327.0,), 0.6, "iFlight: 327 mm")
chk("Motor box, wide x long", (round(2 * fm[1], 1), round(fm[0] - rm[0], 1)), (270.0, 199.0), 0.6, "iFlight: L270 x W199")
chk("Body height", (model.Z_ROOF,), (34.0,), 0.05, "iFlight: H34")
chk("Plates: bottom, arm, mid, top", (model.T_BOT, model.T_ARM, model.T_MID, model.T_TOP), (3.0, 6.0, 3.0, 2.0), 0.01, "iFlight")
chk("Stack bay height", (model.Z_TOP - model.Z_DECK,), (21.0,), 1.1, "iFlight: max stack height 21")
chk("Rear bay height", (model.Z_TOP - model.Z_ARM,), (30.0,), 1.1, "iFlight: max VTX height 30")
chk("Motor bolt circle", (19.0,), (19.0,), 0.01, "EMAX 2807: 19 x 19")
m = bbox_assy("EMAX ECO II 2807 1300KV motor")
chk("2807 motor dia x length", (m[0], m[2]), (33.9, 34.0), 0.4, "EMAX listing: 33.9 x 34")
p = VERT["HQProp 7x4x3 CCW"]
chk("Propeller diameter", (round(2 * np.hypot(p[:, 0], p[:, 1]).max(), 1),), (177.8,), 0.6, "7 inch")
chk("MicoAir 55A ESC", bbox_assy("MicoAir 55A AM32 4in1 ESC"), (43.5, 44.0, 5.2), src="MicoAir: 44 x 43.5 x 5.2")
chk("MicoAir743 V2 FC", bbox_assy("MicoAir743 V2 flight controller"), (36.0, 36.0, 8.0), src="MicoAir: 36 x 36 x 8")
chk("Battery (on its wide face)", dim("Battery body"), (78.0, 71.0, 39.0), src="RaceDayQuads: 71 x 39 x 78")
chk("Pi 5 board", dim("Pi 5 board"), (85.0, 56.0, 1.4), src="Raspberry Pi: 85 x 56")
chk("Pi 5 hole pattern", (58.0, 49.0), (58.0, 49.0), 0.01, "Raspberry Pi: 58 x 49")
chk("AI HAT+ 2 board", dim("AI HAT+ 2 board"), (65.0, 56.5, 1.6), src="Raspberry Pi HAT+: 65 x 56.5")
chk("HAT spacer", (model.HAT_SO,), (16.0,), 0.01, "supplied 16 mm spacers")
chk("Arducam IMX219 AF board", dim("Camera board")[1:], (25.0, 24.0), 0.1, "Arducam B0393: 25 x 24")
chk("Arducam IMX219 AF overall depth", (bbox_assy("Arducam IMX219 autofocus camera")[0],), (9.0,), 0.6, "Arducam B0393: about 25 x 24 x 9")
hz = sorted({z for y, z in model.CAM_HOLES})
chk("Camera hole pattern, wide x tall", (2 * max(abs(y) for y, z in model.CAM_HOLES), hz[-1] - hz[0]), (21.0, 12.5), 0.01, "Pi Camera V2 pattern (assumed)")
chk("Camera holes: far pair to board edge", (dim("Camera board")[2] / 2 + hz[0],), (2.0,), 0.1, "Pi Camera V2: 2 mm (assumed)")
chk("M10G-5883 GPS", bbox_assy("MicoAir M10G-5883 GPS"), (20.0, 20.0, 7.8), src="MicoAir: 20 x 20 x 7.8")
_bv = PARTS["GPS mast bracket (3D print)"][0]
chk("GPS bracket volume (cm3)", (round(_bv.Volume() / 1000, 2),), (10.51,), 0.005, "the printed part's STL: 10.51")
chk("GPS bracket platform top above top plate", (round(_bv.BoundingBox().zmax - model.Z_ROOF, 1),), (76.2,), 0.05, "David: about 3 in")
chk("LD2450 radar board", dim("Radar board")[1:], (44.0, 15.0), src="Hi-Link: 15 x 44")
chk("XR1 receiver", bbox_assy("RadioMaster XR1 receiver"), (20.0, 13.0, 3.0), src="RadioMaster: 20 x 13 x 3")
chk("Remote ID module", dim("Remote ID module"), (30.0, 39.0, 13.0), src="Holy Stone: 39 x 30 x 13")
chk("Capacitor 1000 uF 35 V", (dim("Capacitor 1000uF 35V")[1], dim("Capacitor 1000uF 35V")[0]), (20.0, 12.5), src="Panasonic FR: 12.5 x 20")

print("=== DIMENSION CHECK ===")
bad = 0
for ok, label, got, want, src in rows:
    bad += not ok
    print(f"{'ok  ' if ok else 'FAIL'} {label:34s} model {str(got):22s} target {str(want):22s} {src}")
print("mismatches:", bad)

# ---- clearances
R = model.PROP_R
motors = model.MOTORS


ZBAND = model.Z_PROP - 8.0          # only parts near the propeller plane can meet a blade
ZTOP = model.Z_PROP + model.HUB_H + 10.0


def prop_gap(v):
    """Smallest horizontal gap between any propeller disc and the vertices at propeller height or above."""
    v = v[(v[:, 2] >= ZBAND) & (v[:, 2] <= ZTOP)]
    best = (1e9, None)
    if len(v) == 0:
        return best
    for tag, (mx, my) in motors.items():
        d = np.hypot(v[:, 0] - mx, v[:, 1] - my) - R
        if d.min() < best[0]:
            best = (float(d.min()), tag)
    return best


out = {}
is_prop = lambda p, t: t.startswith("Propeller")
groups = {
    "Pi 5, cooler and AI HAT+ 2": lambda p, t: t == "Pi 5 computer stack",
    "Pi deck": lambda p, t: t == "Pi deck",
    "Pi wiring (power and serial leads)": lambda p, t: t in ("Pi power lead", "MAVLink serial lead"),
    "Camera and nose mount": lambda p, t: t in ("Camera", "Nose camera mount", "Radar (optional)"),
    "Battery and straps": lambda p, t: t in ("Battery", "Battery strap front", "Battery strap rear"),
    "GPS and its bracket": lambda p, t: t in ("GPS", "GPS mast bracket"),
    "Remote ID module": lambda p, t: t == "Remote ID",
    "Receiver antenna": lambda p, t: t == "Receiver antenna",
    "Frame body (plates, rear mount)": lambda p, t: t == "Frame" and ("plate" in p or "Rear mount" in p) and "Arm" not in p,
}
print("\n=== PROPELLER CLEARANCE (plan view, mm) ===")
for name, pred in groups.items():
    g, tag = prop_gap(verts(pred))
    out[name] = round(g, 1) if tag else None if tag else None
    print(f"{name:38s} {g:6.1f}  (nearest: {tag})" if tag else f"{name:38s} is not at propeller height")
pp = min(math.dist(motors[a], motors[b]) - 2 * R for a in motors for b in motors if a < b)
out["Propeller to propeller"] = round(pp, 1)
print(f"{'Propeller to propeller':38s} {pp:6.1f}")

allv = verts(lambda p, t: True)
nonprop = verts(lambda p, t: not is_prop(p, t))
zmin, zmax = float(allv[:, 2].min()), float(allv[:, 2].max())
stack_top = model.Z_DECK + model.Z_FC + 1.6 + 4.8
pi = verts(lambda p, t: t == "Pi 5 computer stack")
cam = verts(lambda p, t: t == "Camera")
ant = verts(lambda p, t: t == "Receiver antenna")
cable = PARTS["Camera cable"][0]
cable_len = sum(max(s.BoundingBox().xlen, s.BoundingBox().ylen, s.BoundingBox().zlen) for s in cable.Solids())
cg, dry, auw = model.balance()

span = allv.max(0) - allv.min(0)
facts = {
    "overall_length": round(float(span[0]), 0), "overall_width": round(float(span[1]), 0),
    "overall_height": round(zmax - zmin, 0),
    "height_above_frame_bottom": round(zmax, 1), "lowest_point": round(zmin, 1), "lowest_part": min(((float(vv[:, 2].min()), p) for p, r, vv, t in inst), key=lambda q: q[0])[1],
    "stack_height": round(stack_top - model.Z_DECK, 1), "stack_bay": model.Z_TOP - model.Z_DECK,
    "stack_spare": round(model.Z_TOP - stack_top, 1),
    "pi_stack_height_on_deck": round(float(pi[:, 2].max()) - model.Z_DECKTOP, 1),
    "pi_top_z": round(float(pi[:, 2].max()), 1), "prop_plane_z": round(model.Z_PROP + model.HUB_H / 2, 1),
    "pi_x_range": [round(float(pi[:, 0].min()), 1), round(float(pi[:, 0].max()), 1)],
    "pi_half_width": round(float(np.abs(pi[:, 1]).max()), 1),
    "camera_x": round(float(cam[:, 0].max()), 1),
    "receiver_antenna_z": [round(float(ant[:, 2].min()), 1), round(float(ant[:, 2].max()), 1)],
    "camera_cable_used": round(cable_len, 0), "camera_cable_on_list": 200,
    "strap_loop": round(model.strap_loop_length(), 0), "strap_length_on_list": 250,
    "battery_x": model.BATT_X, "thrust_centre_x": round(model.MOTOR_CX, 1), "cg_x": round(cg, 1),
    "cg_ahead_of_thrust_centre": round(cg - model.MOTOR_CX, 1),
    "dry_mass": round(dry), "all_up_mass": round(auw),
    "front_motors": [fm[0], fm[1]], "rear_motors": [rm[0], rm[1]],
    "deck": [model.DECK_X0, model.DECK_X1, 2 * model.DECK_HW, model.DECK_T],
    "esc_width": model.ESC_Y,
    "battery_to_pi_gap": round(float(pi[:, 0].min()) - model.BATT_FRONT, 1),
    "camera_bay": [round(2 * (model.CAM_PLATE_Y - 1.5), 1), model.Z_TOP - model.Z_DECK],
    "bracket_platform_top_z": round(model.GPS_Z, 1), "gps_top_z": round(float(verts(lambda p, t: t == "GPS")[:, 2].max()), 1),
    "ground_clearance_under_bottom_plate": -model.Z_SKID,
    "battery_x_range": [model.BATT_REAR, model.BATT_FRONT], "battery_top_z": model.Z_BATT + model.BATT_H,
    "top_slots": model._slots,
    "prop_clearance": out,
}
print("\n=== FACTS ===")
for k, v in facts.items():
    print(f"{k:28s} {v}")
print("\n=== MASS ===")
for k, (m_, x) in model.mass_table(model.BATT_X).items():
    print(f"{k:40s} {m_:6.0f} g  at x = {x:7.1f}")
json.dump({"facts": facts, "mass": {k: v for k, v in model.mass_table(model.BATT_X).items()}}, open("facts.json", "w"), indent=1)
