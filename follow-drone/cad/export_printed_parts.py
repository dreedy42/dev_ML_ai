"""Separate STEP files for the printed parts, each placed where it sits on the drone.

Every file uses the same origin and SolidWorks axes as the full assembly, so a part dropped into
FollowDrone_7in_v6_grouped.step with its origin on the assembly origin lands on its screws.
That makes it easy to swap the nose shown in the model (option 4S) for another printed version.

Usage: python export_printed_parts.py [out folder, default step/printed_parts_v6]
"""
import json
import os
import sys
import numpy as np
from cadquery import Location, Vector
import cadkit
import model

OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join("step", "printed_parts_v6")
os.makedirs(OUT, exist_ok=True)

PARTS, ASSY = model.build()                 # also puts the printed-parts folders on the import path
import nose_opts                             # noqa: E402  (needs model's constants)
import deck_nose as DN                       # noqa: E402

# build axes (x forward, y left, z up) -> SolidWorks (X left, Y up, Z forward), the same turn as export_grouped.py
R = Location(Vector(0, 0, 0), Vector(1, 1, 1), -120)
assert np.allclose((cadkit.mat(R) @ np.array([0, 0, 1, 1.0]))[:3], [0, 1, 0])

on_drone = Location(Vector(model.PART_DX, 0, 0))      # the printed deck is drawn at design positions, then slid back
opts = {d.key: d for d in nose_opts.OPTIONS}
PARTS_OUT = [
    ("Pi deck nose option 4S - radar slides in, one M2 screw - on the model", opts["4S"].build(), on_drone),
    ("Pi deck nose option 4 - X deck with radar, zip tie", opts["4"].build(), on_drone),
    ("Pi deck nose option 9 - X deck camera centred no radar", opts["9"].build(), on_drone),
    ("Pi deck nose solid - first print", DN.build(), on_drone),
    ("GPS bracket C flush - printed", PARTS["GPS mast bracket (3D print)"][0], Location()),
]

info = {}
for name, shape, loc in PARTS_OUT:
    shape = shape.val() if hasattr(shape, "val") else shape
    assert shape.isValid(), name
    P = {name: (shape, model.PRINT)}
    A = {name + " (assembly)": [(name, name, loc)]}
    fn = os.path.join(OUT, name + ".step")
    cadkit.write_step(P, A, name + " (assembly)", fn, rotate=R)
    root, kids, size = cadkit.read_step(fn)
    assert sum(n for _, n in kids) == 1
    b = shape.moved(loc).BoundingBox()
    info[name] = {"file": os.path.basename(fn), "volume_cm3": round(shape.Volume() / 1000, 2),
                  "size_mm_xyz_build_axes": [round(b.xlen, 1), round(b.ylen, 1), round(b.zlen, 1)],
                  "read_back_size_mm_solidworks_axes": [round(s, 1) for s in size]}
    print(f"{name}: {info[name]['volume_cm3']} cm3, {info[name]['size_mm_xyz_build_axes']} mm")
json.dump(info, open(os.path.join(OUT, "printed_parts.json"), "w"), indent=1)
print(len(info), "files in", OUT)
