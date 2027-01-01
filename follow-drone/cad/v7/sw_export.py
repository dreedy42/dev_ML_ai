"""Whole-drone STEP turned into SolidWorks axes (X left, Y up, Z forward), with the bolt-through rear bay.   python sw_export.py OUT.step"""
import os, sys
os.environ["V7_BAY_NUTS"] = "1"
import assemble as A, cadkit as C, numpy as np, json
from cadquery import Location, Vector
R = Location(Vector(0, 0, 0), Vector(1, 1, 1), -120)
assert np.allclose((C.mat(R) @ np.array([0, 0, 1, 1.0]))[:3], [0, 1, 0])
A.build()
print("parts, assemblies:", C.write_step(A.PARTS, A.ASSY, A.TOP, sys.argv[1], rotate=R))
root, kids, size = C.read_step(sys.argv[1])
n = len(C.placed(A.ASSY, A.TOP)); print(root, kids, "placed", n); assert sum(k for _, k in kids) == n
V = np.concatenate([v for _, v, _, _ in C.meshes(A.PARTS, A.ASSY, A.TOP, .5, .5)]); print("size forward, left, up:", np.ptp(V, axis=0).round(1))
