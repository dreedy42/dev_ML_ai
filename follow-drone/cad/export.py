"""Export the model: STEP assembly for SolidWorks + tessellated meshes."""
import pickle
import numpy as np
from cadquery import Location, Vector
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorSurf, XCAFDoc_ColorGen
from OCP.TDataStd import TDataStd_Name
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.Interface import Interface_Static
from OCP.IFSelect import IFSelect_RetDone

import model

PARTS, ASSY = model.build()
TOP = "Follow Drone 7-inch"

# build frame (x fwd, y left, z up) -> SolidWorks frame (X left, Y up, Z fwd)
R = Location(Vector(0, 0, 0), Vector(1, 1, 1), -120)


def mat(loc):
    t = loc.wrapped.Transformation()
    m = np.eye(4)
    for i in range(3):
        for j in range(4):
            m[i, j] = t.Value(i + 1, j + 1)
    return m


chk = mat(R) @ np.array([1, 0, 0, 1.0])
assert np.allclose(chk[:3], [0, 0, 1]), chk
chk = mat(R) @ np.array([0, 0, 1, 1.0])
assert np.allclose(chk[:3], [0, 1, 0]), chk

ASSY[TOP] = [(n, ref, R * loc) for n, ref, loc in ASSY[TOP]]

# ------------------------------------------------------------ STEP (XCAF)
app = XCAFApp_Application.GetApplication_s()
doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
app.InitDocument(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
part_lab, assy_lab = {}, {}


def name(label, text):
    TDataStd_Name.Set_s(label, TCollection_ExtendedString(text))


def part_label(pn):
    if pn not in part_lab:
        shape, (r, g, b) = PARTS[pn]
        lab = st.AddShape(shape.wrapped, False)
        name(lab, pn)
        col = Quantity_Color(r, g, b, Quantity_TOC_sRGB)
        ct.SetColor(lab, col, XCAFDoc_ColorSurf)
        ct.SetColor(lab, col, XCAFDoc_ColorGen)
        part_lab[pn] = lab
    return part_lab[pn]


def assy_label(an):
    if an not in assy_lab:
        lab = st.NewShape()
        name(lab, an)
        for inst, ref, loc in ASSY[an]:
            child = assy_label(ref) if ref in ASSY else part_label(ref)
            comp = st.AddComponent(lab, child, loc.wrapped)
            name(comp, inst)
        assy_lab[an] = lab
    return assy_lab[an]


assy_label(TOP)
st.UpdateAssemblies()
Interface_Static.SetCVal_s("write.step.schema", "AP214IS")
Interface_Static.SetIVal_s("write.step.assembly", 1)
Interface_Static.SetCVal_s("write.step.product.name", TOP)
w = STEPCAFControl_Writer()
w.SetColorMode(True)
w.SetNameMode(True)
assert w.Transfer(doc, STEPControl_AsIs)
status = w.Write("FollowDrone_7in.step")
assert status == IFSelect_RetDone, status
print("STEP written; parts:", len(part_lab), "assemblies:", len(assy_lab))

# ------------------------------------------------------------ meshes
meshes = {}
for pn, (shape, col) in PARTS.items():
    v, t = shape.tessellate(0.12, 0.35)
    meshes[pn] = (np.array([[p.x, p.y, p.z] for p in v], dtype=np.float32),
                  np.array(t, dtype=np.uint32), col)

instances = []          # (path, part, 4x4 world matrix, top-level instance name)


def walk(an, m, path, toplevel):
    for inst, ref, loc in ASSY[an]:
        mm = m @ mat(loc)
        tl = toplevel or inst
        if ref in ASSY:
            walk(ref, mm, path + [inst], tl)
        else:
            instances.append(("/".join(path + [inst]), ref, mm, tl))


walk(TOP, np.eye(4), [], None)
ntri = sum(len(meshes[p][1]) for _, p, _, _ in instances)
print("instances:", len(instances), "triangles:", ntri)
pickle.dump({"meshes": meshes, "instances": instances}, open("mesh.pkl", "wb"))
