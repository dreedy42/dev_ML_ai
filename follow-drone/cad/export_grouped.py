"""SolidWorks exports with hideable groups (revision 6): the full drone in five sub-assemblies, and the frame on its own.

The model itself (model.py) is unchanged; only the assembly tree written to STEP is regrouped.
"""
import os
import sys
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
FLAT = ASSY["Follow Drone 7-inch"]
# build frame (x fwd, y left, z up) -> SolidWorks frame (X left, Y up, Z fwd)
R = Location(Vector(0, 0, 0), Vector(1, 1, 1), -120)

G_FRAME = "1 Frame (iFlight Chimera7 ECO)"
G_MOTOR = "2 Motors and propellers"
G_ELEC = "3 Electronics and sensors"
G_BATT = "4 Battery and straps"
G_PRINT = "5 Printed parts (Pi deck with nose, GPS bracket)"


def group_of(inst):
    if inst == "Frame":
        return G_FRAME
    if inst.startswith(("Motor ", "Propeller ", "Motor wires ", "Motor screw ")):
        return G_MOTOR
    if inst.startswith(("Battery", "Strap buckle")):
        return G_BATT
    if inst.startswith(("Pi deck", "Deck spacers", "Deck screw", "Nose camera mount", "GPS mast bracket", "Radar bolt")):
        return G_PRINT
    if inst.startswith(("Stack", "Capacitor", "XT60 lead", "Remote ID", "Pi standoffs", "Pi 5 computer stack", "Camera",
                        "Radar", "GPS", "Receiver", "BEC", "Pi power lead", "MAVLink serial lead")):
        return G_ELEC
    raise SystemExit(f"no group for {inst!r}")


groups = {g: [] for g in (G_FRAME, G_MOTOR, G_ELEC, G_BATT, G_PRINT)}
for inst, ref, loc in FLAT:
    groups[group_of(inst)].append((inst, ref, loc))
for g, kids in groups.items():
    ASSY[g] = kids
    print(f"{g}: {len(kids)} items")
assert sum(len(k) for k in groups.values()) == len(FLAT)

TOP_GROUPED = "Follow Drone 7-inch (grouped)"
ASSY[TOP_GROUPED] = [(g, g, R) for g in groups]
TOP_FRAME = "iFlight Chimera7 ECO frame only"
ASSY[TOP_FRAME] = [(n, ref, R * loc) for n, ref, loc in ASSY["iFlight Chimera7 ECO frame"]]


def write_step(top, filename):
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

    assy_label(top)
    st.UpdateAssemblies()
    Interface_Static.SetCVal_s("write.step.schema", "AP214IS")
    Interface_Static.SetIVal_s("write.step.assembly", 1)
    Interface_Static.SetCVal_s("write.step.product.name", top)
    w = STEPCAFControl_Writer()
    w.SetColorMode(True)
    w.SetNameMode(True)
    assert w.Transfer(doc, STEPControl_AsIs)
    assert w.Write(filename) == IFSelect_RetDone
    print(f"{filename}: parts {len(part_lab)}, assemblies {len(assy_lab)}")


os.makedirs("step", exist_ok=True)
write_step(TOP_GROUPED, "step/FollowDrone_7in_v6_grouped.step")
write_step(TOP_FRAME, "step/Chimera7_ECO_frame_only_v6.step")
