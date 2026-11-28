"""Read the two STEP files back and print their tree and overall size."""
import sys
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.IFSelect import IFSelect_RetDone


def nm(lab):
    a = TDataStd_Name()
    return a.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"


for fn in sys.argv[1:]:
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    app.InitDocument(doc)
    r = STEPCAFControl_Reader(); r.SetNameMode(True); r.SetColorMode(True)
    assert r.ReadFile(fn) == IFSelect_RetDone
    assert r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    free = TDF_LabelSequence(); st.GetFreeShapes(free)
    print(f"\n{fn}: {free.Length()} root")
    root = free.Value(1)
    print(" root:", nm(root))
    kids = TDF_LabelSequence(); st.GetComponents_s(root, kids)
    n_leaf = 0

    def count(lab):
        ref = TDF_Label()
        tgt = ref if st.GetReferredShape_s(lab, ref) else lab
        if st.IsAssembly_s(tgt):
            c = TDF_LabelSequence(); st.GetComponents_s(tgt, c)
            return sum(count(c.Value(i)) for i in range(1, c.Length() + 1))
        return 1

    for i in range(1, kids.Length() + 1):
        k = kids.Value(i)
        if i <= 8 or kids.Length() <= 8:
            print(f"   {nm(k):45s} {count(k):4d} placed parts")
    if kids.Length() > 8:
        print(f"   ... {kids.Length()} children in all, {sum(count(kids.Value(i)) for i in range(1, kids.Length()+1))} placed parts")
    b = Bnd_Box(); BRepBndLib.Add_s(st.GetShape_s(root), b)
    x0, y0, z0, x1, y1, z1 = b.Get()
    print(f" size X {x1-x0:.1f} (left-right)  Y {y1-y0:.1f} (up)  Z {z1-z0:.1f} (front-back) mm")
