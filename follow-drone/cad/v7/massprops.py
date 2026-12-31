"""Mass and centre of gravity of rev 7, kept hardware (drawings.kept_items) plus the new parts."""
import kit, assemble as A, nose, base
from drawings import *
if __name__ == "__main__":
    its = kept_items(kit.load(skip=()))
    M0, c0 = centroid(its); print("kept hardware with E1: %.0f g, CG x %.1f y %.1f z %.1f" % (M0, *c0))
    base.build(); front = []; stay = []
    for n, s, _, mat in A.new_parts():
        (front if n.startswith(("Pi deck", "Camera key", "Radar lock", "Pi hat")) else stay).append(item(n, s, rho=1.21 if "TPU" in mat else 1.07))
    ex = [("Camera", 3.0, nose.camera_loc(), "Arducam IMX219 camera"), ("Radar", 5.0, nose.radar_loc(), "HLK-LD2450 radar (optional)")]
    for n, g, loc, a in ex:
        sh = [base.PARTS[pn][0].moved(loc * l) for _, pn, l in base.ASSY[a]] if a in base.ASSY else [base.PARTS[a][0].moved(loc)]
        front.append(item(n, sh, mass=g))
    LIN = {"12 AWG": 26.0, "18 AWG": 11.0, "20 AWG": 7.0, "28 AWG": 1.6}      # g per metre and conductor, silicone wire (typical, estimate)
    wires = []
    for w in A.wires():
        sh = [A.one(s) for s, _ in w["pieces"]]; g = LIN.get(w["gauge"], 0) * w["conductors"] * w["length_mm"] / 1000 + (0.6 if w["gauge"] == "28 AWG" else 0)
        g = {"Capacitor 470 uF": 6.0, "Converter output (USB-C)": 6.0, "Camera ribbon": 1.0, "Receiver antenna": 1.5}.get(w["name"], g)
        wires.append(item("Wire " + w["name"], sh, mass=g))
    boards = [item("Converter", [bay_s for n, bay_s, c in A.loose() if n.startswith("Matek")], mass=9.0), item("Receiver", [s for n, s, c in A.loose() if n.startswith("Receiver") or "XR1" in n], mass=2.0)]
    for nm, L in (("printed, stays", stay), ("front end, provisional", front), ("wires", wires), ("boards", boards)):
        m, c = centroid(L); print("%-24s %.1f g, CG x %.1f y %.1f z %.1f" % (nm, m, *c))
    m, c = centroid(its + stay + front + wires + boards); print("whole: %.0f g, CG x %.1f y %.1f z %.1f" % (m, *c))
    m, c = centroid(its + stay + wires + boards); print("whole without front end: %.0f g, CG x %.1f y %.1f z %.1f" % (m, *c))
    print("motor centre x", (59.615 - 139.84) / 2, "y 0")
