"""Mass and centre of gravity of rev 7, kept hardware (drawings.kept_items) plus the new parts."""
import kit, assemble as A, nose, base
from drawings import *
LIN = {"12 AWG": 26.0, "18 AWG": 11.0, "20 AWG": 7.0, "28 AWG": 1.6}      # g per metre and conductor, silicone wire (typical, estimate)


def groups():
    """dict of parts-list items: kept hardware, printed parts that stay, front end, wires, boards, screws (screws have no mass of their own: 6 g guessed in all)."""
    its = kept_items(kit.load(skip=())); base.build(); front = []; stay = []
    for n, s, _, mat in A.new_parts():
        (front if n.startswith("Front body") else stay).append(item(n, s, mat=("TPU 95A" if "TPU" in mat else "ASA") + ", printed", rho=1.21 if "TPU" in mat else 1.07))
    for n, g, loc, a in [("Camera", 3.0, nose.camera_loc(), "Arducam IMX219 camera"), ("Radar", 5.0, nose.radar_loc(), "HLK-LD2450 radar (optional)")]:
        sh = [base.PARTS[pn][0].moved(loc * l) for _, pn, l in base.ASSY[a]] if a in base.ASSY else [base.PARTS[a][0].moved(loc)]
        front.append(item(n, sh, mat=a.split(" (")[0], mass=g, est=True))
    wires = []
    for w in A.wires():
        sh = [A.one(s) for s, _ in w["pieces"]]; g = LIN.get(w["gauge"], 0) * w["conductors"] * w["length_mm"] / 1000 + (0.6 if w["gauge"] == "28 AWG" else 0)
        g = {"Capacitor 470 uF": 6.0, "Converter output (USB-C)": 6.0, "Camera ribbon": 1.0, "Receiver antenna": 1.5}.get(w["name"], g)
        wires.append(item("Wire " + w["name"], sh, mass=g))
    L = A.loose(); boards = [item("5 V converter BEC12S-PRO", [s for n, s, c in L if n.startswith("Matek")], mat="Matek", mass=9.0, est=True),
                             item("Receiver XR1", [s for n, s, c in L if n.startswith("Receiver") or "XR1" in n], mat="RadioMaster", mass=2.0, est=True)]
    return dict(kept=its, stay=stay, front=front, wires=wires, boards=boards)


if __name__ == "__main__":
    G = groups(); al = [i for v in G.values() for i in v]
    for nm, L in [*G.items(), ("whole", al), ("whole without front end", [i for k, v in G.items() if k != "front" for i in v])]:
        m, c = centroid(L); print("%-24s %.1f g, CG x %.1f y %.1f z %.1f" % (nm, m, *c))
    print("motor centre x", (59.615 - 139.84) / 2, "y 0")
