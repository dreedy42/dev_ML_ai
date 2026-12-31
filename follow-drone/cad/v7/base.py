"""Follow drone revision 7: what David owns and keeps (frame, motors, electronics), with the old printed parts and the old
wiring taken off. Everything new is added by nose.py, bay.py and harness.py; assemble.py puts the drone together.

Axes: x forward, y left, z up, mm; origin at the stack bay centre on the underside of the bottom plate.
Corrections to revision 6, from David's photos of 20 to 30 December and MicoAir's pinout drawing:
  * flight controller: USB-C on the RIGHT edge near the rear, on the underside; GPS, UART1 and SBUS sockets on the REAR edge;
    UART5, UART4 and LED on the left; the ESC socket at the front, with the 8-wire cable looping down to the ESC's front edge
  * camera: a tall M12-style lens with a cap instead of the small autofocus block (sizes read off photos: ESTIMATES)
  * capacitor: 470 uF, lying behind the ESC between the two battery wires
"""
import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
PP = os.path.join(CAD, "..", "printed-parts")
sys.path[:0] = [CAD, HERE, os.path.join(PP, "gps-bracket"), os.path.join(PP, "pi-deck-and-nose")]
import cadquery as cq
from cadquery import Vector, Location
import model as M
from model import L, box, cyl, tube, run, part, PARTS, ASSY, STACK_X, Z_DECK
import gps_twin as GT

PRINT = (0.95, 0.42, 0.08)
E1 = GT.VARIANTS["E1"]
E1_GEO = GT.Geo(E1)
GPS_POS = E1_GEO.GPS                       # x, y, z of the GPS module's seat
LENS_D, LENS_LEN = 14.5, 22.0              # cap diameter, and depth in front of the board: ESTIMATES from photos

# flight controller sockets, in drone axes: name -> (x, y, z of the socket mouth, outward direction)
_zt = Z_DECK + M.Z_FC + 1.6                # top face of the FC board
_zb = Z_DECK + M.Z_FC                      # its underside
FC_PORTS = {
    "ESC": (STACK_X + 18.2, -5.8, _zt + 2.0, (1, 0)),
    "GPS": (STACK_X - 18.2, 7.5, _zt + 2.0, (-1, 0)),
    "UART1": (STACK_X - 18.2, -1.7, _zt + 2.0, (-1, 0)),
    "SBUS": (STACK_X - 18.2, -9.0, _zt + 2.0, (-1, 0)),
    "UART4": (STACK_X + 1.5, 18.2, _zt + 2.0, (0, 1)),
    "UART5": (STACK_X + 8.6, 18.2, _zt + 2.0, (0, 1)),
    "USB-C": (STACK_X - 7.8, -18.4, _zb - 1.6, (0, -1)),
}
ESC_CONN = (STACK_X + 22.0, 0.0, Z_DECK + M.Z_ESC + 1.6 + 2.0)      # ESC's own 8-pin socket, front edge
ESC_POWER = {"+": (STACK_X - 21.0, 5.0, Z_DECK + M.Z_ESC + 1.6), "-": (STACK_X - 21.0, -5.0, Z_DECK + M.Z_ESC + 1.6)}


def _fix_fc():
    sx = STACK_X                           # parts are in the stack's own frame, x from the stack centre, z from the deck
    zt = M.Z_FC + 1.6
    c = lambda x, y, lx, ly: box(x, y, zt + 2.0, lx, ly, 4.0)
    conns = [c(15.9, -5.8, 4.4, 11.0), c(15.9, 6.0, 4.4, 11.0), c(-15.9, 7.5, 4.4, 8.6), c(-15.9, -1.7, 4.4, 6.2), c(-15.9, -9.0, 4.4, 6.2),
             c(8.6, 15.9, 6.2, 4.4), c(1.5, 15.9, 6.2, 4.4), c(-5.6, 15.9, 6.2, 4.4), c(8.6, -15.9, 6.2, 4.4), c(1.5, -15.9, 6.2, 4.4)]
    part("FC connectors", M.CREAM, *conns)
    part("FC USB-C port", M.STEEL, box(-7.8, -14.7, M.Z_FC - 1.6, 9.0, 7.4, 3.2))
    part("ESC signal socket", M.CREAM, box(20.0, 0, M.Z_ESC + 1.6 + 2.0, 4.4, 11.0, 4.0))
    ASSY["MicoAir 55A AM32 4in1 ESC"].append(("ESC signal socket", "ESC signal socket", L()))
    part("ESC solder pads", M.GOLD, *[box(x, sy * 20.3, M.Z_ESC + 1.75, 3.0, 2.6, 0.3) for sy in (1, -1) for x in (-14, -10, -6, 6, 10, 14)],
         *[box(-20.6, sy * 5.0, M.Z_ESC + 1.75, 3.6, 4.4, 0.3) for sy in (1, -1)])


def _fix_camera():
    b, uz = M.CAM_BOARD[0], M.CAM_LENS_Z
    X = lambda n0, n1, r: cq.Workplane("YZ").workplane(offset=n0).center(0, uz).circle(r).extrude(n1 - n0)
    part("Camera lens holder", M.BLACK, box(b + 3.5, 0, uz, 7.0, 14.0, 14.0).edges("|X").chamfer(1.5))
    part("Camera lens barrel", M.DARK_STEEL, X(b + 7.0, b + 14.0, 6.6))
    part("Camera lens front", M.BLACK, X(b + 14.0, b + LENS_LEN, LENS_D / 2).cut(X(b + LENS_LEN - 1.5, b + LENS_LEN + 1, 5.2)))
    part("Camera glass", M.GLASS, X(b + LENS_LEN - 2.0, b + LENS_LEN - 1.5, 5.2))
    PARTS["Camera board"] = (PARTS["Camera board"][0], M.PCB_GREEN)
    ASSY["Arducam IMX219 camera"] = [(n, n, L()) for n in ("Camera board", "Camera lens holder", "Camera lens barrel", "Camera lens front",
                                                          "Camera glass", "Camera ribbon connector")]


def _fix_cooler():
    """Active Cooler as in David's photo of 30 December: fins at the microSD half, a square blower beside them, clear of the camera sockets. ESTIMATE."""
    zt = M.PI_T
    fins = box(27.0, 33.0, zt + 2.0, 46.0, 30.0, 2.0)
    for i in range(6):
        for k in range(8):
            fins = fins.union(box(6.0 + i * 3.4, 20.0 + k * 3.8, zt + 7.0, 1.5, 2.2, 8.2))
    part("Active Cooler heatsink", M.ALU, fins)
    house = box(40.5, 36.0, zt + 7.75, 27.0, 26.5, 9.5).cut(cyl(40.0, 36.0, zt + 5.0, 9.6, 10))
    part("Active Cooler blower housing", M.ALU, house)
    rot = cyl(40.0, 36.0, zt + 5.2, 4.6, 6.4)
    for k in range(18):
        rot = rot.union(box(7.0, 0, zt + 8.0, 4.8, 0.7, 5.4).rotate((0, 0, 0), (0, 0, 1), 20 * k).translate((40.0, 36.0, 0)))
    part("Active Cooler fan", M.BLACK, rot)
    ASSY["Raspberry Pi Active Cooler"].append(("Active Cooler blower housing", "Active Cooler blower housing", L()))


DROP = ("Motor wires", "Pi deck with", "Camera", "Radar", "GPS", "Receiver", "BEC", "Pi power", "MAVLink", "Capacitor", "XT60 lead", "Deck screw")
TOP = "Follow Drone rev 7"
KEEP_FRAME = "iFlight Chimera7 ECO frame"


def _fix_header():
    """David's photos of 31 December: no stacking header. The Pi's own pins stand bare under the AI HAT, the HAT's 2x20 socket sits empty on top of
    it, and two spring pins hold its heatsink. Socket height and the spring pins' place and height are read off the photos: ESTIMATES (+/-1.5 mm)."""
    zt = M.PI_T; zh = M.PI_T + M.HAT_SO + M.HAT_T
    part("Pi 5 GPIO header pins", M.GOLD, *[box(8.37 + 2.54 * i, 52.5 + s * 1.27, zt + 2.5 + 3.0, 0.64, 0.64, 6.0) for i in range(20) for s in (1, -1)])
    part("AI HAT+ 2 empty socket", M.BLACK, box(32.5, 52.5, zh + 1.85, 51.0, 5.0, 3.7))
    pin = lambda x, y: M.cyl(x, y, zh, 2.0, 12.0).union(M.cyl(x, y, zh + 12.0, 2.8, 1.5))
    part("AI HAT+ 2 heatsink spring pins", M.BLACK, pin(60.0, 44.0), pin(6.5, 9.0))
    a = ASSY["Raspberry Pi AI HAT+ 2"]
    a[:] = [q for q in a if q[1] not in ("GPIO stacking header 16mm", "GPIO pins above the HAT")] + [(n, n, L()) for n in ("AI HAT+ 2 empty socket", "AI HAT+ 2 heatsink spring pins")]
    ASSY["Raspberry Pi 5"].append(("Pi 5 GPIO header pins",) * 2 + (L(),))
    for n in ("GPIO stacking header 16mm", "GPIO pins above the HAT"): PARTS.pop(n)


def build():
    """PARTS, ASSY with TOP = the owned hardware that does not move. Returns (PARTS, ASSY, list of top-level instances)."""
    PARTS.clear(); ASSY.clear()
    M.build()
    _fix_fc(); _fix_camera(); _fix_cooler(); _fix_header()
    top = [k for k in ASSY["Follow Drone 7-inch"] if not k[0].startswith(DROP)]
    # the two rear top screws now sit on E1's 3 mm feet with a washer
    fr = []
    for n, ref, loc in ASSY[KEEP_FRAME]:
        if n.startswith("Rear post screw") and n.endswith("top"):
            s = 1 if " L " in n else -1
            loc = L(M.POSTS["Rear post"][0], s * M.POSTS["Rear post"][1], M.Z_ROOF + GT.FOOT_T + 0.5)
        fr.append((n, ref, loc))
    ASSY[KEEP_FRAME] = fr
    part("GPS holder E1 (3D print)", PRINT, GT.build(E1))
    top.append(("GPS holder E1", "GPS holder E1 (3D print)", L()))
    top.append(("GPS", "MicoAir M10G-5883 GPS", L(*GPS_POS)))
    for n in ("Motor wires FL", "Motor wires FR", "Motor wires RL", "Motor wires RR", "Pi deck with camera and radar nose (3D print)", "GPS mast bracket (3D print)",
              "GPS lead (6 wires)", "Pi power cable (USB-C)", "MAVLink serial lead (TX, RX, ground)", "Camera cable"):
        PARTS.pop(n, None)
    del ASSY["Follow Drone 7-inch"]
    ASSY[TOP] = top
    return PARTS, ASSY, top




if __name__ == "__main__":
    import cadkit as C
    build()
    P = C.placed(ASSY, TOP)
    print(len(P), "placed;", sorted({t for _, t, _, _ in P if not t.startswith(("Motor", "Prop"))}))
    im, _ = C.render(C.meshes(PARTS, ASSY, TOP), (1.0, 0.8, 0.7), W=1400, H=900); im.save("/home/user/w/base.png")
