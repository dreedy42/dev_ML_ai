"""Follow drone revision 7: every wire (route, length, pins) and the small clips that hold them.

  wires(...)  routes as solids with lengths    pins()  the pin table    parts(), hardware()  printed clips and their screws
  p1_paths(twisted), pigtail_paths(twisted)    centre lines of the battery wires, also used by magnetics.py
The end points that nose.py and bay.py own are arguments of wires(), with defaults from the wire lanes in BRIEF.md.
Axes: x forward, y left, z up, mm.   python harness.py [wires|clips|view]
"""
import math, sys
import numpy as np
import base
from base import M, FC_PORTS, ESC_CONN, E1_GEO, GPS_POS, PRINT, box
import gps_twin as GT
import cadquery as cq
from cadquery import Vector, Location

BLACK, RED, WHITE, YELLOW, GREEN, BLUE = (.05, .05, .05), (.80, .08, .08), (.93, .93, .93), (.95, .78, .10), (.10, .60, .35), (.15, .35, .75)
SLEEVE, SILVER, XT_YEL, CAP_G, LILAC = (.13, .13, .15), (.75, .75, .78), (.96, .78, .08), (.03, .30, .28), (.58, .60, .82)
AWG = {12: 3.9, 18: 2.2, 20: 1.8, 22: 1.7, 28: 1.0}            # outside diameter of silicone wire, mm (typical: ESTIMATES)

# David's photo of the bare ESC (red wire, "+" print) puts the + tab on the drone's LEFT. base.ESC_POWER has it on the right.
POWER_SIDE = {"+": 1, "-": -1}
CAP_AX = (-47.0, -27.0, 19.3)                                  # capacitor: rear and front end (x), axis height; 10 mm across
TWIST_PITCH = 45.0                                             # wanted length of one full turn of the battery pair
R_TW = AWG[12] / 2 + 0.1                                       # each wire's distance from the pair's centre line

# end points: the numbers nose.py and bay.py give today; wires() takes their functions' results instead
BEC_PADS = {"IN": (-68.2, -10.2, 22.5), "GIN": (-68.2, -10.2, 18.5), "GOUT": (-68.2, -10.2, 13.5), "OUT": (-68.2, -10.2, 9.5)}  # board on edge, pads face forward
BEC_NAMES = {"BAT+": "IN", "BAT-": "GIN", "GND out": "GOUT", "5V out": "OUT"}                                                 # bay.bec_pads() names
RX_PADS = {"GND": (-77.2, 10.6, 8.4), "5V": (-77.2, 10.6, 10.6), "RX": (-77.2, 10.6, 12.8), "TX": (-77.2, 10.6, 15.0)}
RX_ANT = (-92.0, 13.4, 14.0)                                   # its antenna socket, near the back end, coax leaving upwards: ESTIMATE
RADAR_PLUG = (106.15, 14.55, 27.6)
RADAR_TIE = (90.9, 29.7, 54.0)                                 # nose.TIE: slots on the deck top, and the direction the lead runs there
CAM_Y, PI_CAM = -22.45, (M.pw_real(51.2, 12.0)[0], -15.5, 56.6)
RIBBON = [(102.9, CAM_Y, 11.1), (101.9, CAM_Y, 7.2), (97.4, CAM_Y, 6.6), (96.4, CAM_Y, 11.0), (101.6, CAM_Y, 30.0), (102.0, CAM_Y, 41.0), (102.0, CAM_Y, 66.0),
          (92.0, CAM_Y, 66.0), (70.0, -15.5, 66.0), (PI_CAM[0], -15.5, 66.0), PI_CAM]
ZH, HOUSE_H = M.Z_HAT + M.HAT_T, 14.0                          # top of the AI HAT; height of a Dupont housing (typical: ESTIMATE)
HDR_Y = M.pw_real(0, 52.5)[1]


def hdr(pin):
    """x, y of a pin of the Pi header (pin 1 at the microSD end, even pins in the outer row)."""
    return M.pw_real(8.37 + 2.54 * ((pin - 1) // 2), 52.5 + (1.27 if pin % 2 == 0 else -1.27))


# ------------------------------------------------------------------ geometry helpers
V = lambda p: Vector(*[float(a) for a in p])
N = lambda a: np.asarray(a, float)
unit = lambda a: N(a) / np.linalg.norm(a)


def fillet_path(pts, R):
    """Polyline with every corner rounded to radius R. Returns ([(start, mid or None, end)], length); raises if R does not fit."""
    P = [N(p) for p in pts]
    P = [P[0]] + [b for a, b in zip(P, P[1:]) if np.linalg.norm(b - a) > 1e-6]
    T = [0.0] * len(P); geo = {}
    for i in range(1, len(P) - 1):
        a, b = unit(P[i] - P[i - 1]), unit(P[i + 1] - P[i])
        th = math.acos(max(-1, min(1, float(a @ b))))
        if th > 1e-3:
            T[i] = R * math.tan(th / 2); geo[i] = (a, b, th)
    segs, cur, L = [], P[0], 0.0
    for i in range(1, len(P)):
        d = np.linalg.norm(P[i] - P[i - 1])
        if T[i - 1] + T[i] > d + 1e-6:
            raise ValueError(f"bend {R} does not fit at corner {i} {P[i].round(1)}: needs {T[i - 1] + T[i]:.1f} of {d:.1f} mm")
        if i in geo:
            a, b, th = geo[i]
            s, e = P[i] - a * T[i], P[i] + b * T[i]
            mid = P[i] + unit(b - a) * (R / math.cos(th / 2) - R)
        else:
            s, e, mid, th = P[i], P[i], None, 0
        if np.linalg.norm(s - cur) > 1e-4:
            segs.append((cur, None, s)); L += np.linalg.norm(s - cur)
        if mid is not None:
            segs.append((s, mid, e)); L += R * th
        cur = e
    return segs, L


def sample(segs, n=7):
    out = [segs[0][0]]
    for s, m, e in segs:
        if m is None:
            out.append(e)
        else:
            ed = cq.Edge.makeThreePointArc(V(s), V(m), V(e)); out += [N(ed.positionAt(t).toTuple()) for t in np.linspace(0, 1, n)[1:]]
    return np.array(out)


def sweep(wire, r):
    p, t = wire.startPoint(), wire.tangentAt(0)
    s = cq.Workplane(cq.Plane(p, normal=t)).circle(r).sweep(cq.Workplane().add(wire), transition="round").val().Solids()[0]
    s.centre_line, s.radius = wire, r                          # kept for the clearance check
    return s


def pipe(pts, d, R):
    segs, L = fillet_path(pts, R)
    es = [cq.Edge.makeLine(V(s), V(e)) if m is None else cq.Edge.makeThreePointArc(V(s), V(m), V(e)) for s, m, e in segs]
    return sweep(cq.Wire.assembleEdges(es), d / 2), L


def spline(pts, d):
    e = cq.Edge.makeSplineApprox([V(p) for p in pts], tol=0.03, maxDeg=3)
    return sweep(cq.Wire.assembleEdges([e]), d / 2), e.Length()


def comp(sh):
    return cq.Compound.makeCompound([s for x in sh for s in (x.val() if isinstance(x, cq.Workplane) else x).Solids()])


def flat_ribbon(pts, w, R, t=0.3):
    """Ribbon whose width runs along y. pts: x, y, z of its middle; w: width at each point."""
    segs, L = fillet_path(pts, R); q = sample(segs, 6)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    ps = [s[np.argmin(np.linalg.norm(q - N(p), axis=1))] for p in pts]
    W = np.interp(s, ps, w); up, dn = [], []
    for i in range(len(q)):
        a = q[min(i + 1, len(q) - 1)] - q[max(i - 1, 0)]
        n = unit((-a[2], 0, a[0])) * t / 2
        up.append(q[i] + n); dn.append(q[i] - n)
    J = (0, 1, 0); f = []; k = len(q)
    c = [[V(P[i] + N(J) * sy * W[i] / 2) for i in range(k)] for P in (up, dn) for sy in (1, -1)]     # up+, up-, dn+, dn-
    face = lambda *v: cq.Face.makeFromWires(cq.Wire.makePolygon(list(v), close=True))
    for i in range(k - 1):
        for a, b in ((c[0], c[1]), (c[3], c[2]), (c[2], c[0]), (c[1], c[3])):
            f += [face(a[i], b[i], b[i + 1]), face(a[i], b[i + 1], a[i + 1])]
    for i in (0, k - 1):
        f += [face(c[0][i], c[1][i], c[3][i]), face(c[0][i], c[3][i], c[2][i])]
    return cq.Solid.makeSolid(cq.Shell.makeShell(f)).fix(), L


# ------------------------------------------------------------------ P1: battery wires
XN = N((M.XT_N[0], 0, M.XT_N[1])); XC = N((M.XT_C[0], 0, M.XT_C[1]))
CUPS = XC - XN * 14.0                                          # solder cups of the frame's XT60


def p1_paths(twisted=True):
    """{'+': points, '-': points} from the ESC tabs to the frame's XT60."""
    head = [(-15.4, 5.0, 19.85), (-18.5, 5.4, 19.75), (-24.0, 6.4, 18.3), (-28.8, 6.2, 15.8), (-33.0, 5.45, 14.3), (-37.5, 5.25, 14.0), (-42.5, 5.25, 14.0)]
    foot = CUPS - XN * 5.0
    line = [(-46.5, 0, 14.0), (-53.5, 0, 15.2), (-67.0, 0, 10.4), (-112.5, 0, 10.4), tuple(foot), tuple(CUPS)]   # rests on bay.py's saddles (z 10.4)
    turns = float(round(95.0 / TWIST_PITCH)) if twisted else 0           # a whole number of turns keeps + on its side
    a, b = _pair_pts(fillet_sample(line, 17.0), 5.25, 3.6, turns, 24.0)
    out = {}
    for k, sy, tail in (("+", 1, a[::2]), ("-", -1, b[::2])):
        out[k] = np.vstack([[(x, sy * y, z) for x, y, z in head], tail])
    return out


def pigtail_paths(twisted=True):
    """The battery's own lead, kept low: down the pack's back, flat over the top plate, up behind the plug. Pack end y +/-8 is an estimate."""
    plug = XC + XN * 17.0
    # one bend of radius 12 leads from the plug's direction back towards the pack, then down to z 56
    c = plug + 12.0 * N((XN[2], 0, -XN[0])); a0 = math.atan2(plug[2] - c[2], plug[0] - c[0])
    arc = [c + 12.0 * N((math.cos(a), 0, math.sin(a))) for a in np.linspace(a0, a0 - math.radians(172), 14)]
    d = unit(arc[-1] - arc[-2]); low = arc[-1] + d * (arc[-1][2] - 56.0) / -d[2]
    L1 = [N(p) for p in fillet_sample([(-81.5, 0, 66.0), (-99.0, 0, 56.0), tuple(low), tuple(arc[-1])], 12.0)][:-1] + arc[::-1]
    a, b = _pair_pts(np.array(L1), 8.0, 3.6, 3.0 if twisted else 0, 14.0)
    return {"+": a[::2], "-": b[::2]}


def fillet_sample(pts, R):
    return sample(fillet_path(pts, R)[0], 16)


def _pair_pts(e, r0, r1, turns, ramp):
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(e, axis=0), axis=1))]; keep = np.r_[True, np.diff(s) > 1e-6]; e, s = e[keep], s[keep]
    q = np.linspace(0, s[-1], int(s[-1] / 1.5)); c = np.stack([np.interp(q, s, e[:, k]) for k in range(3)], 1)
    t = np.gradient(c, q, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]; n = np.cross(t, (0, 1, 0)); L = q[-1]
    f = lambda u: 3 * u * u - 2 * u ** 3; mid = R_TW if turns else min(r0, r1)
    r = mid + (r0 - mid) * (1 - f(np.clip(q / ramp, 0, 1))) + (r1 - mid) * f(np.clip((q - (L - ramp)) / ramp, 0, 1))
    w = f(np.clip(q / ramp, 0, 1)) * f(np.clip((L - q) / ramp, 0, 1)); w = np.cumsum(w); ph = 2 * math.pi * turns * (w - w[0]) / (w[-1] - w[0])
    o = (np.cos(ph) * r)[:, None] * N((0, 1, 0)) + (np.sin(ph) * r)[:, None] * n
    return c + o, c - o


def min_radius(p, where=False):
    """Smallest bend radius of the spline through the points."""
    e = cq.Edge.makeSpline([V(q) for q in p]); L = e.Length(); n = int(L / .5)
    q = N([e.positionAt(i / n).toTuple() for i in range(n + 1)]); t = N([e.tangentAt(i / n).toTuple() for i in range(n + 1)])
    r = np.linalg.norm(np.diff(q, axis=0), axis=1) / np.maximum(np.arccos(np.clip((t[1:] * t[:-1]).sum(1), -1, 1)), 1e-6)
    i = int(np.argmin(r)); return (round(float(r[i]), 1), q[i].round(1)) if where else float(r[i])


# ------------------------------------------------------------------ E1's left leg: its own axes
class Leg:
    """Straight part of E1's left leg between z 53 and 76. at(z): point on its middle line; a, u, v: along it, forwards, outwards."""
    lean = math.tan(math.radians(E1_GEO.lean)); dx = E1_GEO.p["depth"] / math.cos(math.radians(E1_GEO.lean))
    z0, z1 = GT.Z0 + 7.0, E1_GEO.ZP - 15.0
    yo = lambda s, z: s.p_out - (s.p_out - 12.0) * (z - s.z0) / (s.z1 - s.z0)
    yi = lambda s, z: 15.8 - (15.8 - (6.6 - E1_GEO.p["leg"])) * (z - s.z0) / (s.z1 - 3.0 - s.z0)
    p_out = E1_GEO.p["out"]

    def __init__(s):
        s.a = unit(s.pt(75, .5, .5) - s.pt(55, .5, .5)); s.v = unit(N((0, 1, 0)) - s.a * s.a[1]); s.u = np.cross(s.v, s.a)

    def pt(s, z, f, o):
        """f: 0 back face, 1 front face; o: 0 inner side, 1 outer side."""
        return N((E1_GEO.back(z) + s.dx * f, s.yi(z) + (s.yo(z) - s.yi(z)) * o, z))

    def at(s, z):
        return s.pt(z, .5, .5)

    def plane(s, z, along=0.0):
        return cq.Plane(V(s.at(z) + s.a * along), xDir=V(s.u), normal=V(s.a))

    def section(s, z):
        """The leg's outline at height z in the plane square to it: [(u, v)]."""
        out = []
        for f, o in ((0, 0), (1, 0), (1, 1), (0, 1)):
            p, q = s.pt(55, f, o), s.pt(75, f, o); d = q - p; c = s.at(z)
            w = p + d * ((c - p) @ s.a) / (d @ s.a) - c
            out.append((float(w @ s.u), float(w @ s.v)))
        return out

    def to(s, z, u, v, along=0.0):
        return s.at(z) + s.u * u + s.v * v + s.a * along


LEG = Leg()
SEC = LEG.section(64.0)
U_F, U_B = max(p[0] for p in SEC), min(p[0] for p in SEC)
ANT_D, ANT_L, GPS_D = 3.0, 64.0, 3.0                          # receiver antenna rod (diameter: ESTIMATE); GPS lead bundle
U_ANT, U_GPS = U_B - 1.7 - ANT_D / 2, U_F + GPS_D / 2 + 0.1
MAST_CLIP_Z = (56.5, 70.7)                                     # two equal clips; the antenna's hub sits between them
HUB_Z = 63.6
ARM_CLIPS = {"F": (26.0, 60.0), "R": (30.0, 90.0)}            # distance from the arm's ear bolt, mm
W_PITCH = 2.5                                                  # motor leads side by side


def arm_frame(tag):
    sy = 1 if tag[1] == "L" else -1
    e = N((M.EAR_BOLTS[tag[0]][0], sy * M.EAR_BOLTS[tag[0]][1], 0)); m = N((*M.MOTORS[tag], 0))
    u = unit(m - e); n = N((-u[1], u[0], 0)) * sy              # n: mirrored with the arm
    return e, u, n, float(np.linalg.norm(m - e)), sy


# ------------------------------------------------------------------ all wires
TIE = "2.5 mm nylon tie"
HELD = {"Battery wire": f"solder at the tabs, {TIE} round pair and capacitor between the neck posts, rear bay tub, XT60 screws", "Capacitor": f"{TIE} round it and the battery wires",
        "Motor leads": "two arm clips, each with its tie", "ESC to FC": "its two plugs", "GPS lead": f"{TIE} at the left neck post, rear bay tub, two mast clips",
        "Receiver lead": "plug, rear bay tub", "Receiver antenna": "hub between the two mast clips, rod in their back grooves", "Converter input": "in the capacitor's tie, rear bay tub",
        "Converter output": f"rear bay tub, {TIE} at the right neck post, {TIE} through a front slot of the top plate, USB-C plug",
        "FC to Pi": f"{TIE} round the top bar of the left side cover, {TIE} round the left rear Pi standoff, zip tie to the sill of the hat window", "Radar lead": f"nose, {TIE} round the left front HAT spacer, zip tie to the sill of the hat window", "Camera": "its two latches, nose"}


def wires(camera_loc=None, radar_plug=RADAR_PLUG, ribbon_points=None, bec_pads=None, rx_pads=RX_PADS, rx_ant=RX_ANT, right_angle=True):
    """bec_pads: dict IN, GIN, GOUT, OUT (pads face forward). rx_pads: dict GND, 5V, RX, TX. ribbon_points: the whole centre
    line, camera to Pi (nose.ribbon_points() as it is). Vectors, tuples and nose/bay return values are all accepted. camera_loc: not needed."""
    tup = lambda p: tuple(p.toTuple()) if hasattr(p, "toTuple") else tuple(p)
    bp = {**BEC_PADS, **{BEC_NAMES.get(k, k): tup(v) for k, v in (bec_pads or {}).items()}}; rx = {k: N(tup(v)) for k, v in (rx_pads or RX_PADS).items()}; W = []
    rdir = unit(tup(radar_plug[1])) if len(radar_plug) == 2 else N((-.966, 0, .259)); radar_plug = tup(radar_plug[0]) if len(radar_plug) == 2 else tup(radar_plug)
    if ribbon_points and len(ribbon_points) == 2:
        ribbon_points = ribbon_points[0]

    def add(name, pieces, gauge, n, from_, to, pins, path, slack, lane, notes, rgb=None):
        sh = comp([s for s, _ in pieces])
        W.append(dict(name=name, shape=sh, rgb=rgb or pieces[0][1], pieces=[(s if hasattr(s, 'centre_line') else comp([s]), c) for s, c in pieces], gauge=gauge, conductors=n, from_=from_, to=to, pins=pins,
                      length_mm=round(path, 1), cut_mm=int(5 * math.ceil((path + slack) / 5 - 1e-9)), lane=lane, notes=notes, held_by=next(v for k, v in HELD.items() if name.startswith(k))))

    # P1 battery pair
    p = p1_paths(True)
    for k, c in (("+", RED), ("-", BLACK)):
        s, L = spline(p[k], AWG[12])
        add(f"Battery wire {k}", [(s, c)], "12 AWG", 1, f"ESC tab {k}", "XT60 (frame side)", f"XT60 {k}", L, 12, "P1",
            f"twisted with the other one, about {TWIST_PITCH:.0f} mm a turn, from behind the capacitor to the XT60")
    cx0, cx1, cz = CAP_AX
    cap = cq.Workplane("YZ").workplane(offset=cx0).center(0, cz).circle(5.0).extrude(cx1 - cx0).edges().chamfer(0.6)
    legs, Lc = [], 0
    for sy in (1, -1):
        g, Lc = pipe([(cx1 - .5, sy * 2.2, cz), (cx1 + 2.6, sy * 2.2, cz), (-17.8, sy * 3.0, 18.25), (-15.6, sy * 3.0, 18.25)], 0.7, 1.5); legs.append((g, SILVER))
    add("Capacitor 470 uF", [(cap, CAP_G)] + legs, "own legs", 2, "ESC tabs", "capacitor", "stripe = - (right)", Lc, 5, "P1", "lies in the groove on top of the two battery wires; legs sleeved, tie round all three")

    # P2 motor leads: three side by side on each arm
    for tag in ("FL", "FR", "RL", "RR"):
        e, u, n, D, sy = arm_frame(tag); F = tag[0] == "F"; sh = []; Ls = []
        away = N((-.668, .744 * sy, 0)) if F else N((.322, .947 * sy, 0))
        nn = away if F else -away; dist = 7.0
        for k in (-1, 0, 1):                                   # k = +1 is the rearmost lead
            px = (18.0, 14.6, 11.2)[k + 1] if F else M.STACK_X - 10.0 - 4.0 * k; off = k * W_PITCH
            z = M.Z_MID + AWG[18] / 2 + .02
            q = [e + u * (D - 12.3) + n * off + N((0, 0, z)), e + u * 17.0 + n * off + N((0, 0, z)), e + away * dist + nn * off + N((0, 0, 15.0 if F else 15.2)),
                 N((px + .8 * (F and k == 1), sy * 28.5, 17.2)), N((px + .7 * (F and k == 1), sy * 22.6, 19.05)), N((px, sy * 20.0, 19.05))]
            s, L = pipe(q, AWG[18], 6.6); sh.append((s, BLACK)); Ls.append(L)
        add(f"Motor leads {tag}", sh, "18 AWG", 3, f"motor {tag}", f"ESC side pads {tag}", "any order (swap two to reverse)", max(Ls), 10, "P2",
            "flat, side by side, in two arm clips; length = longest of the three (the motor's own leads, shorten them to this)")

    # ESC to FC, 8 wires
    x, y0, z, _ = FC_PORTS["ESC"]; ex, ey, ez = ESC_CONN; sh = []; Ls = []
    names = ["Curr", "RX7", "M4", "M3", "M2", "M1", "VBAT", "GND"]
    for i in range(8):
        a, b = y0 + 3.5 - i, ey + 3.5 - i
        s, L = pipe([(x + 2.6, a, z), (x + 13.5, a, z), (x + 13.5, b, ez), (ex + 3.2, b, ez)], 0.9, 3.2); Ls.append(L)
        sh.append((s, {6: RED, 7: BLACK}.get(i, LILAC)))
    sh += [(box(x + 1.45, y0, z, 2.8, 9.6, 3.0), WHITE), (box(ex + 1.9, ey, ez, 2.8, 9.6, 3.0), WHITE)]
    add("ESC to FC lead", sh, "28 AWG", 8, "ESC 8-pin", "FC 'ESC' 8-pin", "Curr RX7 M4 M3 M2 M1 VBAT GND", max(Ls), 5, "stack", "MicoAir's own lead, straight down in front of the stack", rgb=LILAC)

    # S2 GPS
    gx, gy, gz, _ = FC_PORTS["GPS"]; lead = lambda zz: LEG.to(zz, U_GPS, 0.0)
    g0, g1 = lead(53.0), lead(78.0)
    trunk = [(gx - 4.5, gy, gz), (-24.0, 6.9, gz), (-31.0, 5.3, 26.9), (-44.0, 5.3, 26.9), (-59.0, 12.0, 26.4), (-72.0, 12.0, 26.4), (-88.0, 6.3, 26.9), (-103.8, 6.3, 26.9), (-103.8, 6.3, 42.3), (-111.8, 17.2, 47.3), tuple(g0), tuple(g1), (-118.0, 9.4, 91.5)]
    s, L0 = pipe(trunk, GPS_D, 9.0); sh = [(s, SLEEVE)]; col = [BLACK, RED, YELLOW, GREEN, WHITE, BLUE]; Ls = []
    d = unit(N(trunk[-1]) - N(trunk[-2]))
    for i in range(6):
        a = i * math.pi / 3; o = N((math.cos(a) * .85, math.sin(a) * .85, 0)); yy = 6.0 - i
        st = N(trunk[-1]) + o - d * 1.0
        q = [st, st + d * 1.5, (-115.6, yy, 98.95), (-122.3, yy, 98.95)]
        s, L = pipe(q, 0.9, 2.8); sh.append((s, col[i])); Ls.append(L)
        s, L = pipe([(gx - 1.5, gy + 2.5 - i, gz), (gx - 2.9, gy + 2.5 - i, gz), (gx - 6.0, gy + (2.5 - i) * .3, gz - .5)], 0.9, 1.2); sh.append((s, col[i]))
    sh.append((box(gx - 1.25, gy, gz, 2.4, 7.4, 3.0), WHITE))
    add("GPS lead", sh, "28 AWG", 6, "FC 'GPS'", "M10G-5883", "GND 5V TX3 RX3 SCL SDA", L0 + 4 + max(Ls), 15, "S2", "3 mm sleeve; front fork of the bay tub, up through the rear left strap slot of the top plate, up the front of E1's left leg in two mast clips; the last 15 mm fan out", rgb=SLEEVE)

    # S3 receiver
    sx_, sy_, sz_, _ = FC_PORTS["SBUS"]; r = sum(rx.values()) / 4; sh = []
    trunk = [(sx_ - 4.5, sy_, sz_), (-22.5, sy_, sz_), (-33.0, -4.2, 26.6), (-49.0, -2.0, 26.6), (-60.5, 4.8, 20.5), (-68.0, 5.4, 16.0), (r[0] + 5.0, r[1] - 1.2, r[2] + .5)]
    s, L0 = pipe(trunk, 2.4, 7.2); sh.append((s, SLEEVE)); col = [BLACK, RED, YELLOW, GREEN]
    for i in range(4):
        o = 1.5 - i
        sh.append((pipe([(sx_ - 1.5, sy_ + o, sz_), (sx_ - 2.9, sy_ + o, sz_), (sx_ - 6.0, sy_ + o * .4, sz_)], 0.9, 1.2)[0], col[i]))
        e = N(trunk[-1]); q = rx[("GND", "5V", "RX", "TX")[i]]; dd = unit(e - N(trunk[-2]))
        sh.append((pipe([tuple(e - dd + N((0, 0, -o * .3))), tuple(e + dd + N((0, 0, -o * .3))), tuple(q + N((3.0, .4, 0))), tuple(q + N((0, .4, 0)))], 0.9, 1.2)[0], col[i]))
    sh.append((box(sx_ - 1.25, sy_, sz_, 2.4, 5.4, 3.0), WHITE))
    add("Receiver lead", sh, "28 AWG", 4, "FC 'SBUS/CRSF'", "RadioMaster XR1", "GND 5V TX6 RX6", L0 + 8, 10, "S3", "crosses over the capacitor under the top plate", rgb=SLEEVE)
    A = N(rx_ant); hub = LEG.to(HUB_Z, U_ANT, 0.0)
    rod = cq.Solid.makeCylinder(ANT_D / 2, ANT_L, V(hub - LEG.a * ANT_L / 2), V(LEG.a))
    hb = cq.Workplane(cq.Plane(V(hub - LEG.a * 3.4), xDir=V(LEG.u), normal=V(LEG.a))).center(-.9, 0).rect(5.0, 6.0).extrude(6.8)
    coax = [tuple(A), (A[0], A[1], A[2] + 7.0), (-94.3, 6.4, 22.0), (-99.0, 3.4, 23.5), (-99.4, 3.4, 39.0), tuple(LEG.to(51.0, 0.0, -6.6)), tuple(LEG.to(58.5, -4.0, -7.0)), tuple(LEG.to(62.8, U_ANT - .5, -6.8)), tuple(LEG.to(HUB_Z, U_ANT - 1.0, -2.6))]
    s, L = pipe(coax, 1.2, 3.6)
    add("Receiver antenna", [(s, BLACK), (rod, BLACK), (hb, BLACK)], "coax 1.2", 1, "XR1 antenna socket", "T antenna", "u.FL", L, 0, "S3", "through the same strap slot as the GPS lead; T stands along the back of E1's left leg, hub held between the two mast clips; coax is the antenna's own (about 100 mm), do not shorten")

    # converter input: two wires from the ESC tabs
    for k, nm, c in (("+", "IN", RED), ("-", "GIN", BLACK)):
        t = N(bp[nm]) - (0, AWG[20] / 2, 0); sy = POWER_SIDE[k]
        q = [(-14.6, sy * 8.5, 18.9), (-18.8, sy * 9.3, 20.4), (-25.0, sy * 7.9, 22.9), (-34.0, sy * 6.55, 22.0), (-47.5, sy * 6.5, 22.2 if sy > 0 else 21.4)]
        q += [(-55.5, -5.0, 22.4), tuple(t + N((4.0, 0, 0))), tuple(t)] if sy > 0 else [(-55.5, -7.4, 19.4), tuple(t + N((4.0, 0, 0))), tuple(t)]
        s, L = pipe(q, AWG[20], 5.4)
        add(f"Converter input {k}", [(s, c)], "20 AWG", 1, f"ESC tab {k}", f"BEC12S-PRO {'IN' if k == '+' else 'G'}", k, L, 10, "P1", "soldered onto the same ESC tab as the battery wire; twist the two behind the capacitor")

    # P3 converter output to the Pi's USB-C
    cx, cy = M.pw_real(11.2, -1.1); cz = M.Z_PI + M.PI_T + 1.6; sh = []; Ls = []
    st = N((-58.4, -13.6, 23.2))
    for nm, c, o in (("OUT", RED, .8), ("GOUT", BLACK, -.8)):
        t = N(bp[nm]) - (0, .75, 0); s, L = pipe([tuple(t), tuple(t + N((3.0, 0, 0))), (st[0] - 4.2 + o, -13.4, t[2] + 3.0), (st[0] - 1.0 + o, -14.0, 20.0), (st[0] + o, st[1] - 3.0, st[2] + .2)], 1.5, 2.6); sh.append((s, c)); Ls.append(L)
    if right_angle:
        tail = [(cx, -21.8, 27.4), (cx, -37.0, 43.0), (cx, -37.0, cz - 4.0)]
        plug = box(cx, -36.6, cz, 11.0, 12.0, 8.0).edges("|X").chamfer(1.8)
    else:
        tail = [(cx, -26.4, 27.6), (cx, -62.5, 27.6), (cx, -62.5, cz), (cx, cy - 19.0, cz)]
        plug = box(cx, cy - 11.0, cz, 10.6, 18.0, 6.0)
    s, L = pipe([tuple(st), (-51.0, -17.4, 16.6), (-36.0, -17.6, 16.6), (-22.0, -22.0, 27.4)] + tail, 4.0, 9.0)
    sh = [(s, WHITE), (plug, WHITE), (box(cx, cy - 1.0, cz, 8.3, 3.0, 2.5), SILVER)] + sh
    add("Converter output (USB-C)", sh, "4 mm cable", 2, "BEC12S-PRO OUT, G", "Pi 5 USB-C", "OUT to VBUS, G to GND", L + max(Ls), 15, "P3",
        "right-angle USB-C plug, cable leaving downwards" if right_angle else "straight plug: the cable loop enters the propeller disc")

    # S1 FC UART1 to the Pi header
    ux, uy, uz, _ = FC_PORTS["UART1"]; ztop = ZH + HOUSE_H; col = {6: BLACK, 8: GREEN, 10: YELLOW}
    trunk = [(ux - 3.8, uy, uz), (-24.6, uy, 27.6), (-24.6, 5.2, 29.7), (-24.2, 14.0, 28.8), (-16.0, 19.9, 22.9), (12.5, 19.9, 22.8), (18.6, 22.6, 23.6), (20.3, 31.9, 32.0), (20.3, 31.9, 66.0)]
    s, L0 = pipe(trunk, 2.0, 6.0); sh = [(s, SLEEVE)]; Ls = []
    for i, pn in enumerate((6, 8, 10)):
        w, L = low_tail(pn, (20.3 - (1 - i) * .6, 31.9, 65.0), col[pn], 31.9); sh.append(w); Ls.append(L)
    for i in range(4):
        o = 1.5 - i
        if i != 1:
            sh.append((pipe([(ux - 1.5, uy + o, uz), (ux - 2.9, uy + o, uz), (ux - 5.6, uy + o * .4, uz + .2)], 0.9, 1.2)[0], [BLACK, RED, YELLOW, GREEN][i]))
    sh += [(box(ux - 1.25, uy, uz, 2.4, 5.4, 3.0), WHITE), (low_socket(), BLACK)]
    add("FC to Pi serial link", sh, "28 AWG", 3, "FC 'UART1'", "Pi header 6, 8, 10", "GND-6, RX1-8, TX1-10; the FC's 5V pin is EMPTY", L0 + max(Ls), 15, "S1", "soldered to one low 2x20 socket shared with the radar's four wires", rgb=SLEEVE)

    # radar
    R0 = N(radar_plug); col = {4: RED, 20: BLACK, 21: YELLOW, 24: GREEN}
    trunk = [tuple(R0), tuple(R0 + rdir * 5.0), (98.5, 24.5, 30.0), (98.5, 26.0, 46.0), (88.0, 31.4, 57.0), (76.0, 31.8, 62.5), (47.0, 31.8, 63.0), (42.0, 31.8, 66.0)]
    s, L0 = pipe(trunk, 2.4, 5.0); sh = [(s, SLEEVE), (box(R0[0] + 1.6, R0[1], R0[2] - .4, 3.4, 7.5, 4.0), WHITE)]; Ls = {}
    e = N(trunk[-1])
    for i, pn in enumerate((4, 20, 21, 24)):
        w, L = low_tail(pn, e + N((.4, .35 * (1 if i % 2 else -1), -.3)), col[pn], 33.2 if pn == 4 else 32.0, 69.0 if pn == 4 else None); sh.append(w); Ls[pn] = L
    add("Radar lead", sh, "28 AWG", 4, "LD2450 (JST ZH 1.5, 4-pin)", "Pi header 4, 20, 21, 24", "5V-4, GND-20, TX-21, RX-24", L0 + Ls[4], 15, "S1", f"length is the 5 V wire's; the other three are {Ls[4] - Ls[20]:.0f} mm shorter. Colours: suggestion. Cut the cable's Dupont ends off and solder the wires to the low 2x20 socket", rgb=SLEEVE)

    # S4 camera ribbon
    rp = list(ribbon_points) if ribbon_points else RIBBON
    pts = [tup(p) for p in rp]
    w = [16.0 if p[0] > 94 or p[2] < 60 and p[0] > 80 else max(11.6, 11.6 + 4.4 * (p[0] - 74.0) / 20.0) for p in pts]
    s, L = flat_ribbon(pts, w, 2.0 if len(pts) < 14 else .5)
    add("Camera ribbon", [(s, WHITE)], "0.3 x 16 flat", 22, "Arducam IMX219 (15-way)", "Pi 5 CAM/DISP (22-way)", "standard-to-mini camera cable", L, 20, "S4",
        "flat, between the Ethernet jack and the HAT; 16 mm wide, 11.6 at the Pi (estimate). Buy the next standard length: 200 mm" + (" or 300 mm" if L + 20 > 200 else ""))
    return W


def _housing(c0, n):
    """Dupont housing, 2 x n, over header columns c0.. (column 0 = pins 1 and 2)."""
    x0 = hdr(1)[0] + 2.54 * c0 - 1.27
    return box(x0 + 1.27 * n, HDR_Y, ZH + .05 + HOUSE_H / 2, 2.54 * n - .1, 5.0, HOUSE_H - .1).edges("|Z").chamfer(0.4)


def battery_pigtail():
    """The battery's own lead on its planned low, twisted path: [(name, shape, rgb)]. Draw it INSTEAD of base's 'Battery lead +/-'."""
    p = pigtail_paths(True)
    return [("Battery lead +", spline(p["+"], AWG[12])[0], RED), ("Battery lead -", spline(p["-"], AWG[12])[0], BLACK)]


# ------------------------------------------------------------------ low plug on the Pi header (front body A3 is low over the pins)
SOCK_H, Z_TAIL = 5.0, ZH + .05 + 5.0 + .85                      # 2x20 short female header, body 5 mm tall (Adafruit 2243 and equals); wires soldered flat on its trimmed tails


def low_socket():
    """One 2x20 socket over all forty pins, so it can only sit in one place."""
    x0, x1 = hdr(1)[0] - 1.27, hdr(39)[0] + 1.27
    return box((x0 + x1) / 2, HDR_Y, ZH + .05 + SOCK_H / 2, x1 - x0, 5.0, SOCK_H)


def low_tail(pn, start, col, lane_y=32.0, z_run=None):
    """One wire from a trunk's end to a pin's tail: along lane_y beside the header, then flat across to the tail."""
    px, py = hdr(pn); q = [tuple(start)]
    if z_run: q += [(px + (1.5 if start[0] > px else -1.5), lane_y, z_run)]
    q += [(px, lane_y - .2, Z_TAIL - 2.6), (px, lane_y - 1.6, Z_TAIL), (px, py - .4, Z_TAIL)]
    s, L = pipe(q, 0.95, 1.4); return (s, col), L


# ------------------------------------------------------------------ pin table
DTOVERLAY, RADAR_DEV, RADAR_BAUD = "dtoverlay=uart3-pi5", "/dev/ttyAMA3", 256000
# Raspberry Pi overlay README: uart3-pi5 = GPIO 8-9; rp1.dtsi: GPIO8 = TX, GPIO9 = RX; bcm2712-rpi-5-b.dts: alias serial3 = uart3, hence ttyAMA3
# (read from the kernel sources, not tried on the Pi: check with  ls -l /dev/ttyAMA*). SPI0 uses the same pins: leave dtparam=spi off.


def pins():
    T = []
    def t(wire, rows):
        for a, b, sig, col, note in rows:
            T.append(dict(wire=wire, from_=a, to=b, signal=sig, colour=col, note=note))
    t("Battery", [("XT60 +", "ESC tab + (left)", "VBAT 6S", "red", "polarity as printed on the ESC"), ("XT60 -", "ESC tab - (right)", "GND", "black", ""),
                  ("capacitor long leg", "ESC tab +", "VBAT", "-", "470 uF, 35 V or more"), ("capacitor stripe", "ESC tab -", "GND", "-", "")])
    t("Motors", [(f"motor {m} leads", f"ESC pads {m}", "3 phases", "black", "any order; direction set in the ESC") for m in ("FL", "FR", "RL", "RR")])
    t("ESC to FC", [(f"ESC 8-pin: {n}", f"FC ESC pin {i + 1}: {n}", s, c, "MicoAir's lead: keep it as supplied" if not i else "") for i, (n, s, c) in enumerate(
        [("GND", "GND", "not seen"), ("VBAT", "battery voltage, feeds the FC", "red (one red wire in the photo)"), ("M1", "motor 1", "lilac"), ("M2", "motor 2", "lilac"),
         ("M3", "motor 3", "lilac"), ("M4", "motor 4", "lilac"), ("Tlm", "ESC telemetry to RX7", "lilac"), ("Curr", "current sensor", "lilac")])])
    t("GPS", [("FC GPS GND", "M10G GND", "GND", "black", "SERIAL3 + I2C1. Colours are typical, check against the plug"), ("FC GPS 5V", "M10G 5V", "5 V", "red", ""), ("FC GPS TX3", "M10G RX", "serial", "yellow", ""),
              ("FC GPS RX3", "M10G TX", "serial", "green", ""), ("FC GPS SCL", "M10G SCL", "I2C clock (compass)", "not seen", ""), ("FC GPS SDA", "M10G SDA", "I2C data (compass)", "not seen", "")])
    t("Receiver", [("FC SBUS/CRSF GND", "XR1 G", "GND", "black", "SERIAL6, protocol 23"), ("FC SBUS/CRSF 5V", "XR1 5V", "5 V", "red", ""), ("FC SBUS/CRSF TX6", "XR1 RX", "CRSF", "yellow", ""), ("FC SBUS/CRSF RX6", "XR1 TX", "CRSF", "green", "")])
    t("Pi serial link", [("FC UART1 GND", "Pi pin 6 (GND)", "GND", "black", "SERIAL1, MAVLink 2, 921600"), ("FC UART1 5V", "NOT CONNECTED", "5 V", "cut off or pulled out", "never connect the FC's 5 V to the Pi"),
                         ("FC UART1 TX1", "Pi pin 10 (GPIO15, RXD0)", "serial", "yellow", ""), ("FC UART1 RX1", "Pi pin 8 (GPIO14, TXD0)", "serial", "green", "")])
    t("Radar", [("LD2450 5V", "Pi pin 4 (5V)", "5 V, 120 mA average", "red", "supply of 200 mA or more asked for"), ("LD2450 GND", "Pi pin 20 (GND)", "GND", "black", ""),
                ("LD2450 TX", "Pi pin 21 (GPIO9, RXD3)", "3.3 V serial", "yellow", f"{DTOVERLAY}, {RADAR_DEV}, {RADAR_BAUD} baud"), ("LD2450 RX", "Pi pin 24 (GPIO8, TXD3)", "3.3 V serial", "green", "")])
    t("Converter", [("ESC tab +", "BEC12S-PRO IN", "VBAT", "red", ""), ("ESC tab -", "BEC12S-PRO G (next to IN)", "GND", "black", ""), ("BEC12S-PRO OUT", "Pi USB-C VBUS", "5 V", "red inside the white cable", "measure 5.0 to 5.2 V before plugging in"),
                    ("BEC12S-PRO G (next to OUT)", "Pi USB-C GND", "GND", "black inside the white cable", "")])
    t("Camera", [("IMX219 15-way", "Pi CAM/DISP 22-way", "CSI-2", "white flat cable", "")])
    return T


# ------------------------------------------------------------------ printed clips
TIE_W = 3.2


def _poly(plane, pts, h):
    return cq.Workplane(plane).polyline(pts).close().extrude(h)


def _groove(plane, pts, h, depth):
    """A zip-tie groove round a prism's outline, at mid length; its upper flank slopes back at 45 degrees so it prints."""
    z0 = (h - TIE_W - depth) / 2; at = lambda z: cq.Plane(plane.origin + plane.zDir * z, xDir=plane.xDir, normal=plane.zDir)
    core = lambda z, d: cq.Workplane(at(z)).polyline(pts).close().offset2D(-d, "intersection")
    flank = cq.Workplane().add(cq.Solid.makeLoft([core(z0 + TIE_W, depth).val(), core(z0 + TIE_W + depth, .001).val()], True))
    ring = cq.Workplane(at(z0)).rect(80, 80).extrude(TIE_W).cut(core(z0, depth).extrude(TIE_W))
    return ring.union(cq.Workplane(at(z0 + TIE_W)).rect(80, 80).extrude(depth - .001).cut(flank))


AC_L, AC_W, AC_WALL = 8.0, 15.8, 1.8                           # arm clip: length along the arm, inside width (arm 15.1 to 15.5 wide), side wall


def arm_clip(z0=0.0):
    """Drawn flat: x across the arm, y up from the arm's underside, extruded along z (the arm's direction), as it prints."""
    pl = cq.Plane.XY(); w, o = AC_W / 2, AC_W / 2 + AC_WALL; T = M.T_ARM
    out = [(-o, -.3), (-o + 1.5, -1.8), (o - 1.5, -1.8), (o, -.3), (o, T + .6), (5.0, T + 5.0), (-5.0, T + 5.0), (-o, T + .6)]
    b = _poly(pl, out, AC_L)
    room = [(-w, -.05), (w, -.05), (w, T), (3.95, T), (3.95, T + 1.5), (3.2, T + 2.25), (-3.2, T + 2.25), (-3.95, T + 1.5), (-3.95, T), (-w, T)]
    mouth = [(-w + 1.5, 0), (w - 1.5, 0), (w - .1, -1.9), (-w + .1, -1.9)]
    b = b.cut(_groove(pl, out, AC_L, 1.0))
    b = b.cut(_poly(pl, room, AC_L)).cut(_poly(pl, mouth, AC_L))
    # the end away from the bed leans 21 degrees above the arm, like E1
    k = math.tan(math.radians(21)); wedge = cq.Workplane("YZ").polyline([(T + .6, AC_L), (T + 9, AC_L - 8.4 * k), (T + 9, AC_L + 1), (T + .6, AC_L + 1)]).close().extrude(40).translate((-20, 0, 0))
    return b.cut(wedge).val()


def arm_clip_loc(tag, s):
    e, u, n, D, sy = arm_frame(tag)
    o = e + u * (s - AC_L / 2) + n * (.2 if tag[0] == "F" else .06) + N((0, 0, M.Z_ARM))       # the traced arm sits 0.2 to 0.4 mm off its axis
    return cq.Plane(V(o), xDir=V(np.cross((0, 0, 1), u)), normal=V(u)).location


MC_H = 8.0


def _mast_profile():
    leg = [(u * 1.0, v) for u, v in SEC]
    v1 = max(p[1] for p in SEC) + 1.9; f = U_F + GPS_D + .7; nose = U_ANT - ANT_D / 2 - 2.1
    out = [(f, -3.0), (f, 3.0), (f - 2.4, v1), (U_B - .8, v1), (U_ANT - 1.2, 3.5), (nose, 2.3), (nose, -2.3), (U_ANT - 1.2, -3.5), (U_B - .8, -v1), (f - 2.4, -v1)]
    return out, leg, f, nose


def mast_clip():
    """Square section collar for E1's left leg: x forwards, y outwards, z along the leg (as it prints)."""
    pl = cq.Plane.XY(); out, leg, f, nose = _mast_profile()
    b = _poly(pl, out, MC_H).cut(_groove(pl, out, MC_H, 0.9))
    b = b.cut(cq.Workplane(pl).polyline(leg).close().offset2D(.12, "intersection").extrude(MC_H))
    r = GPS_D / 2
    b = b.cut(_poly(pl, [(U_F - .5, -r - .05), (U_GPS + .5, -r - .05), (f - .9, -1.05), (f + .1, -1.9), (f + .1, 1.9), (f - .9, 1.05), (U_GPS + .5, r + .05), (U_F - .5, r + .05)], MC_H))
    b = b.cut(cq.Workplane(pl).center(U_ANT, 0).circle(ANT_D / 2 + .02).extrude(MC_H))
    b = b.cut(_poly(pl, [(U_ANT, -1.05), (U_ANT, 1.05), (nose + .7, 1.05), (nose - .1, 1.9), (nose - .1, -1.9), (nose + .7, -1.05)], MC_H))
    return b.val()


LOCK = dict(y0=19.6, t=2.1, x1=hdr(23)[0] + 1.27 + .6, over=1.9, z_web=ZH + 6.0)


def header_lock():
    """Sits under the HAT's rear left screw, reaches along the inner side of the housings and holds them down by their empty inner row."""
    sx, sy = M.pw_real(*M.PI_HOLES[2]); y0, yi = LOCK["y0"], LOCK["y0"] + LOCK["t"]; zt = ZH + HOUSE_H; z1 = zt + LOCK["over"]; x1 = LOCK["x1"]
    xf = hdr(1)[0] - 1.27 - .5                                  # the foot ends in front of the first housing
    slab = lambda pts, a, b: cq.Workplane("XZ", origin=(0, b, 0)).polyline(pts).close().extrude(b - a)
    x0 = sx - 3.5
    web = slab([(x0, ZH), (xf, ZH), (xf + 7.5, LOCK["z_web"] + 1.5), (xf + 14.0, LOCK["z_web"] + 1.5), (x1 - 3.0, zt - 3.4), (x1, zt - .6), (x1, z1), (x0 + 5.6, z1), (x0, ZH + 6.0)], y0, yi)
    foot = cq.Workplane("XY").workplane(offset=ZH).polyline([(x0, y0), (xf, y0), (xf, sy + 1.7), (xf - 1.8, sy + 3.5), (x0 + 1.8, sy + 3.5), (x0, sy + 1.7)]).close().extrude(2.6)
    b = web.union(foot)
    rib = cq.Workplane("YZ").workplane(offset=x0).polyline([(yi - .1, ZH + 2), (yi - .1, ZH + 8.0), (yi + .6, ZH + 8.0), (sy + 2.4, ZH + 2.6), (sy + 2.4, ZH + 2)]).close().extrude(1.0)
    # ledges over the empty inner cavities: pins 1 to 9, and 19 and 23 either side of the radar's TX wire on 21
    ye = HDR_Y - .55
    for a, c in ((hdr(1)[0] - 1.27, hdr(9)[0] + 1.27), (hdr(19)[0] - 1.27, hdr(21)[0] - .75), (hdr(21)[0] + .75, x1)):
        led = cq.Workplane("YZ").workplane(offset=a).polyline([(yi - .1, zt), (ye, zt), (ye, zt + 1.0), (ye - .9, z1), (yi - .1, z1)]).close().extrude(c - a)
        b = b.union(led)
    tri = slab([(xf + 9.0, z1 - 1.9), (x1 - 5.0, z1 - 1.9), (x1 - 9.5, zt - 3.0), (xf + 13.5, zt - 3.0)], y0 - 1, yi + 1)
    b = b.union(rib)
    b = b.cut(cq.Workplane("XY").workplane(offset=ZH - 1).center(sx, sy).circle(1.4).extrude(5)).cut(cq.Workplane("XY").workplane(offset=ZH + 2.6).center(sx, sy).circle(2.6).extrude(20))
    # slot for a zip tie that gathers the wires
    return b.clean().val()


def _bed(s):
    b = s.BoundingBox(); return s.translate(Vector(-b.xmin, -b.ymin, -b.zmin))


def parts():
    P = []; ac = arm_clip()
    for tag in ("FL", "FR", "RL", "RR"):
        for i, s in enumerate(ARM_CLIPS[tag[0]], 1):
            P.append(dict(name=f"Arm wire clip {tag}{i}", shape=ac.moved(arm_clip_loc(tag, s)), print=_bed(ac), rgb=PRINT, qty=1, material="TPU 95A"))
    mc = mast_clip()
    for i, z in enumerate(MAST_CLIP_Z, 1):
        P.append(dict(name=f"Mast clip {i}", shape=mc.moved(LEG.plane(z, -MC_H / 2).location), print=_bed(mc), rgb=PRINT, qty=1, material="TPU 95A"))
    # rev 7b: no separate plug lock. The plugs' wires are zip-tied to the sill of the hat's header window (the hat owns the lock's screw)
    return P


def hardware():
    sx, sy = M.pw_real(*M.PI_HOLES[2]); z = ZH + 2.6
    xt = M.roty(box(0, 0, 0, 8.1, 15.8, 14.0).edges("|Z").fillet(1.2), M.XT_TILT, 0, 0).translate(tuple(XC - XN * 6.0)).val()
    return [("XT60 frame side", xt, XT_YEL)]


# ------------------------------------------------------------------ checks
WIRE_OK = {"Battery wire": ("Stack/ESC/ESC solder",), "Motor leads": ("Stack/ESC/ESC solder",), "GPS lead": (), "FC to Pi": ("Pi 5 computer stack/AI HAT+ 2/GPIO pins",), "Radar lead": ("Pi 5 computer stack/AI HAT+ 2/GPIO pins",),
           "Converter output": ("Pi 5 computer stack/Raspberry Pi 5/Pi 5 ports",),
           "Camera ribbon": ("Pi 5 computer stack/Active Cooler/Active Cooler fan",)}      # base's round fan reaches over the camera socket; in the photo the fan is clear of it


def depth(s, o):
    """How far piece s runs into o, mm (negative = overlap, -9 = overlap of unknown depth)."""
    if hasattr(s, "centre_line"):
        return s.centre_line.distance(o) - s.radius
    d = s.distance(o)
    return d if d > 1e-4 else (-9.0 if s.intersect(o).Volume() > .3 else 0.0)


def prop_gap(s):
    import kit
    if not hasattr(s, "centre_line"):
        return kit.prop_gap(s)
    z0, z1 = kit.PROP_Z
    return min(s.centre_line.distance(cq.Solid.makeCylinder(kit.PROP_R, z1 - z0, Vector(x, y, z0))) for x, y in kit.PROPS.values()) - s.radius


def check_wires(W, B, pairs=True):
    """Prints one line per wire. Overlaps are measured from each wire's centre line, so 0.1 mm of contact pressure passes."""
    import kit
    bad = 0
    for w in W:
        ok = next((v for k, v in WIRE_OK.items() if w["name"].startswith(k)), ()); c = []
        for s, _ in w["pieces"]:
            c += [(round(d, 2), o["path"]) for o in kit.near(s, B, 0) if not o["path"].startswith(ok or ("\0",)) for d in [depth(s, o["shape"])] if d < -.1]
        val = all(s.isValid() for s in w["shape"].Solids()); bad += bool(c) + (not val)
        print(f"{w['name']:28s} {w['length_mm']:6.1f} mm, cut {w['cut_mm']:3d}  valid {val}  prop gap {min(prop_gap(s) for s, _ in w['pieces']):5.1f}  overlaps {c or 'none'}", flush=True)
    P = [(w["name"], s, s.BoundingBox()) for w in W for s, _ in w["pieces"]] if pairs else []
    for i, (a, s, A) in enumerate(P):
        for b, q, C in P[i + 1:]:
            if a == b or not (A.xmin < C.xmax and C.xmin < A.xmax and A.ymin < C.ymax and C.ymin < A.ymax and A.zmin < C.zmax and C.zmin < A.zmax):
                continue
            if hasattr(s, "centre_line"):
                d = s.centre_line.distance(q.centre_line) - q.radius - s.radius if hasattr(q, "centre_line") else s.centre_line.distance(q) - s.radius
            else:
                d = depth(q, s)
            if d < -.1:
                bad += 1; print(f"   wires overlap by {-d:.2f} mm: {a} / {b}")
    return bad


if __name__ == "__main__":
    import kit
    B = kit.load(); arg = sys.argv[1:]; W = wires()
    if not arg or "wires" in arg:
        for k, p in p1_paths().items():
            print("battery wire", k, "smallest bend radius", round(min_radius(p), 1), "mm")
        print("wire problems:", check_wires(W, B))
    if not arg or "clips" in arg:
        B2 = B + [kit.item("wire " + w["name"], w["shape"]) for w in W]; done = set(); tot = 0
        for p in parts():
            kind = p["name"].rstrip("12FLR "); rho = 1.21 if "TPU" in p["material"] else 1.07; g = p["shape"].Volume() / 1000 * rho; tot += g
            kit.report(p["name"] + f" [{p['material']}, {g:.2f} g]", p["shape"], B2, printed=None if kind in done else p["print"]); done.add(kind)
        print("all clips", round(tot, 1), "g")
