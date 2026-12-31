"""How strongly does battery current disturb the compass in the GPS module? Biot-Savart over the battery circuit, in milligauss per amp,
against what the flight logs show. Nothing here is fitted to the logs.
  python magnetics.py            the table
  python magnetics.py logs       measure mG/A for both compasses again from the .bin files
1 microtesla = 10 mG. Result axes: forward, right, down (as ArduPilot logs them).
"""
import glob, math, os, struct, sys
import numpy as np
import harness as H
from base import M, GPS_POS

SENSOR = np.array(GPS_POS) + (0, 0, 3.0)                       # about 3 mm above the module's seat
SENSOR_OLD = np.array((M.GPS_X, M.GPS_Y, M.GPS_Z + 3.0))       # the same on the one-screw bracket that flew before E1
FC_COMPASS = np.array((M.STACK_X - 9.0, 4.0, 25.6))            # the flight controller's own compass chip (place read off the pinout drawing: ESTIMATE)
MEASURED = (33.0, 0.0, 17.0)                                   # David's logs, GPS compass
LOGS = "/mnt/project-files/Flight logs"


def seg_field(P, path):
    """Field at P (mm) of 1 A along the polyline `path` (mm), microtesla, x y z. Exact for straight pieces."""
    a, b = np.asarray(path[:-1], float), np.asarray(path[1:], float)
    keep = np.linalg.norm(b - a, axis=1) > 1e-6; a, b = a[keep], b[keep]
    r1, r2 = P - a, P - b; n1, n2 = np.linalg.norm(r1, axis=1), np.linalg.norm(r2, axis=1)
    k = (n1 + n2) / (n1 * n2 * (n1 * n2 + (r1 * r2).sum(1)))
    return (np.cross(r1, r2) * k[:, None]).sum(0) * 1e-7 / 1e-3 * 1e6


def frd(b):
    """microtesla in drone axes -> mG forward, right, down."""
    return np.array((b[0], -b[1], -b[2])) * 10


def circuit(pig, lead):
    """The closed battery loop. pig, lead: {'+','-'} from the pack (pig) and from the ESC (lead) towards the XT60. {section: path}"""
    j = lambda *p: np.vstack([np.atleast_2d(x) for x in p])
    return {"battery's own lead": [pig["+"], pig["-"][::-1]], "XT60 plugs": [j(pig["+"][-1], lead["+"][-1]), j(lead["-"][-1], pig["-"][-1])],
            "ESC lead": [lead["+"][::-1], lead["-"]], "ESC tabs and pack ends": [j(lead["+"][0], lead["-"][0]), j(pig["-"][0], pig["+"][0])]}


def field(P, c):
    s = {k: frd(sum(seg_field(P, p) for p in v)) for k, v in c.items()}
    return sum(s.values()), s


def old_paths(spread=0.0):
    """Wiring as drawn in cad/model.py (rev 6). spread: extra distance between the two battery leads in the air, mm."""
    zp = M.Z_DECK + M.Z_ESC + 1.6 + 2.0; xe = M.STACK_X - 19.6; n, c = H.XN, H.XC; back = c - n * 15
    lead = lambda s: np.array([(xe, s * 5.0, zp), (xe - 14.0, s * 3.6, zp), (-112.0, s * 3.6, 14.0), (back[0], s * 3.6, back[2])])
    tail = c + n * 17; over = c + n * 30 + (10, 0, 4); zl = M.Z_BATT + 30.0; r = M.BATT_REAR; e = spread / 2
    pig = lambda s: np.array([(r, s * 8.0, zl), (r - 14.0, s * (8.0 + e), zl), (over[0], s * (3.6 + e), over[2]), (tail[0], s * 3.6, tail[2])])
    return {k: pig(s) for k, s in (("+", 1), ("-", -1))}, {k: lead(s) for k, s in (("+", 1), ("-", -1))}


def one_high(dz=20.0):
    """As drawn, but one of the two battery leads arches dz mm higher than the other: a loop standing upright."""
    pig, lead = old_paths(); p = pig["+"].copy(); p[1:3, 2] += dz; p[1:3, 1] = 3.6; q = pig["-"].copy(); q[1:3, 1] = -3.6
    return {"+": p, "-": q}, lead


def esc_side(P):
    """Upper bounds for what is not battery wire: the DC loop on the ESC board, and one motor's leads (AC, so it averages out)."""
    x0, x1, z = H.M.STACK_X - 19.6, H.M.STACK_X + 14.0, 17.0
    dc = frd(seg_field(P, np.array([(x0, 5, z), (x1, 5, z), (x1, -5, z), (x0, -5, z)])))
    e, u, n, D, sy = H.arm_frame("RL"); a = e + u * (D - 12) + (0, 0, 10.0); b = e + u * 5 + (0, 0, 12.0)
    ac = frd(seg_field(P, np.array([b + n * 2.5, a + n * 2.5, a - n * 2.5, b - n * 2.5]))) / 4 / 0.4      # a quarter of the battery current, at 40 % duty
    return dc, ac


def cases():
    new, flat = (H.pigtail_paths(True), H.p1_paths(True)), (H.pigtail_paths(False), H.p1_paths(False)); old = old_paths()
    return [("(a) old wiring as drawn, today's GPS place", SENSOR, old), ("(a) same, GPS on the bracket before E1", SENSOR_OLD, old),
            ("(b) new routes, both pairs twisted", SENSOR, new), ("(c) new routes, not twisted", SENSOR, flat),
            ("only the battery's own lead twisted and low", SENSOR, (new[0], old[1])), ("only the ESC-to-XT60 pair twisted", SENSOR, (old[0], new[1])),
            ("what if: old, battery leads 20 mm further apart", SENSOR, old_paths(20.0)), ("what if: old, one battery lead 20 mm higher", SENSOR, one_high(20.0)),
            ("old wiring at the FC's own compass", FC_COMPASS, old)]


def table():
    f = lambda v: " ".join(f"{x:7.2f}" for x in v)
    print(f"{'mG per amp':52s} forward   right    down   |total|")
    print(f"{'MEASURED (GPS compass, flight logs)':52s} {f(MEASURED)} {np.linalg.norm(MEASURED):8.1f}")
    out = {}
    for n, P, (pig, lead) in cases():
        t, s = field(P, circuit(pig, lead)); out[n] = t
        print(f"{n:52s} {f(t)} {np.linalg.norm(t):8.1f}")
        if n.startswith("("):
            for k, v in s.items():
                print(f"{'      ' + k:52s} {f(v)}")
    dc, ac = esc_side(SENSOR)
    print(f"{'ESC board, DC loop (upper bound)':52s} {f(dc)} {np.linalg.norm(dc):8.1f}\n{'one rear motor, peak of its AC field (averages out)':52s} {f(ac)} {np.linalg.norm(ac):8.1f}")
    return out


# ------------------------------------------------------------------ the measurement, from the logs
_F = dict(a="64s", b="b", B="B", h="h", H="H", i="i", I="I", f="f", n="4s", N="16s", Z="64s", c="h", C="H", e="i", E="I", L="i", d="d", M="B", q="q", Q="Q", g="e")


def read_log(fn, want):
    d = open(fn, "rb").read(); fm = {128: ("FMT", 89, "BBnNZ", ["Type", "Length", "Name", "Format", "Columns"])}; out = {w: [] for w in want}; i = 0; st = {}
    while i + 3 < len(d):
        if d[i] != 0xA3 or d[i + 1] != 0x95 or d[i + 2] not in fm:
            i += 1; continue
        t = d[i + 2]; nm, L, fs, cols = fm[t]
        if i + L > len(d):
            break
        if t == 128 or nm in want:
            st.setdefault(t, struct.Struct("<" + "".join(_F[c] for c in fs)))
            v = [x.split(b"\0")[0].decode("latin1") if isinstance(x, bytes) else x * (.01 if c in "cCeE" else 1) for x, c in zip(st[t].unpack_from(d, i + 3), fs)]
            if t == 128:
                fm[v[0]] = (v[2], v[1], v[3], v[4].split(","))
            else:
                out[nm].append(dict(zip(cols, v)))
        i += L
    return out


def from_logs(folder=LOGS):
    """Per log and compass: least squares of  body field = R'(attitude) * earth field + offset + k * current."""
    for fn in sorted(glob.glob(os.path.join(folder, "*.bin"))):
        o = read_log(fn, ("MAG", "BAT", "ATT")); c = np.array([b["Curr"] for b in o["BAT"]] or [0.0])
        if np.percentile(c, 95) < 3:
            continue
        T = lambda k: np.array([r["TimeUS"] for r in o[k]]) / 1e6
        att = np.unwrap(np.radians([[a["Roll"], a["Pitch"], a["Yaw"]] for a in o["ATT"]]), axis=0)
        for inst in (0, 1):
            ms = [m for m in o["MAG"] if m["I"] == inst]; t = np.array([m["TimeUS"] for m in ms]) / 1e6
            B = np.array([[m["MagX"], m["MagY"], m["MagZ"]] for m in ms], float); I = np.interp(t, T("BAT"), c)
            r, p, y = [np.interp(t, T("ATT"), att[:, k]) for k in range(3)]
            cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
            R = np.array([[cp * cy, cp * sy, -sp], [sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp], [cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp]]).transpose(2, 0, 1)
            A = np.zeros((3 * len(t), 9)); A[:, :3] = R.reshape(-1, 3)
            for k in range(3):
                A[k::3, 3 + k] = 1; A[k::3, 6 + k] = I
            x = np.linalg.lstsq(A, B.reshape(-1), rcond=None)[0]; e = B.reshape(-1) - A @ x
            print(f"{os.path.basename(fn):36s} {('GPS compass', 'FC compass')[inst]:12s} mG/A forward right down {np.round(x[6:], 1)}  left over {e.std():.0f} mG rms")


if __name__ == "__main__":
    # check of the formula: a long wire gives mu0 I / 2 pi d: 1 A at 20 mm = 10 microtesla = 100 mG
    assert abs(np.linalg.norm(seg_field(np.array((0, 0, 20.0)), [(-1e5, 0, 0), (1e5, 0, 0)])) - 10.0) < 1e-3
    from_logs() if "logs" in sys.argv else table()
