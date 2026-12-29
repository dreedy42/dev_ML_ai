"""First-pass sizing for the second drone.

Compares airframe layouts on weight, hover power, loiter time and thrust margin.
Uses the motor makers' published bench tables. Nothing here has been weighed or flown.

Run: python size.py
"""

import numpy as np

# Bench tables: thrust (g) and efficiency (g/W) per motor, 6S.
# LIGPOWER (T-Motor) MN4006 KV380, 13x4.4 carbon, 24 V. store.tmotor.com
MN4006_13 = ([544, 656, 753, 853, 1062, 1286, 1633],
             [11.33, 10.93, 10.12, 9.61, 8.68, 7.88, 7.01])
MN4006_14 = ([675, 798, 908, 1033, 1286, 1576, 1975],
             [11.72, 10.39, 9.96, 9.16, 8.24, 7.73, 6.75])
# Hobbywing M4006 Light 350KV, 16x5.4, 23 V. hobbywing.com
HW4006_16 = ([347, 374, 410, 453, 529, 613, 702, 793, 885, 976, 1066, 1242, 1506, 1781, 2251],
             [15.0, 14.4, 13.9, 13.4, 12.8, 12.2, 11.7, 11.2, 10.7, 10.3, 9.8, 9.0, 8.1, 7.3, 6.3])

# Carried by every layout, grams. "est" = estimate, to be weighed.
COMMON = {
    "Pi 5, cooler, AI HAT+ 2, spacers (from the 7-inch CAD)": 127,
    "Cameras: no-IR-filter main camera, landing camera (est)": 40,
    "IR and white light with driver (est)": 40,
    "GPS and compass, Remote ID, strobe, ELRS receiver (est)": 40,
    "Optical flow and height sensor (Mini spec)": 8,
    "915 MHz backup telemetry radio (est)": 25,
    "Flight controller (est)": 15,
    "Two 5 V regulators, two-pack power board (est)": 40,
    "Legs with charge contacts (est)": 90,
    "Printed mounts and deck (est)": 80,
    "Wiring, connectors, straps, screws (est)": 130,
}
PACKS = {                           # grams, watt-hours, each
    "owned 2000": (339, 2.0 * 22.2),  # CNHL 6S 2000 mAh LiPo, two already bought
    "Li-ion 5000": (499, 5.0 * 21.6),  # Lumenier NAV 6S 21700, $95.99, getfpv.com
}
USABLE = 0.80                       # land with 20% left
MARGIN = 1.15                       # wind, turns, climbing (est)
AVIONICS_W = 15 + 10                # Pi and radios (7-inch CAD value) + lights, average (est)

LAYOUTS = [
    # name, motors, table, motor g, prop g (est), ESC g (est), frame g
    ("Quad, 14-inch", 4, MN4006_14, 68, 15, 15, 476),   # Tarot Iron Man 650
    ("Quad, 16-inch", 4, HW4006_16, 66.1, 22, 15, 600),  # custom or larger frame (est)
    ("Hex, 13-inch", 6, MN4006_13, 68, 13, 15, 810),    # Tarot 680 Pro
    ("X8, 14-inch", 8, MN4006_14, 68, 15, 15, 516),     # quad frame, motors stacked in pairs
]
# Stacked propellers work in each other's wash (est): efficiency and maximum thrust are cut.
COAX_EFF, COAX_THRUST = 0.80, 0.85


def size(n, table, motor, prop, esc, frame, pack, packs=2, extra=1.05):
    pack_g, pack_wh = PACKS[pack]
    mass = (sum(COMMON.values()) + n * (motor + prop + esc) + frame + packs * pack_g) * extra
    per = mass / n
    # Below the table's lowest point, hold the lowest-thrust efficiency (conservative).
    gw = float(np.interp(per, *table))
    if n == 8:
        gw *= COAX_EFF
    hover = mass / gw
    total = hover * MARGIN + AVIONICS_W
    minutes = packs * pack_wh * USABLE / total * 60
    tmax = table[0][-1] * (COAX_THRUST if n == 8 else 1)
    return dict(mass=mass, per=per, gw=gw, hover=hover, total=total, min=minutes,
                worn=minutes * 0.8, tw=n * tmax / mass,
                # Thrust left, level and not turning, with one motor dead: a hex keeps the
                # equal of 4 motors, an X8 keeps 6, a quad keeps none.
                out={6: 4, 8: 6}.get(n, 0) * tmax / mass)


if __name__ == "__main__":
    print(f"Common equipment {sum(COMMON.values())} g; two packs; 5% contingency on everything\n")
    print("layout          packs         mass_g  g/motor  g/W  hover_W  total_W  loiter_min  worn_min  T/W  T/W_motor_out")
    for name, n, *rest in LAYOUTS:
        for pack in PACKS:
            r = size(n, *rest, pack)
            out = f"{r['out']:.1f}" if r["out"] else "none"
            print(f"{name:15s} {pack:12s}  {r['mass']:6.0f}  {r['per']:6.0f}  {r['gw']:5.1f}  {r['hover']:6.0f}"
                  f"  {r['total']:6.0f}   {r['min']:7.1f}   {r['worn']:7.1f}   {r['tw']:.1f}   {out}")
