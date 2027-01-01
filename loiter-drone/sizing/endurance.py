"""How close to 2 hours in the air? Lightest-build sizing with big, slow propellers.

Uses Hobbywing's low-thrust bench tables (hobbywing.com, M4006 HP and UL, 6S).
Nothing here has been weighed or flown. Run: python endurance.py
"""
import numpy as np

# thrust per motor (g), efficiency (g/W)
HP17 = ([356, 394, 436, 482], [16.0, 15.4, 14.8, 14.3])                # 17x5.8, 72 g motor
UL16 = ([347, 374, 410, 453, 529, 613, 702], [15.0, 14.4, 13.9, 13.4, 12.8, 12.2, 11.7])  # 16x5.4, 66.1 g

CELL_G, CELL_WH = 74.5, 6.5 * 3.6   # Molicel M65A 21700
PACK_EXTRA = 1.05                   # tabs, wrap, plug
USED = 0.90                         # lands with 10% left
REAL = 1.20                         # real flight over bench figures. A 3.6 kg quad on the ArduPilot
                                    # forum logged about 30% over its maker's table; lighter on props here

# Everything except motors, propellers, speed controllers, frame and battery (g, W); est
BASIC = (110, 6)       # flight controller, GPS, receiver, Remote ID, small regulator, wiring
SMALL_AI = (30, 3)     # Pi Zero 2 W with the Pi AI Camera
PI5_AI = (175, 17)     # today's Pi 5, AI HAT+ 2, cooler, camera, mount, bigger regulator

# name, motors, table, motor g, prop g (est), ESC g (est), frame g (est), stacked
LAYOUTS = [("Quad, 17-inch", 4, HP17, 72, 14, 5, 200, 1.0),
           ("Flat eight, 16-inch", 8, UL16, 66.1, 13, 5, 380, 1.0),
           ("Stacked eight, 17-inch", 8, HP17, 72, 14, 5, 220, 0.75)]


def eff(table, g):
    t, e = map(np.array, table)
    if g > t[-1]:                   # past the table: efficiency falls with the root of thrust
        return e[-1] * (t[-1] / g) ** 0.5
    return float(np.interp(g, t, e))  # below it: hold the last value (conservative)


def fly(layout, cells, *gear, real=REAL):
    _, n, table, motor, prop, esc, frame, stacked = layout
    mass = n * (motor + prop + esc) + frame + sum(g for g, _ in gear) + cells * CELL_G * PACK_EXTRA
    hover = mass / (eff(table, mass / n) * stacked)
    watts = hover * real + sum(w for _, w in gear)
    return mass, watts, cells * CELL_WH * USED / watts * 60


if __name__ == "__main__":
    print("minutes with 20% real-flight penalty (minutes at the maker's bench figures)\n")
    for layout in LAYOUTS:
        for label, gear in (("no camera or AI", (BASIC,)), ("small AI camera", (BASIC, SMALL_AI)),
                            ("Pi 5 and AI HAT", (BASIC, PI5_AI))):
            row = []
            for cells in (12, 18, 24):
                m, w, t = fly(layout, cells, *gear)
                row.append(f"{cells} cells {m/1000:.2f} kg {w:4.0f} W {t:4.0f} ({fly(layout, cells, *gear, real=1)[2]:.0f})")
            print(f"{layout[0]:23s} {label:16s} " + " | ".join(row))
