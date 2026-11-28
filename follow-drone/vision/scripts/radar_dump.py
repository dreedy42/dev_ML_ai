"""Print what the LD2450 radar sees.  python scripts/radar_dump.py COM5"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from followdrone.radar_ld2450 import read_serial      # noqa: E402

if len(sys.argv) != 2:
    sys.exit("usage: python scripts/radar_dump.py PORT   (for example COM5 or /dev/ttyUSB0)")
for targets in read_serial(sys.argv[1]):
    if not targets:
        print("no target")
    for i, t in enumerate(targets, 1):
        print(f"target {i}: x {t.x_mm / 1000:+.2f} m   y {t.y_mm / 1000:.2f} m   speed {t.speed_cm_s / 100:+.2f} m/s")
