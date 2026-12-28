"""Make a printable ArUco marker.  python scripts/make_marker.py --id 0

Print it, measure the black square edge to edge, and put that size (in metres) under
detector.aruco.marker_size_m in the settings file you run with: config/pi5.yaml on the drone,
config/default.yaml on a PC. Every distance depends on it, the 4 m minimum included.
"""
import argparse
import pathlib
import sys

import cv2

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from followdrone.detector import aruco_dictionary, aruco_marker_image      # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--id", type=int, default=0)
p.add_argument("--dictionary", default="DICT_4X4_50")
p.add_argument("--pixels", type=int, default=800)
args = p.parse_args()

marker = aruco_marker_image(aruco_dictionary(args.dictionary), args.id, args.pixels)
border = args.pixels // 4                     # the white border is required for detection
page = cv2.copyMakeBorder(marker, border, border, border, border, cv2.BORDER_CONSTANT, value=255)
name = f"marker_{args.id}.png"
cv2.imwrite(name, page)
print(f"wrote {name}. Measure the printed black square and set detector.aruco.marker_size_m in the settings file "
      "you run with (config/pi5.yaml on the drone, config/default.yaml on a PC)")
if args.id != 0 or args.dictionary != "DICT_4X4_50":
    print(f"and set detector.aruco.marker_id to {args.id} and dictionary to {args.dictionary} there")
