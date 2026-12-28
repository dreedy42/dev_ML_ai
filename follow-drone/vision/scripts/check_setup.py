"""Check that this machine can run the follow code. Run it first on any new machine.

    python scripts/check_setup.py                                   # libraries only
    python scripts/check_setup.py --config config/pi5.yaml          # also open that camera
    python scripts/check_setup.py --radar /dev/ttyS4                # also listen to the radar

Each line ends in OK, WARN or FAIL. The exit code is 1 if anything failed.
"""
import argparse
import pathlib
import platform
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

failed = False


def report(status, what, detail=""):
    global failed
    failed = failed or status == "FAIL"
    print(f"{status:4s}  {what}" + (f": {detail}" if detail else ""))


p = argparse.ArgumentParser()
p.add_argument("--config", help="settings file whose camera should be opened")
p.add_argument("--radar", metavar="PORT", help="serial port of the LD2450 radar")
args = p.parse_args()

report("OK", "Python", f"{platform.python_version()} on {platform.machine()}")
if sys.version_info < (3, 9):
    report("FAIL", "Python version", "3.9 or newer is needed")

try:
    import numpy
    report("OK", "numpy", numpy.__version__)
except ImportError as e:
    report("FAIL", "numpy", str(e))

try:
    import cv2
    report("OK", "OpenCV", cv2.__version__)
    if hasattr(cv2, "aruco"):
        api = "new (4.7+)" if hasattr(cv2.aruco, "ArucoDetector") else "old (4.5 / 4.6)"
        report("OK", "ArUco marker module", api)
    else:
        report("FAIL", "ArUco marker module", "missing: install opencv-contrib or python3-opencv")
    if hasattr(cv2, "dnn"):
        report("OK", "OpenCV DNN module", "runs the YOLO person detector on the CPU")
except ImportError as e:
    report("FAIL", "OpenCV", str(e))

try:
    import yaml
    report("OK", "pyyaml", yaml.__version__)
except ImportError as e:
    report("FAIL", "pyyaml", str(e))

for module, need in (("serial", "radar"), ("pymavlink", "flight controller link"), ("picamera2", "Pi camera on the drone")):
    try:
        __import__(module)
        report("OK", module, f"for the {need}")
    except ImportError:
        report("WARN", module, f"not installed: only needed for the {need}")
    except Exception as e:      # there but broken, for example built for another numpy
        report("FAIL", module, f"installed but does not load: {e}")

if args.config:
    try:
        from followdrone.camera import open_source
        from followdrone.config import load_config
        cfg = load_config(args.config)
        source = open_source(cfg.camera)
        frame, got, t0 = None, 0, time.monotonic()
        while time.monotonic() - t0 < 5.0 and got < 30:
            frame_now, _t = source.read()
            if frame_now is not None:
                if frame is None:
                    t0 = time.monotonic()               # do not count the camera's start-up
                frame, got = frame_now, got + 1
        took = time.monotonic() - t0
        source.release()
        if frame is None:
            report("FAIL", "camera", f"'{cfg.camera.source}' opened but gave no frames in 5 s")
        elif got < 30 and getattr(source, "live", False):
            report("FAIL", "camera", f"'{cfg.camera.source}' gave only {got} pictures in 5 s")
        else:
            h, w = frame.shape[:2]
            rate = (got - 1) / max(took, 1e-3)
            report("OK", "camera", f"'{cfg.camera.source}' gives {w} x {h}, about {rate:.0f} frames a second")
    except Exception as e:      # any failure here is the answer the user needs
        report("FAIL", "camera", str(e))

if args.radar:
    try:
        import serial
        from followdrone.radar_ld2450 import BAUD, FrameReader
        reader, frames, seen = FrameReader(), 0, 0
        with serial.Serial(args.radar, BAUD, timeout=0.2) as ser:
            t0 = time.monotonic()
            while time.monotonic() - t0 < 3.0:
                data = ser.read(64)
                seen += len(data)
                frames += sum(1 for _ in reader.feed(data))
        if frames:
            report("OK", "radar", f"{frames} frames in 3 s (about 10 a second is normal)")
        elif seen:
            report("FAIL", "radar", f"{seen} bytes arrived but no valid frames: check the baud rate and wiring")
        else:
            report("FAIL", "radar", "no data: check power, that radar Tx goes to the Pi's RX pin, and the UART overlay")
    except Exception as e:
        report("FAIL", "radar", str(e))

sys.exit(1 if failed else 0)
