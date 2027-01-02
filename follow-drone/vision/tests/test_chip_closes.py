"""Ending the program while the depth network still has a picture: it has to end, and let go of the chip."""
import pathlib
import subprocess
import sys

import pytest

HERE = pathlib.Path(__file__).resolve().parents[1]

# A stand-in for HailoRT 5.1.1 as its source is written: shutdown() keeps Python's lock while it waits for a thread that
# needs that lock to hand over the picture.
CHIP = """
import ctypes, sys, threading, time, types
import numpy as np
c = ctypes.PyDLL(None)                      # PyDLL: calls that keep Python's lock
hp = types.ModuleType("hailo_platform")
class Error(Exception): pass
hp.HailoRTException = Error
hp.FormatType = types.SimpleNamespace(FLOAT32=1)
hp.HailoSchedulingAlgorithm = types.SimpleNamespace(ROUND_ROBIN=1)
class Stream:
    def __init__(self, shape): self.shape = shape
    def set_format_type(self, kind): pass
    def set_buffer(self, b): self.b = b
class Bindings:
    def __init__(self): self.i, self.o = Stream(None), Stream(None)
    def input(self): return self.i
    def output(self, name): return self.o
class Job:
    def __init__(self, over): self.over = over
    def wait(self, ms):
        if not self.over.wait(ms / 1000): raise Error("timeout")
class Configured:
    def __init__(self):
        self.busy, self.gone = 0, ctypes.create_string_buffer(64)
        c.sem_init(self.gone, 0, 0)
    def create_bindings(self): return Bindings()
    def run_async(self, bindings, callback):
        over = threading.Event()
        self.busy += 1
        def work():
            time.sleep(TAKES)
            bindings[0].o.b[...] = 0
            callback(types.SimpleNamespace(exception=None))
            over.set()
            self.busy -= 1
            c.sem_post(self.gone)
        threading.Thread(target=work, daemon=True).start()
        return Job(over)
    def shutdown(self):
        if self.busy: c.sem_wait(self.gone)
class Model:
    output_names = ["o"]
    def input(self): return Stream((256, 320, 3))
    def output(self, name): return Stream((256, 320, 1))
    def configure(self): return Configured()
class VDevice:
    create_params = staticmethod(types.SimpleNamespace)
    def __init__(self, params): pass
    def create_infer_model(self, path): return Model()
    def release(self): print("released", flush=True)
hp.VDevice = VDevice
sys.modules["hailo_platform"] = hp
"""

USE = """
from followdrone import hailo
net = hailo.HailoDepth(sys.argv[1])
net.start(np.zeros((480, 640, 3), np.uint8))
"""


def ends(tmp_path, takes, more=""):
    hef = tmp_path / "depth.hef"
    hef.touch()
    return subprocess.run([sys.executable, "-c", f"TAKES = {takes}" + CHIP + USE + more, str(hef)], cwd=HERE,
                          capture_output=True, text=True, timeout=30)


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="the chip is only on the Pi")
def test_the_program_ends_with_a_picture_still_on_the_chip(tmp_path):
    r = ends(tmp_path, 0.05)
    assert r.returncode == 0 and "released" in r.stdout, r.stderr


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="the chip is only on the Pi")
def test_the_program_ends_even_when_the_chip_never_answers(tmp_path):
    hang = "hailo._at_exit.__defaults__ = (2.0,)\nhailo.HailoNetwork.wait = lambda self, ms: True\n"
    r = ends(tmp_path, 1000, hang)
    assert r.returncode == 1 and "shutdown" in r.stderr           # says where it hung


def test_a_second_picture_is_never_put_behind_one_that_is_stuck(tmp_path):
    more = """
net.LATE_S = 0.0
for call in (net.ready, lambda: net.start(np.zeros((480, 640, 3), np.uint8))):
    try:
        call()
    except hailo.ChipError as e:
        print(e)
time.sleep(0.4)
net.start(np.zeros((480, 640, 3), np.uint8))
print("again")
"""
    out = ends(tmp_path, 0.2, more).stdout
    assert "no answer" in out and "stuck" in out and "again" in out
