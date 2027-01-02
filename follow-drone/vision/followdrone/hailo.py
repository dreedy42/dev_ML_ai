"""Running networks on the Raspberry Pi AI HAT+ 2 (the Hailo-10H accelerator).

Four networks can share the one chip:

    YOLO    finds people every frame                     (detector.py, HailoYoloDetector)
    CLIP    turns a crop of a person into a fingerprint  (appearance.py, ClipEncoder)
    re-ID   the same, by a network trained on people     (reid.py, ReidEncoder)
    VLM     answers a question about a picture, rarely   (judge.py, HailoVlm)

The Hailo library (hailo_platform) only exists on the Pi, after `sudo apt install hailo-h10-all`.
It is imported inside the functions below, never at the top of a file, so the rest of the code
and all the tests still run on a laptop without it.

    shared_vdevice()   the one handle on the chip. Every network on it goes through this, and
                       the chip's scheduler takes turns between them (round robin).
    HailoNetwork       one compiled network (.hef): load it, give it a picture, get its outputs.
"""
from __future__ import annotations

import atexit
import faulthandler
import sys
import threading
import time
from pathlib import Path
from typing import Dict, Optional

import numpy as np

from .blackbox import BOXES, CHIP, mark


class ChipError(RuntimeError):
    """The AI HAT failed or did not answer in time. The follow loop holds still and tries the next picture."""


_vdevice = None
_vdevice_lock = threading.Lock()
_users = []          # everything loaded on the chip; closed before the chip itself (see release_vdevice)


def _hailo():
    """The hailo_platform module, with an error that says what to do when it is missing."""
    try:
        import hailo_platform
    except ImportError as e:
        raise ImportError(
            "hailo_platform is not installed. On the Pi: sudo apt install dkms hailo-h10-all, reboot, "
            "and make the venv with --system-site-packages so it can see the apt package. "
            "On a laptop, use a detector/appearance/judge that does not need the AI HAT."
        ) from e
    return hailo_platform


def check_hef(path: str, setting: str) -> str:
    """The path of a .hef file, or a clear error naming the setting to fix.

    Checked before anything is loaded on the chip, so a missing file never leaves the chip
    half set up.
    """
    if not path:
        raise ValueError(f"no .hef file given: set {setting} in the config")
    if not Path(path).is_file():
        raise FileNotFoundError(f"{setting}: no file at {path}. "
                                f"List the models on the Pi with: find / -name \"*.hef\" 2>/dev/null")
    return str(path)


def shared_vdevice():
    """The chip, opened once and shared by every network in this program."""
    global _vdevice
    with _vdevice_lock:
        if _vdevice is None:
            hp = _hailo()
            params = hp.VDevice.create_params()
            params.scheduling_algorithm = hp.HailoSchedulingAlgorithm.ROUND_ROBIN
            _vdevice = hp.VDevice(params)
            atexit.register(_at_exit)
        return _vdevice


def _register(user):
    with _vdevice_lock:
        _users.append(user)


def _at_exit(seconds: float = 8.0):
    """release_vdevice, and the program ends even if the chip never lets go: a program that hangs here keeps the chip
    and the camera from the next one. HailoRT can hang with Python's lock held, so only faulthandler's own thread helps."""
    try:
        faulthandler.dump_traceback_later(seconds, exit=True, file=sys.__stderr__)
    except Exception:                       # no proper stderr
        pass
    release_vdevice()


def release_vdevice():
    """Close everything on the chip, newest first, and then the chip itself.

    Runs by itself when the program ends. The order matters: closing the chip while a network
    is still configured on it makes HailoRT complain ("VDevice released while the CIM is in use").
    """
    global _vdevice
    with _vdevice_lock:
        users, _users[:] = list(_users), []
        device, _vdevice = _vdevice, None
    for user in reversed(users):
        try:
            user.close()
        except Exception:
            pass
    if device is not None:
        try:
            device.release()
        except Exception:
            pass


class HailoNetwork:
    """One compiled network (.hef) on the shared chip, run one picture at a time.

    `run(image)` takes a uint8 picture already at the network's input size and returns a dict
    of output name -> numpy array (or, for a YOLO network with NMS built in, a list of arrays,
    one per class). Outputs are asked for as float32, so they come back already scaled.
    """

    def __init__(self, hef_path: str, timeout_ms: int = 1000, setting: str = "the model path",
                 priority: Optional[int] = None):
        hef_path = check_hef(hef_path, setting)
        hp = _hailo()
        self.timeout_ms = timeout_ms
        self._error = hp.HailoRTException
        self._ran = False                    # the first run may take longer
        self._job = None                     # the newest one from begin()
        self._lock = threading.Lock()        # one picture at a time through this network
        self._configured = None
        self._model = shared_vdevice().create_infer_model(hef_path)
        for name in self._model.output_names:
            self._model.output(name).set_format_type(hp.FormatType.FLOAT32)
        self._configured = self._model.configure()
        _register(self)
        if priority is not None:             # 0 to 31, and 16 when nobody says otherwise. The higher one goes next
            self._configured.set_scheduler_priority(priority)
        self.input_shape = tuple(self._model.input().shape)      # (height, width, channels)
        self.output_names = list(self._model.output_names)

    def close(self):
        """Take the network off the chip. release_vdevice calls this before closing the chip."""
        with self._lock:
            cim, self._configured = self._configured, None
        if cim is None:
            return
        if not self.wait(1000):
            return                          # shutting it down now would hang, see wait()
        if hasattr(cim, "shutdown"):
            cim.shutdown()
        elif hasattr(cim, "__exit__"):
            cim.__exit__(None, None, None)

    def wait(self, timeout_ms: int) -> bool:
        """Wait until the picture from begin() is done; False when it is not.

        Needed before closing. HailoRT 5.1.1 keeps Python's lock while it shuts a network down and waits for its own
        threads, and those need that lock to hand over a picture that is still on its way: then both wait for ever."""
        job, self._job = self._job, None
        if job is None:
            return True
        try:
            job.wait(timeout_ms)
        except self._error:
            self._job = job
            return False
        time.sleep(0.02)                    # its thread still lets go of the last few things
        return True

    def run(self, image: np.ndarray) -> Dict[str, object]:
        if tuple(image.shape) != self.input_shape:
            raise ValueError(f"picture is {image.shape}, the network wants {self.input_shape}")
        with self._lock:
            if self._configured is None:
                raise RuntimeError("this network has been closed")
            bindings = self._configured.create_bindings()
            bindings.input().set_buffer(np.ascontiguousarray(image, dtype=np.uint8))
            buffers = {}
            for name in self.output_names:
                buf = np.empty(self._model.output(name).shape, dtype=np.float32)
                bindings.output(name).set_buffer(buf)
                buffers[name] = buf
            # new buffers every time: after a timeout the chip may still write into the old ones
            mark(CHIP)                          # for the flight logger: waiting for the chip from here
            try:
                self._configured.run([bindings], self.timeout_ms if self._ran else max(self.timeout_ms, 1000))
            except self._error as e:
                raise ChipError(f"{type(e).__name__}: {e}") from e
            mark(BOXES)
            self._ran = True
            return {name: bindings.output(name).get_buffer() for name in self.output_names}

    def begin(self, image: np.ndarray, done):
        """Start on a picture and return at once. done(answers, error) is called later, from another thread."""
        if tuple(image.shape) != self.input_shape:
            raise ValueError(f"picture is {image.shape}, the network wants {self.input_shape}")
        with self._lock:
            if self._configured is None:
                raise RuntimeError("this network has been closed")
            bindings = self._configured.create_bindings()
            bindings.input().set_buffer(np.ascontiguousarray(image, dtype=np.uint8))
            buffers = {}
            for name in self.output_names:
                buffers[name] = np.empty(self._model.output(name).shape, dtype=np.float32)
                bindings.output(name).set_buffer(buffers[name])

            def finished(completion_info):
                done(buffers, completion_info.exception)
            try:
                self._job = self._configured.run_async([bindings], finished)
            except self._error as e:
                raise ChipError(f"{type(e).__name__}: {e}") from e

    def describe(self) -> str:
        outs = ", ".join(f"{n} {tuple(self._model.output(n).shape)}" for n in self.output_names)
        return f"input {self.input_shape}; outputs {outs}"


def to_rgb(frame_bgr: np.ndarray) -> np.ndarray:
    """The code passes pictures around in OpenCV's B, G, R order; the networks want R, G, B."""
    return np.ascontiguousarray(frame_bgr[:, :, ::-1])


class ClipEncoder:
    """CLIP's image encoder on the chip: a crop of a person in, a fingerprint vector out.

    Two crops of the same person give vectors that point the same way; two different people
    point further apart. appearance.CallableEmbedding compares them.

    For telling one person from another only the image half of CLIP is needed: no text, no
    tokens. An optional projection matrix (a .npy file) can be applied if the compiled encoder
    stops before CLIP's last layer; for comparing two pictures it makes little difference.
    """

    def __init__(self, hef_path: str, timeout_ms: int = 1000, projection: Optional[str] = None,
                 network: Optional[HailoNetwork] = None):
        import cv2                                   # only needed here
        self._cv2 = cv2
        self.net = network or HailoNetwork(hef_path, timeout_ms, setting="hailo.clip_model")
        self.size = (int(self.net.input_shape[1]), int(self.net.input_shape[0]))   # (width, height)
        self.projection = np.load(projection) if projection else None

    def encode(self, crop_bgr: np.ndarray) -> np.ndarray:
        img = self._cv2.resize(crop_bgr, self.size, interpolation=self._cv2.INTER_AREA)
        out = self.net.run(to_rgb(img))
        vec = np.asarray(next(iter(out.values())), dtype=np.float32).ravel()
        if self.projection is not None:
            vec = vec @ self.projection
        return vec


class HailoDepth:
    """A depth network on the chip: larger numbers are nearer, in no unit at all (obstacles.Sight makes metres of them).

    Written for scdepthv3 from Hailo's model zoo, which puts out the number before its last step (a sigmoid).
    The follow loop never waits for it: start() hands a picture over, and ready() gives the answer a picture or two later.
    """
    ROWS, COLS = 64, 80
    LATE_S = 1.0

    def __init__(self, hef_path: str, network: Optional[HailoNetwork] = None):
        import cv2
        self._cv2 = cv2
        self.net = network or HailoNetwork(hef_path, setting="obstacles.model")
        h, w = self.net.input_shape[:2]
        if h % self.ROWS or w % self.COLS:
            raise ValueError(f"obstacles.model: a {w} x {h} network does not fit, scdepthv3 is 320 x 256")
        self.size = (int(w), int(h))
        self._answer = None
        self._since: Optional[float] = None
        self._busy = False                  # the chip has a picture of ours, perhaps one that was given up on
        self._turn = 0                      # so that an answer that was given up on is not taken for a new one

    def start(self, frame_bgr: np.ndarray):
        if self._busy:                      # never a second one behind it: the queue on the chip could fill up and block
            raise ChipError("the depth network is stuck on an earlier picture")
        # halving with INTER_LINEAR averages neighbours too, in a tenth of the time of INTER_AREA
        small = self._cv2.resize(frame_bgr, self.size, interpolation=self._cv2.INTER_LINEAR)
        self._turn += 1
        turn, self._answer, self._since = self._turn, None, time.monotonic()

        def done(answers, error):
            self._busy = False
            if turn == self._turn:
                self._answer = (answers, error)
        self._busy = True
        try:
            self.net.begin(self._cv2.cvtColor(small, self._cv2.COLOR_BGR2RGB), done)
        except ChipError:
            self._since, self._busy = None, False
            raise

    def ready(self) -> Optional[np.ndarray]:
        """The answer, once, averaged down to 64 x 80; None while there is none. ChipError when it failed."""
        if self._since is None:
            return None
        if self._answer is None:
            if time.monotonic() - self._since > self.LATE_S:
                self._since = None
                self._turn += 1
                raise ChipError("no answer from the depth network")
            return None
        (answers, error), self._answer, self._since = self._answer, None, None
        if error is not None:
            raise ChipError(f"the depth network: {error}")
        out = next(iter(answers.values())).reshape(self.size[1], self.size[0])
        out = out.reshape(self.ROWS, self.size[1] // self.ROWS, self.COLS, self.size[0] // self.COLS).mean((1, 3))
        return 10.0 / (1.0 + np.exp(-np.clip(out, -30.0, 30.0))) + 0.009

    def close(self):
        self._turn += 1
        if hasattr(self.net, "wait"):
            self.net.wait(1000)             # release_vdevice closes the network itself


class ReidEncoder(ClipEncoder):
    """A person re-identification network on the chip (osnet_x1_0, repvgg_a0_person_reid_512): crop in, vector out.

    Hailo's builds of both take plain R, G, B bytes at 128 x 256 and do the scaling of the colours on the chip.
    YOLO goes first when both are waiting. A crop already running is not stopped for it.
    run() lets go of Python's global lock while it waits (HailoRT 5.1.1), so a thread can call this.
    """

    PRIORITY = 15                                    # one below normal

    def __init__(self, hef_path: str, timeout_ms: int = 1000, network: Optional[HailoNetwork] = None):
        super().__init__(hef_path, timeout_ms, network=network or HailoNetwork(
            hef_path, timeout_ms, setting="hailo.reid_model", priority=self.PRIORITY))

    def encode(self, crop_bgr: np.ndarray) -> np.ndarray:
        from .reid import even_out
        return super().encode(even_out(self._cv2.resize(crop_bgr, self.size, interpolation=self._cv2.INTER_AREA)))


class HailoVlm:
    """A vision-language model on the chip (for example Qwen2-VL-2B-Instruct for the Hailo-10H).

    `generate(image_rgb, prompt)` asks one question about one picture and returns the reply as
    text. It takes seconds, so judge.AsyncJudge only ever calls it from a background thread.
    Each question starts from a clean slate: nothing is remembered between questions.
    """

    def __init__(self, hef_path: str, max_tokens: int = 8):
        hef_path = check_hef(hef_path, "hailo.vlm_model")
        _hailo()
        from hailo_platform.genai import VLM
        import cv2
        self._cv2 = cv2
        self.max_tokens = max_tokens
        self.vlm = VLM(shared_vdevice(), hef_path)
        _register(self)
        shape = None
        if hasattr(self.vlm, "input_frame_shape"):
            try:
                shape = tuple(self.vlm.input_frame_shape())
            except Exception:
                shape = None
        self.size = (int(shape[1]), int(shape[0])) if shape and len(shape) >= 2 else (336, 336)

    def generate(self, image_rgb: np.ndarray, prompt: str) -> str:
        img = self._cv2.resize(image_rgb, self.size, interpolation=self._cv2.INTER_AREA).astype(np.uint8)
        messages = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": prompt}]}]
        try:
            reply = self._ask(messages, img)
        finally:
            try:
                self.vlm.clear_context()          # the next question must not see this one
            except Exception:
                pass
        return str(reply).split("<|im_end|>")[0].strip()

    def _ask(self, messages, img, timeout_s: float = 5.0) -> str:
        """The reply, fetched in short reads. HailoRT (5.1.1) keeps Python's global lock during every
        call here, so one long read_all would stop the follow loop until the last word."""
        from hailo_platform.pyhailort.pyhailort import HailoRTTimeout
        words, end = [], time.monotonic() + timeout_s
        with self.vlm.generate(prompt=messages, frames=[img], temperature=0.1, seed=42,
                               max_generated_tokens=self.max_tokens) as reply:
            while "GENERATING" in str(reply.generation_status):
                if time.monotonic() > end:
                    raise TimeoutError(f"the VLM did not answer within {timeout_s:.0f} s")
                try:
                    words.append(reply.read(timeout_ms=1))
                except HailoRTTimeout:
                    time.sleep(0.01)               # nothing yet: let the follow loop run
        return "".join(words)

    def close(self):
        vlm, self.vlm = self.vlm, None
        if vlm is not None:
            try:
                vlm.release()
            except Exception:
                pass

    release = close
