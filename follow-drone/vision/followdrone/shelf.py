"""Where the follow program leaves pictures for the live page while it flies, and who may have the camera.

The page (page.py) is a program of its own, and this piece of shared memory is all that joins the two. The follow
loop copies its newest picture here, only while the page says that somebody is watching, and goes on. It never
waits: there is no lock, no thread and no network on its side. The page can be slow, hang or crash without the
follow program noticing.

Two places take turns, so the page reads one while the next picture goes into the other. The number of the newest
picture is written last. A reader that finds it changed while copying throws the copy away.

What somebody says on the page (say.py) comes back the same way, one message at a time. The follow loop looks at one
number per picture, and the page is the one that waits for the answer.
"""
from __future__ import annotations

import fcntl
import json
import mmap
import os
import signal
import threading
import time
from pathlib import Path

import numpy as np

from .say import FRESH_S, NO_ANSWER, WAIT_S, answer_to

# Made by the page's service, in memory. Not /dev/shm: a user's files there are deleted when they log out.
FOLDER = "/run/followdrone"
MOST_PICTURE, MOST_NUMBERS = 1280 * 960 * 3, 64 * 1024
HEAD = 128
MOST_SAID = 4096
SIZE = HEAD + 2 * (MOST_PICTURE + MOST_NUMBERS + MOST_SAID)
FPS = 15.0                      # enough to watch, and half the copying and Wi-Fi traffic of the full rate
WATCHED_S = 1.0                 # the page repeats this often enough that somebody is watching


def folder() -> Path:
    return Path(os.environ.get("FOLLOWDRONE_SHARED", FOLDER))


class Shelf:
    def __init__(self):
        fd = os.open(folder() / "picture", os.O_RDWR | os.O_CREAT, 0o600)
        try:
            # really reserve the memory: running out later, on a write, would kill the program
            os.posix_fallocate(fd, 0, SIZE)
            self.map = mmap.mmap(fd, SIZE)
        finally:
            os.close(fd)
        whole = np.frombuffer(self.map, np.uint8)
        self.newest = whole[0:8].view(np.uint64)            # number of the newest picture
        self.asked = whole[8:16].view(np.float64)           # when the page last said that somebody is watching
        self.sizes = whole[16:64].view(np.uint64).reshape(2, 3)     # width, height, bytes of numbers
        self.numbers = whole[HEAD:HEAD + 2 * MOST_NUMBERS].reshape(2, MOST_NUMBERS)
        self.pictures = whole[HEAD + 2 * MOST_NUMBERS:SIZE - 2 * MOST_SAID].reshape(2, MOST_PICTURE)
        # a message and its answer: the number of each is written last, and the answer gets the number of its message
        self.said = whole[64:80].view(np.uint64)            # the newest message, the newest answer
        self.said_bytes = whole[80:96].view(np.uint64)
        self.said_at = whole[96:104].view(np.float64)
        self.words = whole[SIZE - 2 * MOST_SAID:].reshape(2, MOST_SAID)
        self.heard = int(self.said[0])                      # what was said before this program started is not for it
        self.one = threading.Lock()
        self.t_put = -1e9
        self.failed = False

    # the side with the camera
    def watched(self, within_s: float = WATCHED_S) -> bool:
        return 0 <= time.monotonic() - self.asked[0] < within_s

    def due(self) -> bool:
        """Somebody is watching and it is time for the next picture."""
        return self.watched() and time.monotonic() - self.t_put > 0.7 / FPS

    def rest(self, seconds: float = 5.0):
        """Something went wrong: no pictures for a while."""
        self.t_put = time.monotonic() + seconds

    def put(self, frame, state: dict):
        self.t_put = time.monotonic()
        text = json.dumps(state, separators=(",", ":")).encode()
        h, w = frame.shape[:2]
        if frame.size > MOST_PICTURE or len(text) > MOST_NUMBERS:
            raise ValueError(f"a picture of {w} x {h} with {len(text)} bytes of numbers does not fit")
        number = int(self.newest[0]) + 1
        at = number % 2
        np.copyto(self.pictures[at, :frame.size].reshape(h, w, 3), frame)
        self.numbers[at, :len(text)] = np.frombuffer(text, np.uint8)
        self.sizes[at] = w, h, len(text)
        self.newest[0] = number

    def answer(self, handle):
        """Let handle(message) answer what was said on the page, if anything was. Once per picture."""
        number = int(self.said[0])
        if number == self.heard:
            return
        self.heard = number
        if not 0 <= time.monotonic() - self.said_at[0] < FRESH_S:
            return                                          # the page has given up on it, or is about to
        try:
            message = json.loads(self.words[0, :min(int(self.said_bytes[0]), MOST_SAID)].tobytes())
        except ValueError:
            return
        text = json.dumps(answer_to(message, handle), separators=(",", ":"), default=str).encode()
        if len(text) <= MOST_SAID:
            self._write(1, text, number)

    def _write(self, which: int, text: bytes, number: int):
        self.words[which, :len(text)] = np.frombuffer(text, np.uint8)
        self.said_bytes[which] = len(text)
        self.said[which] = number

    # the page's side
    def say(self, message: dict) -> dict:
        """Take a message to the follow program and wait for its answer."""
        with self.one:
            number = int(self.said[0]) + 1
            self.said_at[0] = time.monotonic()
            self._write(0, json.dumps(message, separators=(",", ":")).encode(), number)
            end = time.monotonic() + WAIT_S
            while time.monotonic() < end:
                if int(self.said[1]) == number:
                    try:
                        return json.loads(self.words[1, :min(int(self.said_bytes[1]), MOST_SAID)].tobytes())
                    except ValueError:
                        break
                time.sleep(0.01)
            return NO_ANSWER

    def ask(self):
        self.asked[0] = time.monotonic()

    def get(self, last: int):
        """(number, picture, numbers) when there is a newer one than last, else None."""
        number = int(self.newest[0])
        if number == last or number == 0:
            return None
        at = number % 2
        w, h, n = (int(v) for v in self.sizes[at])
        if w * h * 3 > MOST_PICTURE or n > MOST_NUMBERS:
            return None
        picture = self.pictures[at, :w * h * 3].reshape(h, w, 3).copy()
        text = self.numbers[at, :n].tobytes()
        if int(self.newest[0]) != number:
            return None                                     # a newer one is on its way: take that
        try:
            return number, picture, json.loads(text)
        except ValueError:
            return None


def _gone(pid: int) -> bool:
    try:
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] == "Z"
    except (OSError, IndexError):
        return True


def _looking(pid: int) -> bool:
    """Really the page's second process, and not something else that has got the same number since."""
    try:
        return b"--look" in Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
    except OSError:
        return False


class CameraClaim:
    """Only one program can have the camera. The page's own look through it (page.look) always gives way."""

    def __init__(self):
        self.fd = os.open(folder() / "camera", os.O_RDWR | os.O_CREAT, 0o600)

    def _lock(self) -> bool:
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return True
        except OSError:
            return False

    def free(self) -> bool:
        """True when nobody has the camera."""
        if self._lock():
            fcntl.flock(self.fd, fcntl.LOCK_UN)
            return True
        return False

    def borrow(self) -> bool:
        """For looking only: take the camera if nobody has it, and say who to ask for it back."""
        if not self._lock():
            return False
        os.ftruncate(self.fd, 0)
        os.pwrite(self.fd, str(os.getpid()).encode(), 0)
        return True

    def take(self, polite_s: float = 1.5, most_s: float = 3.0) -> bool:
        """For following: end whoever is only looking, and wait until the camera is really free. Never longer than most_s."""
        start, asked, killed, pid = time.monotonic(), None, None, None
        while not (self._lock() and (pid is None or _gone(pid))):
            waited = time.monotonic() - start
            if waited > most_s:
                return False
            text = os.pread(self.fd, 20, 0)                 # empty while another follow run has the camera
            if text.isdigit() and _looking(int(text)):
                pid = int(text)
            try:
                if pid is not None and pid != asked:
                    os.kill(pid, signal.SIGTERM)
                    asked = pid
                elif pid is not None and waited > polite_s and pid != killed:
                    os.kill(pid, signal.SIGKILL)
                    killed = pid
            except ProcessLookupError:
                pass
            time.sleep(0.02)
        os.ftruncate(self.fd, 0)
        return True

    def close(self):
        os.close(self.fd)
