"""What people tell the drone on the live page: corrections ("that is person 5"), and notes for later.

The page sends one small message at a time. Nothing in here can fly the drone: clean() lets four kinds of message
through, and the only one that changes who is followed needs "confirmed". What they do is up to the follow program.

Everybody on the home network can watch, but only somebody who knows the code can tell it anything.
"""
from __future__ import annotations

import hmac
import os
import secrets
import threading
import time
from pathlib import Path

MOST_BYTES = 1000               # of one message
MOST_TEXT = 200                 # letters in a note
FRESH_S = 1.0                   # the follow program ignores a message older than this: what it was about may have changed
WAIT_S = 1.5                    # and the page stops waiting for its answer after this
TRIES, LOCKED_S = 5, 60.0       # wrong codes from one device before it has to wait, and for how long

NO_ANSWER = {"ok": False, "why": "The follow program did not answer. Nothing was changed."}


def _count(value) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and 0 <= value < 10 ** 9


def clean(message) -> dict | None:
    """The message with only what belongs in it, or None when it is not one of the four."""
    if not isinstance(message, dict):
        return None
    do, n = message.get("do"), message.get("n")
    if do == "correct" and _count(message.get("track")) and (n == "new" or _count(n)):
        return {"do": do, "track": message["track"], "n": n}
    if do == "undo" and _count(message.get("id")):
        return {"do": do, "id": message["id"]}
    if do == "follow" and _count(n) and message.get("confirmed") is True:
        return {"do": do, "n": n, "confirmed": True}
    if do == "note" and isinstance(message.get("text"), str):
        text = " ".join("".join(c if c.isprintable() else " " for c in message["text"]).split())[:MOST_TEXT]
        return {"do": do, "text": text} if text else None
    return None


def answer_to(message: dict, handle) -> dict:
    """Let the follow program deal with a message. Whatever goes wrong in there must not end a flight."""
    if handle is None:
        return {"ok": False, "why": "This version of the follow program cannot take corrections or notes yet."}
    try:
        return dict(handle(message))
    except Exception as e:
        return {"ok": False, "why": f"That went wrong in the follow program ({type(e).__name__})."}


class Code:
    """Six digits, made once and kept in the user's home folder. Each device is asked for them one time."""

    def __init__(self, digits: str):
        self.digits = digits
        self.wrong = {}                 # address: wrong tries, and when the last one was
        self.lock = threading.Lock()

    @classmethod
    def kept(cls, path: Path = None) -> "Code":
        path = path or Path(os.environ.get("FOLLOWDRONE_CODE", Path.home() / ".followdrone-code"))
        try:
            digits = path.read_text().strip()
        except OSError:
            digits = ""
        if not (len(digits) == 6 and digits.isascii() and digits.isdigit()):
            digits = f"{secrets.randbelow(10 ** 6):06d}"
            path.unlink(missing_ok=True)
            with open(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as f:
                f.write(digits + "\n")
        return cls(digits)

    def refuses(self, given: str, address: str) -> str:
        """Why this device may not say anything, or nothing when it may."""
        with self.lock:
            now = time.monotonic()
            tries, last = self.wrong.get(address, (0, now))
            if now - last > LOCKED_S:
                tries = 0
            if tries >= TRIES:
                return "Too many wrong codes. Wait a minute and try again."
            if hmac.compare_digest(given.encode(), self.digits.encode()):
                self.wrong.pop(address, None)
                return ""
            if given:                   # a device that has not been asked yet sends none
                if len(self.wrong) > 200:
                    self.wrong.clear()
                self.wrong[address] = tries + 1, now
            return "That is not the code." if given else "This device needs the code first."


class Slot:
    """Holds one message until the follow loop picks it up, when page and loop are the same program (the bench)."""

    def __init__(self):
        self.one = threading.Lock()
        self.item = None                # message, when it came, its answer, and the event that says it is there

    def say(self, message: dict) -> dict:
        with self.one:
            item = self.item = [message, time.monotonic(), None, threading.Event()]
            done = item[3].wait(WAIT_S)
            self.item = None
            return item[2] if done else NO_ANSWER

    def answer(self, handle):
        item, self.item = self.item, None
        if item is not None and time.monotonic() - item[1] < FRESH_S:
            item[2] = answer_to(item[0], handle)
            item[3].set()
