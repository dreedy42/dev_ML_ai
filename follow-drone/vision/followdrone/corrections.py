"""What somebody watching tells the drone about who is who: "that is person 5, not person 1".

The live page sends small messages, and handle() answers each of them from the follow loop, in well under a millisecond:

    {"do": "correct", "track": 12, "n": 5}      n is a number somebody has, or "new"
    {"do": "undo", "id": 3}
    {"do": "follow", "n": 5, "confirmed": true}
    {"do": "note", "text": "..."}

A correction changes the number at once and moves what was learned by mistake (roster.Roster.correct). It never changes who
is followed. Only "follow" does, and that is refused with --live: the page must not be able to send the drone after
somebody else.

Every message that was carried out is a line in run_<time>.people.jsonl beside the run log, because each correction is a mistake with the
right answer next to it. There are no pictures in that file.
"""
from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Optional

NOTE = 200              # characters kept of a note
MOST_LINES = 2000       # lines in one run: the page must not be able to fill the card


class Corrections:
    def __init__(self, selector, path: Optional[Path], live: bool = False):
        self.selector, self.path, self.live = selector, path, live
        self.roster = selector.reid.roster if getattr(selector, "reid", None) is not None else None
        self.t = 0.0                            # the time of the newest picture. The loop keeps it up to date
        self.done, self.saved = {}, 0           # id -> what was corrected

    def handle(self, message: dict) -> dict:
        """The answer for the page. Never raises: a strange message must not end a flight."""
        try:
            act = {"correct": self._correct, "undo": self._undo, "follow": self._follow, "note": self._note}.get(
                message.get("do"))
            if act is None:
                return _no("the drone does not know that request")
            if self.saved >= MOST_LINES:
                return _no("too many corrections in this run")
            if self.roster is None and act != self._note:
                return _no("recognizing people is switched off")
            return act(message)
        except Exception as e:
            return _no(f"that did not work ({type(e).__name__})")

    def _correct(self, m: dict) -> dict:
        track, n = m.get("track"), m.get("n")
        if type(track) is not int or n != "new" and type(n) is not int:
            return _no("say which box and which person")
        like = self.roster.likeness(track)
        did = self.roster.correct(track, None if n == "new" else n)
        if isinstance(did, str):
            return _no(did)
        number = len(self.done) + 1
        self.done[number] = did
        out = {"id": number, "track": track, "was": did.was and did.was.number, "now": did.now.number,
               "followed": track == self.selector.locked_id}
        if not self._save("correct", **out, like=like):
            self.roster.undo(did)
            did.undone = True
            return _no("it could not be saved, so nothing was changed")
        return {"ok": True, **out}

    def _undo(self, m: dict) -> dict:
        did = self.done.get(m.get("id")) if type(m.get("id")) is int else None
        if did is None or did.undone:
            return _no("there is nothing to undo")
        if not self._save("undo", id=m["id"]):
            return _no("it could not be saved, so nothing was changed")
        self.roster.undo(did)
        did.undone = True
        return {"ok": True, "id": m["id"]}

    def _follow(self, m: dict) -> dict:
        if self.live:
            return _no("in flight only the pilot chooses who is followed")
        if m.get("confirmed") is not True:
            return _no("confirm it first")
        track = self.roster.track_of(m.get("n"))
        if track is None:
            return _no("that person is not in view, or it is not clear who it is")
        if not self._save("follow", track=track, now=m["n"]):
            return _no("it could not be saved, so nothing was changed")
        self.selector.take = track
        return {"ok": True, "track": track, "now": m["n"]}

    def _note(self, m: dict) -> dict:
        text = m.get("text")
        if not isinstance(text, str) or not text.strip():
            return _no("the note is empty")
        return {"ok": True} if self._save("note", text=text.strip()[:NOTE]) else _no("it could not be saved")

    def _save(self, what: str, **more) -> bool:
        if self.path is None:
            return False
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with open(self.path, "a", encoding="utf-8") as f:
                f.write(json.dumps({"t": round(self.t, 3), "what": what, **more}) + "\n")
        except OSError:
            return False
        self.saved += 1
        return True

    def recent(self) -> list:
        return [{"id": i, "was": d.was and d.was.number, "now": d.now.number, "undone": d.undone}
                for i, d in list(self.done.items())[-10:]]


def _no(why: str) -> dict:
    return {"ok": False, "why": why}


def file_beside(log_path: Optional[Path], directory: str) -> Path:
    """run_<time>.people.jsonl, named after the run log when there is one."""
    if log_path is not None:
        return Path(log_path).with_suffix(".people.jsonl")
    return Path(directory) / time.strftime("run_%Y%m%d_%H%M%S.people.jsonl")
