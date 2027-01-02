"""Watch the run live in a browser on the same network: the picture, the tracking and the numbers.

With --stream this runs inside the follow program, for the bench: the app refuses it together with --live, because
its threads share the follow loop's Python. In flight the page is a separate program instead (page.py).

The follow loop only leaves the newest picture and its numbers here, and only while somebody is
watching. Turning the picture into a JPEG and sending it happens in the viewers' own threads, and the
boxes are drawn by the browser, so a slow network drops pictures instead of slowing the loop. A viewer
whose network cannot keep up gets smaller pictures (LEVELS), and on a weak signal (the yard, far from the
router) fewer of them too, so that what arrives is still recent.
Requests from outside private (home network) addresses are refused.

    /         the page (web/live.html)
    /live     what the page reads: for every picture two lengths (4 bytes each, big-endian), then the
              numbers as JSON, then the JPEG. They travel together, so a box always sits on the
              picture it was found in.
    /stream   the bare picture as MJPEG, for anything else that can show one
    /say      the other way: a correction or a note for the follow program (say.py), from a device that has the code
"""
from __future__ import annotations

import ipaddress
import json
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2

try:
    import fcntl
    import termios
except ImportError:
    fcntl = termios = None

from .say import MOST_BYTES, Code, Slot, clean

WEB = Path(__file__).with_name("web")
FILES = {"/": ("live.html", "text/html; charset=utf-8"), "/jetbrains-mono.woff2": ("jetbrains-mono.woff2", "font/woff2")}


# size, JPEG quality and the most pictures a second, best first. The last ones are for a weak signal:
# a few recent pictures beat a full rate that arrives seconds late, or freezes while Wi-Fi resends
LEVELS = [(1.0, 80, None), (1.0, 60, None), (0.75, 60, None), (0.5, 60, None), (0.5, 45, 15.0), (0.5, 35, 8.0),
          (0.35, 30, 4.0)]
FIRST_LEVEL = 4         # a new viewer starts small: one big picture can hold up a weak link for many seconds
SEND_LIMIT_S = 10.0     # a viewer that takes nothing for this long is gone


def level_period(level: int, period: float) -> float:
    """The least time between two pictures at this level."""
    cap = LEVELS[level][2]
    return max(period, 1.0 / cap) if cap else period


def send_buffer(jpeg_bytes: int) -> int:
    """Room for about two pictures in the network's queue: any more would only be old when they arrive."""
    return max(8 * 1024, min(2 * jpeg_bytes, 128 * 1024))


def unsent(connection) -> int:
    """Bytes the viewer has not confirmed yet. Written is not arrived: they can sit in the network's queue for seconds."""
    if fcntl is None:
        return 0                                # Windows, for the bench: the short queue has to do
    return struct.unpack("i", fcntl.ioctl(connection, termios.TIOCOUTQ, b"\0" * 4))[0]


class Pace:
    """Picks a viewer's level from how long its pictures take to send."""

    def __init__(self, period: float, now: float, level: int = 0):
        self.period = period
        self.level = level
        self.slow = 0.0                             # smoothed share of the time that sending takes; 1 is all of it
        self.wait = 1.0                             # seconds of easy sending before a better picture is tried
        self.since = now

    def sent(self, took: float, now: float):
        self.slow += 0.15 * (min(took / level_period(self.level, self.period), 3.0) - self.slow)
        if self.slow > 0.8:
            if self.level < len(LEVELS) - 1:
                self.level += 1 if took < 1.0 else 2
                self.level = min(self.level, len(LEVELS) - 1)
                if LEVELS[self.level][2] is None:   # the weak-signal levels add no wait: it would take minutes to climb back
                    self.wait = min(2 * self.wait, 60.0)    # so that it does not hop up and down all the time
            self.slow, self.since = 0.4, now
        elif self.slow > 0.4:
            self.since = now
        elif self.level and now - self.since > self.wait:
            self.level -= 1
            self.since = now


class LiveView:
    def __init__(self, port: int = 8080, fps: float = 30.0, host: str = "0.0.0.0", allow=None,
                 code: Code = None, say=None):
        """allow: the networks that may watch, e.g. ["192.168.1.0/24"]; left out, every private address.
        code: what a device must know to send corrections; left out, nobody can.
        say: takes one of those to the follow program and returns its answer; left out, answer() picks it up here."""
        self.allow = [ipaddress.ip_network(n) for n in allow or []]
        self.code = code
        self.slot = Slot()
        self.say = say or self.slot.say
        self.answer = self.slot.answer
        self.period = 1.0 / fps
        self.viewers = 0
        self.frame = None
        self.state = {}
        self.number = 0
        self.closing = False
        self.t_asked = -1e9
        self.new = threading.Condition()
        self.encoding = threading.Lock()
        self.encoded = (0, None, {})                # the newest picture: number, picture, its JPEG at each level in use
        view = self

        class Handler(BaseHTTPRequestHandler):
            timeout = SEND_LIMIT_S                  # a viewer that vanished does not hold its thread

            def do_GET(self):
                path = self.path.split("?")[0]
                if not view.may_watch(self.client_address[0]):
                    self.send_error(403)
                elif path == "/live":
                    view._send_pictures(self, "application/octet-stream", view._with_numbers)
                elif path == "/stream":
                    view._send_pictures(self, "multipart/x-mixed-replace; boundary=picture", view._mjpeg)
                elif path in FILES:
                    name, kind = FILES[path]
                    body = (WEB / name).read_bytes()
                    self.send_response(200)
                    self.send_header("Content-Type", kind)
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                else:
                    self.send_error(404)

            def do_POST(self):
                if not view.may_watch(self.client_address[0]) or self.path != "/say":
                    self.close_connection = True
                    self.send_error(403)
                    return
                status, answer = view._heard(self)
                body = json.dumps(answer, separators=(",", ":")).encode()
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def may_watch(self, address: str) -> bool:
        ip = ipaddress.ip_address(address)
        return ip.is_loopback or (any(ip in n for n in self.allow) if self.allow else ip.is_private)

    def _heard(self, request):
        """Status and answer for one message. The code travels in a header, which another website cannot send along."""
        length = request.headers.get("Content-Length", "")
        if not (length.isascii() and length.isdigit() and 0 < int(length) <= MOST_BYTES):
            return 413, {"ok": False, "why": "That message is too long."}
        body = request.rfile.read(int(length))
        if self.code is None:
            return 403, {"ok": False, "why": "This page only shows. It takes no corrections."}
        why = self.code.refuses(request.headers.get("X-Code", ""), request.client_address[0])
        if why:
            return 401, {"ok": False, "why": why, "code": True}
        try:
            message = clean(json.loads(body))
        except (ValueError, RecursionError):
            message = None
        if message is None:
            return 400, {"ok": False, "why": "The drone does not understand that message."}
        return 200, self.say(message)

    def wants_frame(self) -> bool:
        """True when somebody is watching and the next picture is due. Ask once per picture, then show() it.

        Due a little early: with exactly one period, a picture that comes a millisecond early is skipped,
        and a 30-a-second camera ends up shown at 15.
        """
        now = time.monotonic()
        if self.viewers == 0 or now - self.t_asked < 0.7 * self.period:
            return False
        self.t_asked = now
        return True

    def show(self, frame, state: dict = None):
        """Leave a picture and its numbers (telemetry.live_state) for the viewers.

        The picture is an array that must not change afterwards, or a camera.BigPicture still to be taken."""
        with self.new:
            self._drop()
            self.frame, self.state = frame, state or {}
            self.number += 1
            self.new.notify_all()

    def _drop(self, wait: bool = False):
        if hasattr(self.frame, "drop"):
            self.frame.drop(wait)                   # does nothing when a viewer has already taken it

    def let_go(self):
        """Hand back the camera's memory before the camera is closed."""
        with self.new:
            self._drop(wait=True)

    @staticmethod
    def _with_numbers(jpeg: bytes, state: dict) -> bytes:
        numbers = json.dumps(state, separators=(",", ":")).encode()
        return struct.pack(">II", len(numbers), len(jpeg)) + numbers + jpeg

    @staticmethod
    def _mjpeg(jpeg: bytes, state: dict) -> bytes:
        return b"--picture\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n%s\r\n" % (len(jpeg), jpeg)

    def _jpeg(self, frame, number: int, level: int = 0) -> bytes:
        """The picture as JPEG, empty when a newer one has replaced it. Viewers share the work."""
        with self.encoding:
            if self.encoded[0] < number:
                picture = frame.take() if hasattr(frame, "drop") else frame     # arrays have a take() too
                if picture is None:
                    return b""
                self.encoded = (number, picture, {})
            newest, frame, made = self.encoded
            if newest != number:
                return b""
            if level not in made:
                scale, quality, _most = LEVELS[level]
                if scale < 1.0:
                    frame = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
                made[level] = jpeg.tobytes() if ok else b""
            return made[level]

    def _send_pictures(self, request, kind: str, pack):
        with self.new:
            self.viewers += 1
            last = self.number                      # a new viewer starts with the next picture, not an old one
        try:
            request.send_response(200)
            request.send_header("Content-Type", kind)
            request.send_header("Cache-Control", "no-store")
            request.end_headers()
            # a short queue: pictures waiting in it are old by the time they are seen
            request.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 128 * 1024)
            queue = 128 * 1024
            pace = Pace(self.period, time.monotonic(), FIRST_LEVEL)
            t_sent = -1e9
            while True:
                with self.new:
                    self.new.wait_for(lambda: self.closing or self.number > last)
                    if self.closing:
                        return
                    frame, state, last = self.frame, self.state, self.number
                t_taken = time.monotonic()          # before the JPEG is made: the time that takes is no reason to skip
                if LEVELS[pace.level][2] and t_taken - t_sent < 0.9 * level_period(pace.level, self.period):
                    continue                        # a weak signal: this viewer gets fewer pictures
                jpeg = self._jpeg(frame, last, pace.level)
                if jpeg:
                    want = send_buffer(len(jpeg))
                    if abs(want - queue) > queue // 4:      # smaller pictures, a shorter queue
                        request.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, want)
                        queue = want
                    start = time.monotonic()
                    request.wfile.write(pack(jpeg, state))
                    # let it arrive before the next one, which is then a new picture and not one that waited in
                    # a queue. At full rate one may still be under way, or a long round trip would cost pictures.
                    under_way = 0 if LEVELS[pace.level][2] else len(jpeg)
                    while unsent(request.connection) > under_way:
                        if (self.closing or time.monotonic() - start > SEND_LIMIT_S
                                or request.connection.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)):
                            return                  # the page closed while this was under way, or it is gone
                        time.sleep(0.003)
                    now = time.monotonic()
                    t_sent = t_taken
                    pace.sent(now - start, now)
        except OSError:
            pass                                    # the viewer closed the page
        finally:
            with self.new:
                self.viewers -= 1
                if self.viewers == 0:
                    self._drop()                    # the camera gets its memory back

    def close(self):
        with self.new:
            self.closing = True
            self.new.notify_all()
        self.server.shutdown()
        self.server.server_close()
