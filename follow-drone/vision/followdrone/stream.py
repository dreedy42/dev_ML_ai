"""Watch the run live in a browser on the same network: the picture, the tracking and the numbers.

For the bench. The app refuses --stream together with --live, so nothing is streamed while the code flies.

The follow loop only leaves the newest picture and its numbers here, and only while somebody is
watching. Turning the picture into a JPEG and sending it happens in the viewers' own threads, and the
boxes are drawn by the browser, so a slow network drops pictures instead of slowing the loop.
Requests from outside private (home network) addresses are refused.

    /         the page (web/live.html)
    /live     what the page reads: for every picture two lengths (4 bytes each, big-endian), then the
              numbers as JSON, then the JPEG. They travel together, so a box always sits on the
              picture it was found in.
    /stream   the bare picture as MJPEG, for anything else that can show one
"""
from __future__ import annotations

import ipaddress
import json
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2

WEB = Path(__file__).with_name("web")
FILES = {"/": ("live.html", "text/html; charset=utf-8"), "/archivo.woff2": ("archivo.woff2", "font/woff2")}


class LiveView:
    def __init__(self, port: int = 8080, fps: float = 15.0, quality: int = 70, host: str = "0.0.0.0"):
        self.period = 1.0 / fps
        self.quality = quality
        self.viewers = 0
        self.frame = None
        self.state = {}
        self.number = 0
        self.closing = False
        self.t_shown = -1e9
        self.new = threading.Condition()
        self.encoding = threading.Lock()
        self.encoded = (0, b"")                     # the newest JPEG and its number, shared by all viewers
        view = self

        class Handler(BaseHTTPRequestHandler):
            timeout = 10                            # a viewer that vanished does not hold its thread

            def do_GET(self):
                path = self.path.split("?")[0]
                if not ipaddress.ip_address(self.client_address[0]).is_private:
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

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def wants_frame(self) -> bool:
        """True when somebody is watching and the next picture is due."""
        return self.viewers > 0 and time.monotonic() - self.t_shown >= self.period

    def show(self, frame, state: dict = None):
        """Leave a picture and its numbers (telemetry.live_state) for the viewers. Copies the picture."""
        frame = frame.copy()
        with self.new:
            self.frame, self.state = frame, state or {}
            self.number += 1
            self.t_shown = time.monotonic()
            self.new.notify_all()

    @staticmethod
    def _with_numbers(jpeg: bytes, state: dict) -> bytes:
        numbers = json.dumps(state, separators=(",", ":")).encode()
        return struct.pack(">II", len(numbers), len(jpeg)) + numbers + jpeg

    @staticmethod
    def _mjpeg(jpeg: bytes, state: dict) -> bytes:
        return b"--picture\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n%s\r\n" % (len(jpeg), jpeg)

    def _jpeg(self, frame, number: int) -> bytes:
        """The picture as JPEG. A second viewer gets the one already made for the first."""
        with self.encoding:
            if self.encoded[0] != number:
                ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                self.encoded = (number, jpeg.tobytes() if ok else b"")
            return self.encoded[1]

    def _send_pictures(self, request, kind: str, pack):
        with self.new:
            self.viewers += 1
        try:
            request.send_response(200)
            request.send_header("Content-Type", kind)
            request.send_header("Cache-Control", "no-store")
            request.end_headers()
            last = 0
            while True:
                with self.new:
                    self.new.wait_for(lambda: self.closing or self.number > last)
                    if self.closing:
                        return
                    frame, state, last = self.frame, self.state, self.number
                jpeg = self._jpeg(frame, last)
                if jpeg:
                    request.wfile.write(pack(jpeg, state))
        except OSError:
            pass                                    # the viewer closed the page
        finally:
            with self.new:
                self.viewers -= 1

    def close(self):
        with self.new:
            self.closing = True
            self.new.notify_all()
        self.server.shutdown()
        self.server.server_close()
