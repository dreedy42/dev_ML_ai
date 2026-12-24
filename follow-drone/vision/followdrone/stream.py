"""Watch the run live in a browser on the same network: the picture with the tracking drawn on it.

For the bench. The app refuses --stream together with --live, so nothing is streamed while the code flies.

The follow loop only leaves the newest picture here, and only while somebody is watching. Turning it
into JPEGs and sending them happens in the viewer's own thread, so a slow network drops pictures
instead of slowing the loop. Requests from outside private (home network) addresses are refused.
"""
from __future__ import annotations

import ipaddress
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

PAGE = b"""<!doctype html><title>Follow drone: live view</title>
<body style="margin:0;background:#111;text-align:center">
<img id="v" src="/stream" style="width:100%;max-width:1280px" alt="live view">
<script>v.onerror = () => setTimeout(() => { v.src = "/stream?" + Date.now() }, 1000)</script>
"""


class LiveView:
    def __init__(self, port: int = 8080, fps: float = 15.0, quality: int = 70, host: str = "0.0.0.0"):
        self.period = 1.0 / fps
        self.quality = quality
        self.viewers = 0
        self.frame = None
        self.number = 0
        self.closing = False
        self.t_shown = -1e9
        self.new = threading.Condition()
        view = self

        class Handler(BaseHTTPRequestHandler):
            timeout = 10                            # a viewer that vanished does not hold its thread

            def do_GET(self):
                if not ipaddress.ip_address(self.client_address[0]).is_private:
                    self.send_error(403)
                elif self.path.split("?")[0] == "/stream":
                    view._send_pictures(self)
                elif self.path == "/":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Content-Length", str(len(PAGE)))
                    self.end_headers()
                    self.wfile.write(PAGE)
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

    def show(self, frame):
        with self.new:
            self.frame = frame.copy()
            self.number += 1
            self.t_shown = time.monotonic()
            self.new.notify_all()

    def _send_pictures(self, request):
        with self.new:
            self.viewers += 1
        try:
            request.send_response(200)
            request.send_header("Content-Type", "multipart/x-mixed-replace; boundary=picture")
            request.send_header("Cache-Control", "no-store")
            request.end_headers()
            last = 0
            while True:
                with self.new:
                    self.new.wait_for(lambda: self.closing or self.number > last)
                    if self.closing:
                        return
                    frame, last = self.frame, self.number
                ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
                if ok:
                    request.wfile.write(b"--picture\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg))
                    request.wfile.write(jpeg.tobytes() + b"\r\n")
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
