"""Take the README's two pictures of the 3D viewer: ../docs/images/render.png and viewer_exploded.png.

Run share_viewer.py first. Uses Edge, Chrome or Chromium without opening a window; set BROWSER to use another copy.
"""
import os
import pathlib
import shutil
import subprocess
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
VIEWER = HERE / "viewer" / "FollowDrone_v6_3D_viewer.html"
OUT = HERE.parent / "docs" / "images"
STOP = 'var b = document.getElementById("spin"); if (b.getAttribute("aria-pressed") === "true") b.click();'
# picture name: (window size, pixels per point, page styles, what to set before the picture is taken)
SHOTS = {
    "render": ((1200, 750), 2, "body { background: #e9e8ee !important; } .panel, #hint, #tip { display: none !important; }",
               STOP + "__viewer.view.theta = 0.74; __viewer.view.phi = 1.16; __viewer.view.radius = 640;"),
    "viewer_exploded": ((1440, 900), 1, "", STOP + '__viewer.view.radius = 900; document.getElementById("explode").value = 1;'),
}


def browser():
    names = [os.environ.get("BROWSER"), "msedge", "google-chrome", "chromium", "chromium-browser", "chrome"]
    paths = [os.path.join(os.environ.get(v, ""), p) for v in ("ProgramFiles", "ProgramFiles(x86)")
             for p in (r"Google\Chrome\Application\chrome.exe", r"Microsoft\Edge\Application\msedge.exe")]
    paths += ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"]
    for c in [shutil.which(n) for n in names if n] + paths:
        if c and os.path.exists(c):
            return c
    raise SystemExit("no Edge, Chrome or Chromium found; set BROWSER to its path")


page = VIEWER.read_text(encoding="utf-8")
exe = browser()
with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
    for name, ((w, h), scale, css, js) in SHOTS.items():
        extra = f'<style>{css}</style><script>window.addEventListener("load", function () {{ {js} }});</script></body>'
        head, tail = page.rsplit("</body>", 1)
        f = pathlib.Path(tmp) / f"{name}.html"
        f.write_text(head + extra + tail, encoding="utf-8")
        png = OUT / f"{name}.png"
        before = png.stat().st_mtime_ns if png.exists() else 0
        subprocess.run([exe, "--headless=new", "--no-first-run", f"--user-data-dir={tmp}/{name}_profile", "--hide-scrollbars",
                        f"--force-device-scale-factor={scale}", f"--window-size={w},{h}", "--virtual-time-budget=9000",
                        f"--screenshot={png}", f.as_uri()], check=True, capture_output=True, timeout=120)
        assert png.exists() and png.stat().st_mtime_ns != before, f"{name}: the browser saved no picture"
        print(png.name, "saved")
