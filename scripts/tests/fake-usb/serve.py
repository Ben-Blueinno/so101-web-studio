"""Dedicated loopback QA surface. Run this file from any directory."""
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parents[3]
HOST, PORT = "127.0.0.1", 8784
PANEL = """
<section id="fake-usb-panel" aria-label="FAKE USB test bench" style="padding:10px 18px;background:#fff3b4;color:#272210">
  <strong>FAKE USB</strong> · Simulated servo registers
  <label>Case <select id="fake-case">
    <option value="ordinary">Short ordinary route</option><option value="midpoint">Already open</option>
    <option value="contact">Recorded bench contact</option><option value="latest">Latest supported read</option>
    <option value="deep">Deep contact refusal</option><option value="stalled">Recovery tracking failure</option>
    <option value="missing">Missing calibration</option>
  </select></label>
  <button type="button" id="fake-reset">Reset case</button>
  <label>USB adapter for next connection <select id="fake-adapter">
    <option value="A">Adapter A</option><option value="B">Adapter B</option>
  </select></label>
  <output id="fake-counts" aria-live="off">Loading registers…</output>
  <fieldset>
    <legend>Simulate positioning the selected arm by hand</legend>
    <button type="button" id="fake-pose-low" disabled>Low</button>
    <button type="button" id="fake-pose-midpoint" disabled>Midpoint</button>
    <button type="button" id="fake-pose-high" disabled>High</button>
    <span>Available while all six torque bits are off.</span>
    <output id="fake-manual-status"></output>
  </fieldset>
  <details><summary>Measured ticks and goal registers</summary><pre id="fake-measurement"></pre></details>
</section>
<script src="/scripts/tests/fake-usb/port.js"></script><script src="/scripts/tests/fake-usb/boot.js"></script>
"""


class FakeStudio(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(ROOT), **kwargs)

    def end_headers(self):
        self.send_header("Permissions-Policy", "serial=(), usb=(), hid=(), bluetooth=()")
        self.send_header("Content-Security-Policy", "connect-src 'self' https://cdn.jsdelivr.net; frame-ancestors 'none'")
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def do_GET(self):
        if self.headers.get("Host") != f"{HOST}:{PORT}":
            self.send_error(403)
            return
        url_path = urlsplit(self.path).path
        if url_path in ("/", "/index.html"):
            html = (ROOT / "index.html").read_text()
            page = html.replace('<main id="studio">', PANEL + '<main id="studio">', 1).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(page)))
            self.end_headers()
            self.wfile.write(page)
            return
        # No alternate HTML entry, external bridge, directory listing or
        # worktree metadata on this QA origin.
        resource = Path(self.translate_path(self.path)).resolve()
        if not resource.is_relative_to(ROOT) or not resource.is_file() or resource.suffix not in {
            ".css", ".js", ".json", ".txt", ".py", ".svg", ".png", ".wasm",
        } or any(part.startswith(".") for part in resource.relative_to(ROOT).parts):
            self.send_error(404)
            return
        super().do_GET()


if __name__ == "__main__":
    with ThreadingHTTPServer((HOST, PORT), FakeStudio) as server:
        print(f"FAKE USB Studio · http://{HOST}:{PORT}/", flush=True)
        server.serve_forever()
