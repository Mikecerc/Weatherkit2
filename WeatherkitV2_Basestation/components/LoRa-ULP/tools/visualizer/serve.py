"""Build and replay the host tests. Run from any working directory."""
import argparse
import json
import os
import shutil
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import subprocess
import tempfile
import threading
from urllib.parse import urlsplit
import webbrowser

UI = Path(__file__).resolve().parent
ROOT = UI.parents[1]
ASSETS = {"index.html": "text/html", "panel.css": "text/css",
          "panel.js": "text/javascript"}


class Runner:
    def __init__(self, build):
        self.build = build
        self.traces = build / "traces"
        self.lock = threading.Lock()
        self.publish_lock = threading.Lock()

    def run(self):
        with self.lock:
            log = []
            def execute(args):
                run = subprocess.run(args, capture_output=True, text=True, errors="replace")
                log.append(run.stdout + run.stderr)
                return run.returncode

            for args in (["cmake", "-S", ROOT, "-B", self.build, "-DLORA_ULP_BUILD_TESTS=ON"],
                         ["cmake", "--build", self.build, "--config", "Debug", "--target", "lora_ulp_tests"]):
                if execute(args):
                    raise RuntimeError("\n".join(log))
            candidates = [self.build / "tests" / config / ("lora_ulp_tests" + suffix)
                          for config in ("Debug", "") for suffix in (".exe", "")]
            exe = next((p for p in candidates if p.is_file()), None)
            if exe is None:
                raise RuntimeError("Missing host test executable")
            with tempfile.TemporaryDirectory(dir=self.build) as temp:
                output = Path(temp)
                status = execute([exe, "--trace-out", output])
                summary = output / "summary.json"
                if status not in (0, 1) or not summary.exists():
                    raise RuntimeError("\n".join(log))
                result = json.loads(summary.read_bytes())
                if status:
                    result["diagnostics"] = log[-1]
                    summary.write_text(json.dumps(result), encoding="utf-8")
                self.traces.mkdir(exist_ok=True)
                with self.publish_lock:
                    for case in result["tests"]:
                        name = case["trace_file"]
                        (output / name).replace(self.traces / name)
                    summary.replace(self.traces / summary.name)
                return result

    def read(self, name):
        with self.publish_lock:
            manifest = self.traces / "summary.json"
            if name == "summary.json":
                return manifest.read_bytes()
            if name not in {c["trace_file"] for c in json.loads(manifest.read_bytes())["tests"]}:
                raise FileNotFoundError(name)
            return (self.traces / name).read_bytes()


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, body, kind="application/json"):
        self.send_response(status)
        self.send_header("Content-Type", kind + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = urlsplit(self.path).path
        name = "index.html" if path == "/" else path[1:]
        try:
            if name in ASSETS:
                self.reply(200, (UI / name).read_bytes(), ASSETS[name])
            elif path == "/api/summary":
                self.reply(200, self.server.runner.read("summary.json"))
            elif path.startswith("/api/trace/"):
                self.reply(200, self.server.runner.read(path[len("/api/trace/"):]))
            else:
                self.send_error(404)
        except FileNotFoundError:
            self.reply(404, b'{"error":"Trace unavailable. Run the tests to generate it."}')

    def do_POST(self):
        if self.path != "/api/rerun":
            return self.send_error(404)
        origin = self.headers.get("Origin")
        if origin and origin != "http://" + self.headers.get("Host", ""):
            return self.send_error(403)
        try:
            result = self.server.runner.run()
            self.reply(200, json.dumps(result).encode())
        except (RuntimeError, OSError, ValueError) as exc:
            self.reply(500, json.dumps({"error": str(exc)}).encode())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--build-dir", type=Path, default=ROOT / "build-visualizer")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--skip-run", action="store_true")
    args = parser.parse_args()
    runner = Runner(args.build_dir.resolve())
    if not args.skip_run:
        try:
            runner.run()
        except (RuntimeError, OSError, ValueError) as exc:
            print(exc, flush=True)
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.runner = runner
        url = f"http://127.0.0.1:{server.server_port}/"
        print(url, flush=True)
        if not args.no_browser:
            explorer = shutil.which("explorer.exe") if os.getenv("WSL_DISTRO_NAME") else None
            if explorer:
                subprocess.Popen([explorer, url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            else:
                webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
