#!/usr/bin/env python3
"""DDM calibrator GUI. Run it, and it opens in your browser.

    python3 ddm_calibrator.py              the real board
    python3 ddm_calibrator.py --simulate   a pretend board, to look around
"""
import argparse
import http.server
import json
import os
import secrets
import sys
import tempfile
import threading
import webbrowser

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import board as board_module  # noqa: E402
from board import Board, BoardError  # noqa: E402
from results import AXES, Store  # noqa: E402
from steps import NEEDS, SKIPPABLE, STEPS, Runner  # noqa: E402


class App:
    def __init__(self, folder, opener=None, simulated=None):
        self.simulated = simulated
        self.token = secrets.token_urlsafe(24)
        self.board = Board(opener)
        self.store = Store(folder)
        self.runner = Runner(self.board, self.store)
        self.folder = folder

    def state(self, since):
        b, r = self.board, self.runner
        count, log = b.log_count, list(b.log)
        new = min(max(count - since, 0), len(log))
        return {
            "connected": b.connected, "boot_mode": not b.connected and not self.simulated and board_module.in_boot_mode(),
            "simulated": bool(self.simulated), "running": r.running, "progress": r.progress, "live": r.live,
            "axes": self.store.axes, "missing": {a: self.store.missing(a) for a in AXES},
            "log": log[len(log) - new:], "log_count": count,
        }

    def post(self, action, p):
        if action == "stop":
            self.runner.stop()
            return {}
        if action == "power" and self.simulated:
            threading.Thread(target=self.simulated.power_cycle, daemon=True).start()
            return {}
        if action == "export":
            ready, files = self.store.export()
            if not ready:
                raise BoardError("Neither axis is finished yet.")
            return {"folder": self.folder, "files": files, "ready": ready}
        if p.get("axis") not in AXES:
            raise BoardError("Unknown axis.")
        if action == "start":
            self.runner.start(p["axis"], p.get("step"), p.get("params") or {})
            return {}
        if action == "skip":
            self.runner.skip(p["axis"], p.get("step"))
            return {}
        raise BoardError("Unknown action.")


def make_server(app, port):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, code, body, kind="application/json"):
            data = body.encode() if isinstance(body, str) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            self.wfile.write(data)

        def allowed(self, need_token):
            # Other web pages must not be able to reach the motor through here.
            host = self.headers.get("Host", "")
            if host not in (f"127.0.0.1:{self.server.server_port}", f"localhost:{self.server.server_port}"):
                return False
            return not need_token or secrets.compare_digest(self.headers.get("X-Token", ""), app.token)

        def do_GET(self):
            path, _, query = self.path.partition("?")
            if path == "/" and self.allowed(False):
                with open(os.path.join(HERE, "index.html"), encoding="utf-8") as f:
                    page = f.read()
                setup = {"token": app.token, "axes": AXES, "needs": NEEDS, "skippable": sorted(SKIPPABLE), "steps": [
                    dict(zip(("id", "title", "moves", "what", "before"), s)) for s in STEPS]}
                self.reply(200, page.replace("/*SETUP*/null", json.dumps(setup).replace("<", "\\u003c")), "text/html")
            elif path == "/api/state" and self.allowed(True):
                since = query.partition("since=")[2]
                self.reply(200, app.state(int(since) if since.isdigit() else 0))
            else:
                self.reply(404, {"error": "Not found."})

        def do_POST(self):
            if not self.allowed(True):
                return self.reply(403, {"error": "Reload the page."})
            try:
                n = int(self.headers.get("Content-Length") or 0)
                if n > 100_000:
                    raise ValueError
                p = json.loads(self.rfile.read(n) or b"{}")
                if not isinstance(p, dict):
                    raise ValueError
            except ValueError:
                return self.reply(400, {"error": "Bad request."})
            try:
                self.reply(200, app.post(self.path.removeprefix("/api/"), p))
            except BoardError as e:
                self.reply(409, {"error": str(e)})

    class Server(http.server.ThreadingHTTPServer):
        daemon_threads = True
    return Server(("127.0.0.1", port), Handler)


def main():
    ap = argparse.ArgumentParser(description="DDM calibrator GUI")
    ap.add_argument("--simulate", action="store_true", help="use a pretend board")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--results", help="folder for results (default: results next to this program)")
    ap.add_argument("--no-browser", action="store_true")
    a = ap.parse_args()
    sim = opener = None
    folder = a.results or os.path.join(HERE, "results")
    if a.simulate:
        from sim import SimBoard
        sim = SimBoard(speed=8)
        opener = sim.open
        folder = a.results or tempfile.mkdtemp(prefix="ddm-simulated-")
    app = App(folder, opener, sim)
    server = make_server(app, a.port)
    url = f"http://127.0.0.1:{server.server_port}/"
    print(f"DDM calibrator{' (simulated board)' if sim else ''}: {url}\nResults: {folder}\nPress Ctrl+C to quit.", flush=True)
    if not a.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            app.runner.stop()   # never leave the motor running
        except BoardError:
            pass


if __name__ == "__main__":
    main()
