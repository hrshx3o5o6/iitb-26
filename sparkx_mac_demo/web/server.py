"""Local web front end for the simulated rescue mission. Standard library only, no build step.

    ./.venv/bin/python web/server.py            # then open http://127.0.0.1:8790

Routes
  GET  /                      the page
  POST /api/start             start a mission (JSON body: seed, size, difficulty, lighting, speed)
  GET  /api/stream            Server-Sent Events: a setup message, then frames, then a done message
  GET  /api/state             current run status

Only one mission runs at a time. The simulation runs in a background thread and is paced to the requested speed.
"""
import json
import os
import queue
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)

import run_mission  # noqa: E402
from sim.world import LIGHTING, SIZES, DIFFICULTY, generate  # noqa: E402
from snapshot import build, static_setup  # noqa: E402

MODEL = os.path.join(ROOT, "models", "person_logreg.json")
RUNS = os.path.join(ROOT, "runs")
FRAME_PERIOD_S = 0.5


class Hub:
    """One mission at a time; fans messages out to every connected browser tab."""

    def __init__(self):
        self.lock = threading.Lock()
        self.subscribers = []
        self.current = None           # name of the running mission
        self.last_setup = None
        self.history = []             # messages since the start of the current mission (late joiners catch up)

    def subscribe(self):
        q = queue.Queue()
        with self.lock:
            self.subscribers.append(q)
            for msg in self.history:
                q.put(msg)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.subscribers:
                self.subscribers.remove(q)

    def publish(self, msg):
        with self.lock:
            if msg.get("type") == "setup":
                self.history = []
            self.history.append(msg)
            for q in list(self.subscribers):
                q.put(msg)

    def busy(self):
        return self.current is not None


HUB = Hub()


def _run(params):
    speed = params["speed"]
    started = time.time()
    name = run_mission.run_name(params["seed"], params["size"], params["difficulty"], params["lighting"])
    out_dir = os.path.join(RUNS, "web_" + name)
    setup_sent = {"done": False}

    def observer(snap):
        if not setup_sent["done"]:
            HUB.publish(static_setup(snap["world"]))
            setup_sent["done"] = True
        # pace to the requested speed
        delay = started + snap["t"] / speed - time.time()
        if delay > 0:
            time.sleep(min(delay, 0.5))
        HUB.publish(build(snap))

    try:
        summary = run_mission.run(params["seed"], out_dir, MODEL, params["size"], params["difficulty"],
                                  params["lighting"], observer=observer)
        sc = summary["score"]
        HUB.publish({"type": "done", "finish": sc["finish_reason"], "score": sc["total"],
                     "rescued": len(sc["rescued"]), "rejected": sc["rejected_reports"],
                     "clue_bonus": sc["clue_bonus"], "artefacts": os.path.relpath(out_dir, ROOT),
                     "map_score": sc["map_score"], "record_score": sc["semantic_score"]})
    except Exception as e:                        # shown in the page, never silently lost
        HUB.publish({"type": "error", "message": f"{type(e).__name__}: {e}"})
    finally:
        HUB.current = None


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):             # keep the terminal quiet; the page shows status
        return

    def _json(self, code, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            with open(os.path.join(HERE, "index.html"), "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/api/state":
            self._json(200, {"busy": HUB.busy(), "current": HUB.current})
        elif self.path == "/api/options":
            self._json(200, {"sizes": list(SIZES), "difficulties": list(DIFFICULTY), "lighting": list(LIGHTING)})
        elif self.path == "/api/stream":
            self._stream()
        else:
            self.send_error(404)

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        q = HUB.subscribe()
        try:
            while True:
                try:
                    msg = q.get(timeout=15)
                except queue.Empty:
                    self.wfile.write(b": keep-alive\n\n")
                    self.wfile.flush()
                    continue
                self.wfile.write(b"data: " + json.dumps(msg).encode() + b"\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            HUB.unsubscribe(q)

    def do_POST(self):
        if self.path != "/api/start":
            return self.send_error(404)
        length = int(self.headers.get("Content-Length", 0))
        try:
            body = json.loads(self.rfile.read(length) or b"{}")
            params = {"seed": int(body.get("seed", 1001)), "size": body.get("size", "small"),
                      "difficulty": body.get("difficulty", "normal"), "lighting": body.get("lighting", "smoky"),
                      "speed": max(0.5, min(60.0, float(body.get("speed", 8))))}
            if params["size"] not in SIZES or params["difficulty"] not in DIFFICULTY or params["lighting"] not in LIGHTING:
                raise ValueError("unknown size, difficulty or lighting")
            generate(params["seed"], params["size"], params["difficulty"], params["lighting"])   # fail fast
        except Exception as e:
            return self._json(400, {"error": str(e)})
        with HUB.lock:
            if HUB.current is not None:
                return self._json(409, {"error": "a mission is already running"})
            HUB.current = run_mission.run_name(params["seed"], params["size"], params["difficulty"], params["lighting"])
        threading.Thread(target=_run, args=(params,), daemon=True).start()
        self._json(200, {"started": HUB.current, "speed": params["speed"]})


def main(port=8790):
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    print(f"RESQ mission front end: http://127.0.0.1:{port}  (Ctrl-C to stop)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main(int(os.environ.get("PORT", "8790")))
