"""
Link dashboard -- web UI for the dual-link simulation.

Collects the JSON status the air node (interface_manager.py) and ground node
(ground_node.py) push over UDP, and serves a live page at http://127.0.0.1:8080
showing the active link, per-link RSSI/loss/throughput, the vehicle's track
against the Wi-Fi range rings, an RSSI history chart, deduplication counters
and an event log. Buttons on the page jam/unjam each link, toggle the LoRa
telemetry throttle, and send ARM/DISARM through the ground node.

If telemetry_server.py is running, the flight dashboard (repo-root index.html)
is also served at /gcs/.

Standard library only. Run (normally started for you by run_demo.py):
    python dashboard.py
    python dashboard.py --http-port 9000
"""

import argparse
import json
import socket
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import sim_config as cfg

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
WEB = HERE / "web"

STATIC_FILES = {
    "/": WEB / "index.html",
    "/index.html": WEB / "index.html",
    "/app.js": WEB / "app.js",
    "/style.css": WEB / "style.css",
    "/gcs/": REPO_ROOT / "index.html",
    "/gcs/index.html": REPO_ROOT / "index.html",
    "/gcs/styles.css": REPO_ROOT / "styles.css",
    "/gcs/dashboard.js": REPO_ROOT / "dashboard.js",
}
CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
                 ".css": "text/css; charset=utf-8"}


class DashboardState:
    def __init__(self, history_len=1200, max_events=300, gcs_ws_port=None):
        self.lock = threading.Lock()
        self.latest = {"air": None, "ground": None}
        self.received_at = {"air": None, "ground": None}
        self.history = deque(maxlen=history_len)
        self.next_index = 1
        self.events = {}
        self.max_events = max_events
        self.server_id = f"{time.time():.3f}"  # lets the page notice a dashboard restart
        self.gcs_ws_port = gcs_ws_port

    def ingest(self, payload):
        node = payload.get("node")
        if node not in self.latest:
            return
        with self.lock:
            self.latest[node] = payload
            self.received_at[node] = time.monotonic()
            session = payload.get("session", "")
            for event in payload.get("events", []):
                self.events[(node, session, event.get("id"))] = event
            if len(self.events) > self.max_events:
                for key in sorted(self.events, key=lambda k: self.events[k].get("t", 0))[:-self.max_events]:
                    del self.events[key]
            if node == "air":
                self._record_sample(payload)

    def _record_sample(self, p):
        links, vehicle = p.get("links", {}), p.get("vehicle", {})
        wifi, lora = links.get("wifi", {}), links.get("lora", {})
        self.history.append({
            "i": self.next_index, "t": p.get("t"), "active": p.get("active"), "state": p.get("state"),
            "x": vehicle.get("x"), "y": vehicle.get("y"), "d": vehicle.get("distance"),
            "wr": wifi.get("rssi"), "lr": lora.get("rssi"),
            "wl": wifi.get("meas_loss"), "ll": lora.get("meas_loss"),
            "wa": wifi.get("alive"), "la": lora.get("alive"),
        })
        self.next_index += 1

    def snapshot(self, since=0):
        now = time.monotonic()
        with self.lock:
            nodes = {}
            for node, payload in self.latest.items():
                if payload is None:
                    nodes[node] = None
                else:
                    nodes[node] = {k: v for k, v in payload.items() if k != "events"}
            ages = {node: None if t is None else round(now - t, 2) for node, t in self.received_at.items()}
            history = [s for s in self.history if s["i"] > since]
            events = sorted(self.events.values(), key=lambda e: e.get("t", 0))[-150:]
        return {"now": time.time(), "server_id": self.server_id, "gcs_ws_port": self.gcs_ws_port,
                "air": nodes["air"], "ground": nodes["ground"],
                "air_age": ages["air"], "ground_age": ages["ground"],
                "history": history, "events": events}


def status_listener(state, bind_ip, port, stop):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((bind_ip, port))
    sock.settimeout(0.5)
    while not stop.is_set():
        try:
            data, _ = sock.recvfrom(65535)
        except socket.timeout:
            continue
        except OSError:
            continue
        try:
            payload = json.loads(data.decode())
        except (UnicodeDecodeError, json.JSONDecodeError):
            continue
        if isinstance(payload, dict):
            state.ingest(payload)


def validate_control(body):
    """Return (target, message) for an allowed control request, or raise ValueError."""
    target = body.get("target")
    action = body.get("action")
    if target == "air" and action == "jam" and body.get("link") in ("wifi", "lora"):
        return "air", {"action": "jam", "link": body["link"], "value": bool(body.get("value"))}
    if target == "air" and action == "lora_throttle":
        return "air", {"action": "lora_throttle", "value": bool(body.get("value"))}
    if target == "ground" and action == "command" and body.get("command") in ("ARM", "DISARM"):
        return "ground", {"action": "command", "command": body["command"]}
    raise ValueError("unsupported control request")


def make_handler(state, control_addrs):
    control_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    class Handler(BaseHTTPRequestHandler):
        server_version = "LinkDashboard/1.0"

        def log_message(self, fmt, *args):  # keep the console for events, not HTTP noise
            pass

        def _send(self, code, body, content_type="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == "/api/state":
                try:
                    since = int(parse_qs(url.query).get("since", ["0"])[0])
                except ValueError:
                    since = 0
                self._send(200, state.snapshot(since))
                return
            path = "/gcs/" if url.path == "/gcs" else url.path
            file = STATIC_FILES.get(path)
            if file is None or not file.exists():
                self._send(404, {"error": "not found"})
                return
            self._send(200, file.read_bytes(), CONTENT_TYPES.get(file.suffix, "application/octet-stream"))

        def do_POST(self):
            if urlparse(self.path).path != "/api/control":
                self._send(404, {"error": "not found"})
                return
            length = int(self.headers.get("Content-Length") or 0)
            if length > 4096:
                self._send(413, {"error": "too large"})
                return
            try:
                body = json.loads(self.rfile.read(length).decode() or "{}")
                target, message = validate_control(body)
            except (ValueError, UnicodeDecodeError, AttributeError) as exc:
                self._send(400, {"ok": False, "error": str(exc)})
                return
            control_sock.sendto(json.dumps(message).encode(), control_addrs[target])
            self._send(200, {"ok": True})

    return Handler


def parse_args(argv=None):
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--port-offset", type=int, default=0)
    known, _ = pre.parse_known_args(argv)
    P = cfg.ports(known.port_offset)

    p = argparse.ArgumentParser(description="Dual-link web dashboard", parents=[pre])
    p.add_argument("--http-host", default=cfg.LOCALHOST,
                   help="address to serve the page on (default: %(default)s; 0.0.0.0 to share on the LAN)")
    p.add_argument("--http-port", type=int, default=P["dashboard_http"])
    p.add_argument("--status-port", type=int, default=P["status"])
    p.add_argument("--control-ip", default=cfg.LOCALHOST, help="where the air/ground nodes run")
    p.add_argument("--air-control-port", type=int, default=P["air_control"])
    p.add_argument("--ground-control-port", type=int, default=P["ground_control"])
    p.add_argument("--telemetry-ws-port", type=int, default=P["telemetry_ws"],
                   help="telemetry_server.py WebSocket port, for the /gcs/ link (default: %(default)s)")
    return p.parse_args(argv)


def main():
    args = parse_args()
    state = DashboardState(gcs_ws_port=args.telemetry_ws_port)
    stop = threading.Event()
    threading.Thread(target=status_listener, args=(state, cfg.LOCALHOST, args.status_port, stop),
                     daemon=True).start()
    control_addrs = {"air": (args.control_ip, args.air_control_port),
                     "ground": (args.control_ip, args.ground_control_port)}
    server = ThreadingHTTPServer((args.http_host, args.http_port), make_handler(state, control_addrs))
    server.daemon_threads = True
    print(f"Dashboard on http://{args.http_host}:{args.http_port}  "
          f"(status in on udp {args.status_port})", flush=True)
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        print("\nDashboard stopped.")
    finally:
        stop.set()
        server.server_close()


if __name__ == "__main__":
    main()
