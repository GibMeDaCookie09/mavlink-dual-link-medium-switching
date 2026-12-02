"""
One-command launcher for the dual-link MAVLink simulation.

Starts, in order:
  1. MAVLink_Sim/dashboard.py          web UI on http://127.0.0.1:8080
  2. MAVLink_Sim/ground_node.py        ground side of the Wi-Fi + LoRa link
  3. MAVLink_Sim/interface_manager.py  air side (link selection, failover)
  4. MAVLink_Sim/mock_sitl.py          simulated flight controller (flies out to 250 m and back)
  5. telemetry_server.py               flight dashboard backend, reading what the GCS receives

then opens the dashboard in your browser. Press Ctrl+C to stop everything.

Usage:
    python run_demo.py                   # everything
    python run_demo.py --no-browser      # don't open a browser tab
    python run_demo.py --no-gcs          # skip telemetry_server.py (e.g. use QGroundControl on udp 14550)
    python run_demo.py --no-mock         # use real ArduPilot SITL: sim_vehicle.py ... --out=udp:127.0.0.1:14600
    python run_demo.py --port-offset 100 # if the default ports are busy
    python run_demo.py --duration 60     # stop by itself after 60 s
"""

import argparse
import os
import socket
import subprocess
import sys
import threading
import time
import urllib.request
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SIM = ROOT / "MAVLink_Sim"
sys.path.insert(0, str(SIM))

import sim_config as cfg  # noqa: E402

COLORS = {"dashboard": "36", "ground": "32", "air": "35", "fc": "33", "gcs-server": "34", "demo": "1"}
USE_COLOR = sys.stdout.isatty() and os.environ.get("NO_COLOR") is None
if os.name == "nt" and USE_COLOR:
    os.system("")  # enables ANSI escape handling in the Windows console
print_lock = threading.Lock()


def say(name, text):
    tag = f"{name:<10}|"
    if USE_COLOR:
        tag = f"\x1b[{COLORS.get(name, '0')}m{tag}\x1b[0m"
    with print_lock:
        try:
            print(f"{tag} {text}", flush=True)
        except UnicodeEncodeError:
            print(f"{tag} {text}".encode("ascii", "replace").decode(), flush=True)


def build_process_specs(port_offset=0, mock=True, gcs=True, seed=None, mock_args=(), air_args=()):
    """Return [(name, argv)] for every process the demo runs. Also used by the tests."""
    P = cfg.ports(port_offset)
    py = [sys.executable, "-u"]
    off = ["--port-offset", str(port_offset)]
    specs = [
        ("dashboard", py + [str(SIM / "dashboard.py"), *off]),
        ("ground", py + [str(SIM / "ground_node.py"), *off]),
        ("air", py + [str(SIM / "interface_manager.py"), *off,
                      *(["--seed", str(seed)] if seed is not None else []), *air_args]),
    ]
    if mock:
        specs.append(("fc", py + [str(SIM / "mock_sitl.py"), *off, *mock_args]))
    if gcs:
        specs.append(("gcs-server", py + [str(ROOT / "telemetry_server.py"),
                                          "--conn", f"udpin:{cfg.LOCALHOST}:{P['gcs_app']}",
                                          "--port", str(P["telemetry_ws"]), "--allow-commands"]))
    return specs


def ports_in_use(port_offset, gcs):
    """Return a list of 'udp 14600 (fc)'-style strings for ports that are already taken."""
    P = cfg.ports(port_offset)
    udp = ["fc", "air_wifi", "air_lora", "ground_wifi", "ground_lora", "ground_gcs",
           "status", "air_control", "ground_control"] + (["gcs_app"] if gcs else [])
    tcp = ["dashboard_http"] + (["telemetry_ws"] if gcs else [])
    busy = []
    for kind, names in ((socket.SOCK_DGRAM, udp), (socket.SOCK_STREAM, tcp)):
        for name in names:
            s = socket.socket(socket.AF_INET, kind)
            if kind == socket.SOCK_STREAM and os.name != "nt":
                # The servers themselves set this, so TIME_WAIT leftovers from a previous run don't count.
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind((cfg.LOCALHOST, P[name]))
            except OSError:
                busy.append(f"{'udp' if kind == socket.SOCK_DGRAM else 'tcp'} {P[name]} ({name})")
            finally:
                s.close()
    return busy


def check_dependencies(gcs):
    """Return (ok, gcs_possible, messages)."""
    msgs = []
    if sys.version_info < (3, 9):
        return False, False, [f"Python 3.9+ is required (this is {sys.version.split()[0]})."]
    try:
        import pymavlink  # noqa: F401
    except ImportError:
        return False, False, ["pymavlink is not installed. Run:  pip install -r requirements.txt"]
    gcs_ok = True
    if gcs:
        try:
            import websockets  # noqa: F401
        except ImportError:
            gcs_ok = False
            msgs.append("websockets is not installed, so the flight dashboard (/gcs/) is skipped. "
                        "Run  pip install -r requirements.txt  to get it.")
    return True, gcs_ok, msgs


def pump_output(name, proc):
    for raw in iter(proc.stdout.readline, b""):
        line = raw.decode("utf-8", errors="replace").rstrip()
        if line:
            say(name, line)


def wait_for_http(url, timeout=8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            with urllib.request.urlopen(url, timeout=1.0):
                return True
        except OSError:
            time.sleep(0.2)
    return False


def child_env():
    """Environment for the child processes (unbuffered UTF-8 output, MAVLink 2)."""
    return dict(os.environ, PYTHONUNBUFFERED="1", PYTHONIOENCODING="utf-8", MAVLINK20="1")


def start(specs):
    env = child_env()
    kwargs = {}
    if os.name == "nt":
        # Own process group: Ctrl+C reaches only this launcher, which then stops the children cleanly.
        kwargs["creationflags"] = subprocess.CREATE_NEW_PROCESS_GROUP
    else:
        kwargs["start_new_session"] = True
    procs = []
    for name, argv in specs:
        proc = subprocess.Popen(argv, cwd=str(ROOT), env=env, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, **kwargs)
        threading.Thread(target=pump_output, args=(name, proc), daemon=True).start()
        procs.append((name, proc))
        time.sleep(0.4)  # let each node bind its ports before the next one starts sending
    return procs


def stop(procs):
    for _, proc in procs:
        if proc.poll() is None:
            proc.terminate()
    deadline = time.monotonic() + 5
    for _, proc in procs:
        try:
            proc.wait(timeout=max(0.1, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            proc.kill()


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Run the whole dual-link MAVLink simulation with one command")
    p.add_argument("--port-offset", type=int, default=0, help="shift every port by this amount (default: 0)")
    p.add_argument("--no-browser", action="store_true", help="don't open the dashboard in a browser")
    p.add_argument("--no-gcs", action="store_true",
                   help="don't start telemetry_server.py (leaves udp 14550 free for QGroundControl/Mission Planner)")
    p.add_argument("--no-mock", action="store_true",
                   help="don't start the mock flight controller; point ArduPilot SITL at udp 127.0.0.1:14600")
    p.add_argument("--seed", type=int, help="random seed for the channel model (repeatable runs)")
    p.add_argument("--duration", type=float, help="stop automatically after this many seconds")
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    ok, gcs_ok, msgs = check_dependencies(not args.no_gcs)
    for m in msgs:
        say("demo", m)
    if not ok:
        return 1
    gcs = not args.no_gcs and gcs_ok

    busy = ports_in_use(args.port_offset, gcs)
    if busy:
        say("demo", "These ports are already in use: " + ", ".join(busy))
        say("demo", "Another copy of the demo may still be running. Stop it, or try:  "
                    f"python run_demo.py --port-offset {args.port_offset + 100}")
        if any("gcs_app" in b for b in busy):
            say("demo", "udp 14550 is usually QGroundControl/Mission Planner; add --no-gcs to leave it to them.")
        return 1

    P = cfg.ports(args.port_offset)
    url = f"http://{cfg.LOCALHOST}:{P['dashboard_http']}/"
    procs = start(build_process_specs(args.port_offset, mock=not args.no_mock, gcs=gcs, seed=args.seed))

    if wait_for_http(url + "api/state"):
        say("demo", "")
        say("demo", f"Dashboard:        {url}")
        if gcs:
            say("demo", f"Flight dashboard: {url}gcs/?ws=ws://{cfg.LOCALHOST}:{P['telemetry_ws']}")
        else:
            say("demo", f"GCS output:       udp {cfg.LOCALHOST}:{P['gcs_app']} (connect QGroundControl/Mission Planner)")
        if args.no_mock:
            say("demo", f"Waiting for a flight controller on udp {cfg.LOCALHOST}:{P['fc']} "
                        f"(e.g. sim_vehicle.py -v ArduCopter --out=udp:{cfg.LOCALHOST}:{P['fc']})")
        say("demo", "Press Ctrl+C to stop.")
        say("demo", "")
        if not args.no_browser:
            webbrowser.open(url)
    else:
        say("demo", "The dashboard did not come up; see the messages above.")

    exit_code = 0
    started = time.monotonic()
    try:
        while True:
            time.sleep(0.5)
            dead = [(n, p.returncode) for n, p in procs if p.poll() is not None]
            if dead:
                for name, code in dead:
                    say("demo", f"{name} exited unexpectedly (code {code}); stopping the demo.")
                exit_code = 1
                break
            if args.duration and time.monotonic() - started >= args.duration:
                say("demo", f"{args.duration:.0f} s elapsed; stopping.")
                break
    except KeyboardInterrupt:
        say("demo", "Stopping...")
    finally:
        stop(procs)
        say("demo", f"All processes stopped. Link log: {ROOT / 'logs' / 'link_log.csv'}")
        say("demo", "Summarise it with:  python MAVLink_Sim/analyze_log.py")
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
