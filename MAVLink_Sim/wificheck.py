"""
Standalone WiFi/internet reachability monitor.

Polls an external host on a TCP port (default: Google DNS, 8.8.8.8:53) and
prints connected/disconnected status. Independent of the MAVLink daemons in
this directory -- useful as a quick sanity check that the WiFi interface
itself is up before blaming the Interface Manager for a switch to LoRa.

Run:
    python wificheck.py
    python wificheck.py --host 1.1.1.1 --port 53 --interval 5
"""

import argparse
import socket
import time

DEFAULT_HOST = "8.8.8.8"
DEFAULT_PORT = 53
DEFAULT_INTERVAL = 5.0
DEFAULT_TIMEOUT = 3.0


def check_wifi_status(host=DEFAULT_HOST, port=DEFAULT_PORT, timeout=DEFAULT_TIMEOUT):
    """Attempts a TCP connect to (host, port); returns True if it succeeds."""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(timeout)
        sock.connect((host, port))
        return True
    except OSError:
        return False
    finally:
        sock.close()


def parse_args():
    parser = argparse.ArgumentParser(description="WiFi/internet reachability monitor")
    parser.add_argument("--host", default=DEFAULT_HOST,
                         help="host to probe (default: %(default)s)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT,
                         help="TCP port to probe (default: %(default)s)")
    parser.add_argument("--interval", type=float, default=DEFAULT_INTERVAL,
                         help="seconds between checks (default: %(default)s)")
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT,
                         help="connect timeout in seconds (default: %(default)s)")
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    print("--- Wi-Fi Disconnection Monitor Started ---")
    try:
        while True:
            connected = check_wifi_status(args.host, args.port, args.timeout)
            status = "Connected" if connected else "Disconnected"
            print(f"[{time.strftime('%H:%M:%S')}] {status} ({args.host}:{args.port})")
            time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\nStopped.")
