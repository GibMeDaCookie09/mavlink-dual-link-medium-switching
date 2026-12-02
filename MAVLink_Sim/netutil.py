"""
UDP and bookkeeping helpers shared by the air node, ground node, mock FC and
dashboard: non-blocking sockets that survive Windows' ICMP "port unreachable"
quirk, a sliding-window rate meter, an event log, and JSON status/control
channels to the dashboard.
"""

import json
import socket
import sys
import time
from collections import deque


def make_udp_socket(bind_ip=None, bind_port=None):
    """Non-blocking UDP socket, optionally bound.

    On Windows, sending to a port nobody is listening on makes the *next*
    recvfrom() on that socket raise ConnectionResetError (WSAECONNRESET). That
    would kill a node whose peer simply hasn't started yet, so we turn that
    behavior off.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if sys.platform == "win32" and hasattr(socket, "SIO_UDP_CONNRESET"):
        try:
            sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        except OSError:
            pass
    if bind_port is not None:
        sock.bind((bind_ip or "127.0.0.1", bind_port))
    sock.setblocking(False)
    return sock


def safe_sendto(sock, data, addr):
    try:
        sock.sendto(data, addr)
        return True
    except OSError:
        return False


def recv_all(sock, max_packets=512):
    """Drain a non-blocking UDP socket. Returns a list of (data, addr)."""
    out = []
    for _ in range(max_packets):
        try:
            data, addr = sock.recvfrom(65535)
        except (BlockingIOError, InterruptedError):
            break
        except ConnectionResetError:
            continue
        except OSError:
            break
        out.append((data, addr))
    return out


def parse_addr(text):
    """'127.0.0.1:14550' -> ('127.0.0.1', 14550)"""
    host, _, port = text.rpartition(":")
    return (host or "127.0.0.1", int(port))


class RateMeter:
    """Packets/s and bytes/s over a sliding window."""

    def __init__(self, window_s=1.0):
        self.window_s = window_s
        self._events = deque()
        self._bytes = 0

    def add(self, nbytes, now=None):
        now = time.monotonic() if now is None else now
        self._events.append((now, nbytes))
        self._bytes += nbytes
        self._expire(now)

    def _expire(self, now):
        while self._events and self._events[0][0] < now - self.window_s:
            _, n = self._events.popleft()
            self._bytes -= n

    def rates(self, now=None):
        now = time.monotonic() if now is None else now
        self._expire(now)
        return len(self._events) / self.window_s, self._bytes / self.window_s


class EventLog:
    """Numbered, timestamped events; the dashboard merges them by (source, id)."""

    def __init__(self, source, maxlen=60, echo=True):
        self.source = source
        self.echo = echo
        self._next_id = 1
        self._events = deque(maxlen=maxlen)

    def add(self, text, level="info"):
        event = {"id": self._next_id, "t": time.time(), "source": self.source,
                 "level": level, "text": text}
        self._next_id += 1
        self._events.append(event)
        if self.echo:
            stamp = time.strftime("%H:%M:%S")
            print(f"[{stamp}] [{self.source}] {text}", flush=True)
        return event

    def recent(self, n=25):
        return list(self._events)[-n:]


class StatusChannel:
    """Push-only JSON status to the dashboard (fire and forget)."""

    def __init__(self, addr):
        self.addr = addr
        self.sock = make_udp_socket()

    def send(self, payload):
        data = json.dumps(payload, separators=(",", ":")).encode()
        safe_sendto(self.sock, data, self.addr)


class ControlChannel:
    """Receives JSON control commands (from the dashboard) on a bound UDP port."""

    def __init__(self, bind_ip, port):
        self.sock = make_udp_socket(bind_ip, port)

    def poll(self):
        commands = []
        for data, _ in recv_all(self.sock):
            try:
                cmd = json.loads(data.decode())
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if isinstance(cmd, dict):
                commands.append(cmd)
        return commands
