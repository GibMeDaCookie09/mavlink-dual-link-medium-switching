"""
Link-quality measurements used by the Interface Manager.

* SequenceLossTracker -- packet loss measured from gaps in MAVLink sequence
  numbers over a sliding time window. The ground node sends a separate stream
  of keepalive probes on each link, each with its own sequence counter, so
  every link gets a real, independent loss measurement.
* LinkHealth -- per-link "last heard" time plus the loss tracker. A link whose
  probes stop arriving is down, whatever its RSSI says.
* PositionTracker -- vehicle position relative to the first GPS fix (home), in
  meters east/north, used to drive the distance-based channel model.
"""

import math
import time
from collections import deque

EARTH_RADIUS_M = 6371000.0


class SequenceLossTracker:
    def __init__(self, window_s=5.0):
        self.window_s = window_s
        self._last_seq = None
        self._last_t = None
        self._entries = deque()  # (time, packets expected since the previous one)
        self._expected = 0

    def observe(self, seq, now=None):
        now = time.monotonic() if now is None else now
        if self._last_seq is None or now - self._last_t > self.window_s:
            inc = 1  # first packet, or first after a long outage: nothing to compare against
        else:
            gap = (seq - self._last_seq) % 256
            if gap == 0:
                return  # repeated packet, not new information
            inc = gap if gap <= 128 else 1  # huge jump = sender restart, not 200 lost packets
        self._last_seq = seq
        self._last_t = now
        self._entries.append((now, inc))
        self._expected += inc
        self._expire(now)

    def _expire(self, now):
        while self._entries and self._entries[0][0] < now - self.window_s:
            _, inc = self._entries.popleft()
            self._expected -= inc

    def loss_rate(self, now=None):
        """Fraction lost in the window, or None if nothing was received in it."""
        now = time.monotonic() if now is None else now
        self._expire(now)
        if not self._entries or self._expected <= 0:
            return None
        return max(0.0, 1.0 - len(self._entries) / self._expected)


class LinkHealth:
    def __init__(self, loss_window_s=5.0):
        self.last_heard = None
        self.probes = 0
        self.seq = SequenceLossTracker(loss_window_s)

    def heard(self, now):
        self.last_heard = now

    def probe(self, seq, now):
        self.heard(now)
        self.probes += 1
        self.seq.observe(seq, now)

    def age(self, now):
        return None if self.last_heard is None else now - self.last_heard

    def loss(self, now):
        return self.seq.loss_rate(now)


def haversine_m(lat1, lon1, lat2, lon2):
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    d_phi = math.radians(lat2 - lat1)
    d_lambda = math.radians(lon2 - lon1)
    a = math.sin(d_phi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(d_lambda / 2) ** 2
    return 2 * EARTH_RADIUS_M * math.atan2(math.sqrt(a), math.sqrt(1 - a))


class PositionTracker:
    def __init__(self):
        self.home = None
        self.lat = self.lon = None
        self.rel_alt_m = 0.0
        self.x_m = self.y_m = 0.0
        self.distance_m = 0.0

    def update(self, lat_e7, lon_e7, rel_alt_mm=0):
        self.lat, self.lon = lat_e7 / 1e7, lon_e7 / 1e7
        self.rel_alt_m = rel_alt_mm / 1000.0
        if self.home is None:
            self.home = (self.lat, self.lon)
        home_lat, home_lon = self.home
        self.x_m = EARTH_RADIUS_M * math.radians(self.lon - home_lon) * math.cos(math.radians(home_lat))
        self.y_m = EARTH_RADIUS_M * math.radians(self.lat - home_lat)
        self.distance_m = haversine_m(home_lat, home_lon, self.lat, self.lon)


class MetricsMonitor:
    def __init__(self, link_keys, loss_window_s=5.0):
        self.links = {key: LinkHealth(loss_window_s) for key in link_keys}
        self.position = PositionTracker()
