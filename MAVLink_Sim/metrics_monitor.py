"""
Link-quality signals for the Interface Manager: HEARTBEAT timeout, great-circle
distance from the home point, and packet loss measured from gaps in MAVLink
sequence numbers.

The sequence-loss tracker is real (it reads msg.get_seq(), not a simulated
number) -- on the loopback FC-to-IM hop in this sandbox it will normally read
0%, since nothing actually drops it. It's kept separate from the simulated
per-link RSSI/loss model in link_wifi.py / link_lora.py, which is what stands
in for real Wi-Fi/LoRa radio behavior. See MAVLink_Sim/README.md.
"""

import math
import time


class SequenceLossTracker:
    def __init__(self):
        self._last_seq = None
        self._received = 0
        self._expected = 0

    def observe(self, seq):
        self._received += 1
        if self._last_seq is None:
            self._expected += 1
        else:
            gap = (seq - self._last_seq) % 256
            self._expected += max(gap, 1)
        self._last_seq = seq

    def loss_rate(self):
        if self._expected == 0:
            return 0.0
        return max(0.0, 1.0 - (self._received / self._expected))


class MetricsMonitor:
    def __init__(self, heartbeat_timeout_s=3.0):
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.last_heartbeat_time = None
        self.seq_loss = SequenceLossTracker()

        self._home_lat = None
        self._home_lon = None

    def on_heartbeat(self):
        self.last_heartbeat_time = time.time()

    def on_sequenced_message(self, seq):
        self.seq_loss.observe(seq)

    def heartbeat_timed_out(self):
        if self.last_heartbeat_time is None:
            return False  # haven't seen one yet -- don't fail open into LoRa
        return (time.time() - self.last_heartbeat_time) > self.heartbeat_timeout_s

    def distance_from_home_m(self, lat_int, lon_int):
        """Haversine distance in meters from the first GLOBAL_POSITION_INT seen."""
        if self._home_lat is None:
            self._home_lat, self._home_lon = lat_int, lon_int
            return 0.0

        lat1, lon1 = self._home_lat / 1e7, self._home_lon / 1e7
        lat2, lon2 = lat_int / 1e7, lon_int / 1e7

        r = 6371000.0
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        d_phi = math.radians(lat2 - lat1)
        d_lambda = math.radians(lon2 - lon1)

        a = math.sin(d_phi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(d_lambda / 2) ** 2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
        return r * c
