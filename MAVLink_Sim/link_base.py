"""
LinkBase: one end of a simulated radio link.

Each link is a bidirectional UDP socket pair (air end <-> ground end) standing
in for a physical radio, plus a channel model:

  * RSSI from a log-distance path-loss model with slow (correlated) fading,
  * packet loss as a smooth function of RSSI (logistic curve around the
    radio's sensitivity), so a link degrades gradually instead of falling off
    a cliff,
  * an optional bandwidth cap enforced with a token bucket (what makes LoRa
    unable to carry full-rate telemetry),
  * a "jammed" switch that forces 100% loss, for failover demos.

The channel is simulated only on the air side (simulate=True), for both
directions -- the air node drops packets as it sends them and as it receives
them. The ground node's link objects are plain sockets (simulate=False), so
loss is never applied twice. Subclasses (link_wifi.py, link_lora.py) only set
the model parameters.

There is no radio hardware involved -- see the README's "real vs simulated".
"""

import math
import random
import time

from netutil import RateMeter, make_udp_socket, recv_all, safe_sendto


class LinkBase:
    key = "base"
    name = "base"

    # Channel model (overridden by subclasses)
    p0_dbm = -30.0            # RSSI at 1 m
    path_loss_exp = 2.0       # log-distance path-loss exponent
    shadowing_db = 1.5        # std-dev of slow fading around the path-loss mean
    loss_midpoint_dbm = -80.0 # RSSI at which 50% of packets are lost
    loss_slope_db = 1.5       # how quickly loss rises around the midpoint
    loss_floor = 0.01         # residual loss even at excellent RSSI
    capacity_bps = None       # None = effectively unlimited

    def __init__(self, bind_addr, peer_addr, simulate=True, seed=None):
        self.sock = make_udp_socket(*bind_addr)
        self.peer_addr = peer_addr
        self.simulate = simulate
        self.rng = random.Random(seed)
        self.jammed = False
        self.distance_m = 0.0
        self._shadow = 0.0
        self.rssi_dbm = self.path_rssi_dbm(0.0)
        self.tx_meter = RateMeter()
        self.rx_meter = RateMeter()
        self.counters = {"tx_pkts": 0, "tx_bytes": 0, "tx_drop_loss": 0, "tx_drop_bw": 0,
                         "rx_pkts": 0, "rx_bytes": 0, "rx_drop_loss": 0}
        self._bucket_size = None if self.capacity_bps is None else self.capacity_bps / 8 * 0.5
        self._tokens = self._bucket_size or 0.0
        self._last_refill = time.monotonic()

    # ---- channel model -----------------------------------------------------
    def path_rssi_dbm(self, distance_m):
        return self.p0_dbm - 10 * self.path_loss_exp * math.log10(max(distance_m, 1.0))

    def range_for_rssi(self, rssi_dbm):
        """Distance at which the mean RSSI equals `rssi_dbm` (for drawing range rings)."""
        return 10 ** ((self.p0_dbm - rssi_dbm) / (10 * self.path_loss_exp))

    def loss_for_rssi(self, rssi_dbm):
        x = max(-50.0, min(50.0, (rssi_dbm - self.loss_midpoint_dbm) / self.loss_slope_db))
        p = 1.0 / (1.0 + math.exp(x))
        return min(1.0, self.loss_floor + (1.0 - self.loss_floor) * p)

    def update_channel(self, distance_m, dt=0.25):
        """Advance slow fading and recompute RSSI for the current distance."""
        self.distance_m = distance_m
        a = math.exp(-dt / 1.0)  # ~1 s fading correlation time
        self._shadow = a * self._shadow + math.sqrt(1 - a * a) * self.rng.gauss(0.0, self.shadowing_db)
        self.rssi_dbm = self.path_rssi_dbm(distance_m) + self._shadow

    @property
    def loss_rate(self):
        if self.jammed:
            return 1.0
        return self.loss_for_rssi(self.rssi_dbm)

    # ---- bandwidth -----------------------------------------------------------
    def _take_tokens(self, nbytes, now):
        if self._bucket_size is None:
            return True
        elapsed = max(0.0, now - self._last_refill)  # never refill by a negative amount
        self._tokens = min(self._bucket_size, self._tokens + elapsed * self.capacity_bps / 8)
        self._last_refill = max(self._last_refill, now)
        if self._tokens >= nbytes:
            self._tokens -= nbytes
            return True
        return False

    def utilization(self, now=None):
        if self.capacity_bps is None:
            return None
        _, bps = self.tx_meter.rates(now)
        return min(1.0, bps / (self.capacity_bps / 8))

    # ---- I/O -----------------------------------------------------------------
    def send(self, data, now=None):
        """Transmit one packet. Returns 'sent', 'lost', 'bandwidth' or 'error'."""
        now = time.monotonic() if now is None else now
        if self.simulate:
            if not self._take_tokens(len(data), now):
                self.counters["tx_drop_bw"] += 1
                return "bandwidth"
            self.tx_meter.add(len(data), now)  # airtime is spent whether or not it arrives
            if self.rng.random() < self.loss_rate:
                self.counters["tx_drop_loss"] += 1
                return "lost"
        else:
            self.tx_meter.add(len(data), now)
        if not safe_sendto(self.sock, data, self.peer_addr):
            return "error"
        self.counters["tx_pkts"] += 1
        self.counters["tx_bytes"] += len(data)
        return "sent"

    def receive(self, now=None):
        """Drain the socket, applying simulated loss. Returns a list of datagrams."""
        now = time.monotonic() if now is None else now
        out = []
        for data, _addr in recv_all(self.sock):
            if self.simulate and self.rng.random() < self.loss_rate:
                self.counters["rx_drop_loss"] += 1
                continue
            self.counters["rx_pkts"] += 1
            self.counters["rx_bytes"] += len(data)
            self.rx_meter.add(len(data), now)
            out.append(data)
        return out

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        tx_pps, tx_bps = self.tx_meter.rates(now)
        rx_pps, rx_bps = self.rx_meter.rates(now)
        return {
            "name": self.name,
            "jammed": self.jammed,
            "rssi": round(self.rssi_dbm, 1),
            "model_loss": round(self.loss_rate, 3),
            "capacity_Bps": None if self.capacity_bps is None else self.capacity_bps / 8,
            "utilization": self.utilization(now),
            "tx_pps": round(tx_pps, 1), "tx_Bps": round(tx_bps),
            "rx_pps": round(rx_pps, 1), "rx_Bps": round(rx_bps),
            **self.counters,
        }

    def close(self):
        self.sock.close()
