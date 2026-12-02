"""
PacketDeduplicator: drops MAVLink packets already seen within a time window.

Critical traffic is sent on both radio links, so each receiving end sees it
twice. Both ends run one of these:

  * the ground node, on the downlink, so the GCS sees every vehicle message once;
  * the interface manager, on the uplink, so a command the GCS sent over both
    links is executed by the flight controller exactly once.

Packets are compared by a hash of their raw bytes. Two genuinely different
MAVLink packets can't collide in practice: each carries its sender's
sequence number, which only repeats every 256 packets per sender. The window
(default 2 s) only needs to cover the delay difference between the two links.
"""

import hashlib
import time
from collections import deque


class PacketDeduplicator:
    def __init__(self, window_s=2.0):
        self.window_s = window_s
        self._seen = {}          # digest -> time first seen
        self._order = deque()    # (time, digest), oldest first
        self.unique = 0
        self.duplicates = 0

    def is_duplicate(self, packet, now=None):
        now = time.monotonic() if now is None else now
        self._expire(now)
        digest = hashlib.blake2b(packet, digest_size=16).digest()
        if digest in self._seen:
            self.duplicates += 1
            return True
        self._seen[digest] = now
        self._order.append((now, digest))
        self.unique += 1
        return False

    def _expire(self, now):
        cutoff = now - self.window_s
        while self._order and self._order[0][0] < cutoff:
            t, digest = self._order.popleft()
            if self._seen.get(digest) == t:
                del self._seen[digest]

    def __len__(self):
        return len(self._seen)
