"""
Simulated Wi-Fi link: high throughput, but RSSI and loss both degrade with
simulated distance. No real radio -- see MAVLink_Sim/README.md.
"""

from link_base import LinkBase

WIFI_MAX_RSSI = -50.0       # RSSI at closest range
WIFI_FLOOR_RSSI = -100.0    # RSSI at/beyond max simulated range
WIFI_MAX_RANGE_M = 400.0
WIFI_GOOD_RSSI = -65.0      # below this, loss starts climbing


class WifiLink(LinkBase):
    name = "Wi-Fi"

    def __init__(self, forward_port, switch_threshold_rssi=-60.0):
        super().__init__(forward_port)
        self.switch_threshold_rssi = switch_threshold_rssi
        self.forced_down = False  # manual override for demos/testing

    def set_forced_down(self, down: bool):
        self.forced_down = down

    def _rssi(self, distance_m):
        if distance_m < 50:
            return WIFI_MAX_RSSI
        ratio = min(distance_m / WIFI_MAX_RANGE_M, 1.0)
        return WIFI_MAX_RSSI + (WIFI_FLOOR_RSSI - WIFI_MAX_RSSI) * ratio

    def get_metrics(self, distance_m):
        if self.forced_down:
            return WIFI_FLOOR_RSSI, 1.0

        rssi = self._rssi(distance_m)
        if rssi > WIFI_GOOD_RSSI:
            loss = 0.01
        elif rssi < self.switch_threshold_rssi:
            loss = 1.0
        else:
            span = WIFI_GOOD_RSSI - self.switch_threshold_rssi
            loss = 0.01 + 0.99 * ((WIFI_GOOD_RSSI - rssi) / span)
        return rssi, max(0.0, min(1.0, loss))
