"""
Simulated Wi-Fi link: high bandwidth, short range.

With these parameters mean RSSI is -70 dBm at ~100 m (the default switch
threshold), -65 dBm at ~56 m (where the Interface Manager switches back), and
packet loss passes 50% around 200 m.
"""

from link_base import LinkBase


class WifiLink(LinkBase):
    key = "wifi"
    name = "Wi-Fi"

    p0_dbm = -30.0
    path_loss_exp = 2.0
    shadowing_db = 1.5
    loss_midpoint_dbm = -76.0
    loss_slope_db = 1.5
    loss_floor = 0.01
    capacity_bps = 6_000_000
