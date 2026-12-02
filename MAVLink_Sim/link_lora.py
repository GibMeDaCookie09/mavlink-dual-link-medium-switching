"""
Simulated LoRa link: long range, very low bandwidth.

Receiver sensitivity sits around -120 dBm, so within the few hundred meters
the demo flies LoRa stays essentially loss-free (2% residual). The catch is
bandwidth: SF7 / 125 kHz gives ~5.5 kbit/s (~680 bytes/s), less than a
flight controller's full telemetry stream. That's why the Interface Manager
rate-limits non-critical telemetry while LoRa is the active link.
"""

from link_base import LinkBase


class LoraLink(LinkBase):
    key = "lora"
    name = "LoRa"

    p0_dbm = -40.0
    path_loss_exp = 2.2
    shadowing_db = 2.0
    loss_midpoint_dbm = -120.0
    loss_slope_db = 2.0
    loss_floor = 0.02
    capacity_bps = 5_470  # SF7, 125 kHz bandwidth
