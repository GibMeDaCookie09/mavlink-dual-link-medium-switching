"""
Simulated LoRa link: low throughput, but stable -- fixed, low loss regardless
of distance, unlike Wi-Fi. No real radio -- see MAVLink_Sim/README.md.
"""

from link_base import LinkBase


class LoraLink(LinkBase):
    name = "LoRa"

    def __init__(self, forward_port, fixed_loss_rate=0.05):
        super().__init__(forward_port)
        self.fixed_loss_rate = fixed_loss_rate

    def get_metrics(self, distance_m):
        return -50.0, self.fixed_loss_rate
