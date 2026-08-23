"""
Common interface for a simulated forwarding link (see link_wifi.py / link_lora.py).

A LinkBase owns the UDP socket used to forward packets toward the GCS side of
the simulation and reports (rssi, loss_rate) for a given simulated distance.
There is no real radio here -- see MAVLink_Sim/README.md for why.
"""

import socket


class LinkBase:
    name = "base"

    def __init__(self, forward_port):
        self.forward_port = forward_port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def get_metrics(self, distance_m):
        """Returns (rssi_dbm, loss_rate) for the given simulated distance."""
        raise NotImplementedError

    def send(self, raw_packet, dest_ip):
        self.sock.sendto(raw_packet, (dest_ip, self.forward_port))

    def close(self):
        self.sock.close()
