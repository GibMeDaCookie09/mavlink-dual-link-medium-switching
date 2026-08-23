"""
GCS-side deduplicator: receives the (possibly duplicated) MAVLink stream from
the simulated Wi-Fi and LoRa forward ports, hashes each packet, drops repeats
seen within the dedup window, and re-emits a single clean stream (e.g. for
Mission Planner / QGroundControl).

Run after interface_manager.py:
    python deduplicator.py
"""

import argparse
import select
import socket
import time

from pymavlink import mavutil

DEFAULT_WIFI_PORT = 14551
DEFAULT_LORA_PORT = 14552
DEFAULT_OUTPUT_PORT = 14553
DEFAULT_OUTPUT_IP = "127.0.0.1"
DEFAULT_DEDUP_WINDOW_S = 0.5


class Deduplicator:
    def __init__(self, output_ip, output_port, dedup_window_s):
        self.processed_hashes = {}
        self.dedup_window_s = dedup_window_s
        self.output_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.output_addr = (output_ip, output_port)
        self.duplicates_discarded = 0

        self.gcs_encoder = mavutil.mavlink.MAVLink(255, 1, use_native=False)
        self.last_heartbeat_time = 0

    def send_heartbeat(self):
        now = time.time()
        if now - self.last_heartbeat_time > 1.0:
            heartbeat = self.gcs_encoder.heartbeat_encode(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, mavutil.mavlink.MAV_STATE_ACTIVE,
            ).pack(self.gcs_encoder)
            self.output_sock.sendto(heartbeat, self.output_addr)
            self.last_heartbeat_time = now

    def process_and_forward(self, packet_bytes):
        packet_hash = hash(bytes(packet_bytes))
        now = time.time()

        self.processed_hashes = {
            h: t for h, t in self.processed_hashes.items()
            if t > now - self.dedup_window_s
        }

        if packet_hash in self.processed_hashes:
            self.duplicates_discarded += 1
            return False

        self.processed_hashes[packet_hash] = now
        self.output_sock.sendto(packet_bytes, self.output_addr)
        return True

    def close(self):
        self.output_sock.close()


def run(args):
    dedup = Deduplicator(args.output_ip, args.output_port, args.dedup_window)

    wifi_conn = mavutil.mavlink_connection(f"udpin:0.0.0.0:{args.wifi_port}", timeout=0, planner_format=False)
    lora_conn = mavutil.mavlink_connection(f"udpin:0.0.0.0:{args.lora_port}", timeout=0, planner_format=False)
    connections = {"WIFI": wifi_conn, "LORA": lora_conn}
    input_fds = [c.port.fileno() for c in connections.values()]

    print(f"Deduplicator listening on Wi-Fi:{args.wifi_port} LoRa:{args.lora_port}, "
          f"forwarding clean stream to {args.output_ip}:{args.output_port}")

    try:
        while True:
            readable, _, _ = select.select(input_fds, [], [], 0.05)
            packets_received = 0

            for name, conn in connections.items():
                if conn.port.fileno() not in readable:
                    continue
                while True:
                    msg = conn.recv_msg()
                    if not msg:
                        break
                    if msg.get_type() == "BAD_DATA":
                        continue
                    packets_received += 1
                    dedup.process_and_forward(msg.get_msgbuf())

            dedup.send_heartbeat()

            if packets_received > 0:
                print(f"Received {packets_received} packets. "
                      f"Deduplicated so far: {dedup.duplicates_discarded}")
    except KeyboardInterrupt:
        print("\nDeduplicator stopped.")
    finally:
        for conn in connections.values():
            conn.close()
        dedup.close()


def parse_args():
    parser = argparse.ArgumentParser(description="GCS-side MAVLink packet deduplicator")
    parser.add_argument("--wifi-port", type=int, default=DEFAULT_WIFI_PORT)
    parser.add_argument("--lora-port", type=int, default=DEFAULT_LORA_PORT)
    parser.add_argument("--output-ip", default=DEFAULT_OUTPUT_IP)
    parser.add_argument("--output-port", type=int, default=DEFAULT_OUTPUT_PORT)
    parser.add_argument("--dedup-window", type=float, default=DEFAULT_DEDUP_WINDOW_S,
                         help="seconds a packet hash is remembered for duplicate detection")
    return parser.parse_args()


if __name__ == "__main__":
    run(parse_args())
